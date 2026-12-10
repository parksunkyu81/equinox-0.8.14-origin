"""Close a following gap that has opened up behind the planned one.

The longitudinal MPC answers a gap that is larger than the planned TR only
weakly: on the 12-01..12-10 drives the plan's acceleration grew by about
0.2 m/s^2 per second of excess gap, and the car -- which coasts at 0.15-0.4
m/s^2 the moment the pedal lifts -- ran 0.6-1.5 s behind the planned TR while
following (median real gap 1.8-2.1 s against a plan of 1.1-1.2 s). That is
the "hangs back" the driver fills in with the gas: 37 presses in 23 min of
12-10 town driving with the gap open and the lead pulling away, and most of
the presses right after a brake release, where the plan restarts near zero.

So while a lead that is not closing sits beyond the planned gap, the plan's
acceleration is raised to CATCH_GAIN per second of excess, up to a speed-
dependent CATCH_MAX. It is a floor under the plan, never a replacement:

* only for a lead tracked steadily for TRACK_S (no jump in distance), not
  closing (v_rel > CATCH_VREL_MIN), not slowing (model lead accel), and with
  the car moving above CATCH_MIN_KPH (launches have their own logic);
* never above what coasting can still take off before the floor gap if the
  lead holds its speed (follow_accel_cap.brake_free_accel): this car cannot
  brake, so speed built toward a lead must be speed coasting can lose;
* never above the planner's own ceiling for this frame (cruise / profile /
  turn / closing / follow caps), applied by the caller;
* eased up at CATCH_RISE_MPS3 and dropped at once when a condition fails.
"""
import json
import math
import os
import threading
import time

from common.numpy_fast import clip, interp
from selfdrive.controls.lib.follow_accel_cap import brake_free_accel
from selfdrive.controls.lib.dynamic_follow.follow_gap import equivalent_tr

CATCH_MIN_KPH = 5.0
CATCH_START_S = 0.25        # excess gap [s of TR] below which nothing is added
CATCH_GAIN = 0.5            # m/s^2 per second of excess beyond CATCH_START_S
# Town only. Scored open loop on 12-01..12-10 (518 engaged min): from 40 km/h
# the driver pressed the gas while following 54 times and the brake 364 times,
# and the catch-up would have been asking before 52-59% of those brakes -- no
# complaint to answer there, only brakes to add to.
CATCH_MAX_BP_KPH = (0.0, 20.0, 35.0, 45.0)
CATCH_MAX_MS2 = (0.8, 0.8, 0.6, 0.0)
CATCH_VREL_MIN = -0.3       # lead closing faster than this: no catch-up
CATCH_ALEAD_MIN = -0.3      # model lead slowing harder than this: no catch-up
CATCH_MAX_DIST_M = 80.0
TRACK_S = 1.0
TRACK_JUMP_M = 5.0
CATCH_RISE_MPS3 = 0.8

# One JSON line per catch-up episode, so a drive can be checked without the
# longitudinalPlan in the rlog. A few comparisons a frame; written from a thread.
LOG_PATH = os.getenv("CATCH_UP_LOG_PATH", "/data/log/catch_up.jsonl")
LOG_MAX_BYTES = 1024 * 1024
LOG_MIN_S = 0.5


class FollowCatchUp:
  def __init__(self, dt):
    self.dt = dt
    self.reset()

  def reset(self):
    self.accel = 0.0
    self.reason = 'off'
    self.tracked_s = 0.0
    self.prev_d = None
    self.excess = 0.0
    self.target = 0.0

  def _drop(self):
    self.accel = 0.0
    self.target = 0.0
    return 0.0

  def update(self, active, v_ego, lead_status, d_rel, v_rel, a_lead_model, desired_tr,
             coast, lift_margin, floor_tr_s):
    """Acceleration floor for the plan [m/s^2], 0 when it does not apply."""
    v_ego = float(v_ego)
    seen = bool(lead_status) and all(map(math.isfinite, (v_ego, d_rel, v_rel))) and \
      0.0 < d_rel < CATCH_MAX_DIST_M
    if not seen:
      self.tracked_s = 0.0
      self.prev_d = None
      self.excess = 0.0
      self.reason = 'no_lead'
      return self._drop()

    # Track continuity, kept through the driver's brake so a lead already
    # followed counts the moment the brake comes off. A new or re-matched lead
    # restarts the clock.
    if self.prev_d is not None and abs(d_rel - (self.prev_d + v_rel * self.dt)) > TRACK_JUMP_M:
      self.tracked_s = 0.0
    else:
      self.tracked_s += self.dt
    self.prev_d = float(d_rel)
    if not active:
      self.excess = 0.0
      self.reason = 'inactive'
      return self._drop()

    v_lead = v_ego + float(v_rel)
    self.excess = equivalent_tr(d_rel, v_lead, v_ego) - float(desired_tr)
    a_lead = float(a_lead_model) if math.isfinite(float(a_lead_model)) else 0.0
    self.reason = ('slow' if v_ego * 3.6 < CATCH_MIN_KPH else
                   'new_lead' if self.tracked_s < TRACK_S else
                   'closing' if v_rel <= CATCH_VREL_MIN else
                   'lead_slowing' if a_lead <= CATCH_ALEAD_MIN else
                   'at_gap' if self.excess <= CATCH_START_S else 'on')
    if self.reason != 'on':
      return self._drop()

    target = min(CATCH_GAIN * (self.excess - CATCH_START_S),
                 float(interp(v_ego * 3.6, CATCH_MAX_BP_KPH, CATCH_MAX_MS2)),
                 brake_free_accel(v_ego, float(d_rel), float(v_rel), max(0.1, float(coast)),
                                  float(floor_tr_s), float(clip(lift_margin, 0.8, 1.5))))
    self.target = max(0.0, target)
    self.accel = min(self.target, self.accel + CATCH_RISE_MPS3 * self.dt)
    return self.accel


def _write_async(line):
  def write():
    try:
      if os.path.exists(LOG_PATH) and os.path.getsize(LOG_PATH) > LOG_MAX_BYTES:
        os.replace(LOG_PATH, LOG_PATH + ".1")
      with open(LOG_PATH, 'a') as f:
        f.write(line + "\n")
    except Exception:
      pass
  threading.Thread(target=write, daemon=True).start()


class CatchUpLog:
  """Episodes where the floor raised the plan: how long, how much, why it ended."""

  def __init__(self, dt, write_fn=None):
    self.dt = dt
    self.write_fn = write_fn or _write_async
    self.ep = None

  def update(self, floor, raised, v_ego, excess, reason, brake_pressed, gas_pressed):
    """floor: the catch-up floor; raised: how much it lifted the plan's a[0]."""
    if floor > 0.0:
      if self.ep is None:
        self.ep = {'wall': round(time.time(), 1), 'v_kph': round(v_ego * 3.6, 1),
                   'excess': round(excess, 2), 'dur': 0.0, 'peak': 0.0, 'raised_s': 0.0,
                   'raise_max': 0.0}
      ep = self.ep
      ep['dur'] += self.dt
      ep['peak'] = max(ep['peak'], floor)
      if raised > 0.02:
        ep['raised_s'] += self.dt
        ep['raise_max'] = max(ep['raise_max'], raised)
      return
    if self.ep is not None:
      ep, self.ep = self.ep, None
      if ep['dur'] >= LOG_MIN_S:
        ep['end'] = 'brake' if brake_pressed else 'gas' if gas_pressed else reason
        ep['v_end_kph'] = round(v_ego * 3.6, 1)
        for k in ('dur', 'peak', 'raised_s', 'raise_max'):
          ep[k] = round(ep[k], 2)
        self.write_fn(json.dumps(ep, separators=(',', ':')))


def apply_accel_floor(v_traj, a_traj, t_idxs, floor, ceiling):
  """Raise the plan's acceleration to min(floor, ceiling) and integrate the speeds to match.

  Returns new (v, a) lists; unchanged when the floor adds nothing."""
  f = min(float(floor), float(ceiling))
  if not f > 0.0:
    return list(v_traj), list(a_traj)
  a_new = [max(float(a), f) for a in a_traj]
  v_new = [float(v_traj[0])]
  for i in range(1, len(t_idxs)):
    dt = float(t_idxs[i] - t_idxs[i - 1])
    v_new.append(max(0.0, v_new[-1] + dt * 0.5 * (a_new[i] + a_new[i - 1])))
  # Keep the original speeds where they were already higher (the plan was
  # accelerating harder later in the horizon).
  v_new = [max(a, b) for a, b in zip(v_new, v_traj)]
  return v_new, a_new
