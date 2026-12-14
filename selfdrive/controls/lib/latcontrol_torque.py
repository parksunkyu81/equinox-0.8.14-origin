"""Fixed-parameter torque lateral control based on official openpilot 0.8.14."""

import math

from cereal import log
from common.realtime import DT_CTRL
from common.numpy_fast import clip, interp
from selfdrive.controls.lib.latcontrol import LatControl, MIN_STEER_SPEED
from selfdrive.controls.lib.pid import PIDController
from selfdrive.controls.lib.vehicle_model import ACCELERATION_DUE_TO_GRAVITY


# Keep the official low-speed curvature-error idea, with a gradual reduction
# that avoids the full constant 200 gain through the Equinox's low-speed band.
LOW_SPEED_FACTOR_BP_MS = [0.0, 10.0 / 3.6, 20.0 / 3.6,
                          30.0 / 3.6, 40.0 / 3.6, 50.0 / 3.6]
LOW_SPEED_FACTOR_V = [200.0, 170.0, 120.0, 60.0, 20.0, 0.0]

# The low-speed factor enters the error as low_speed_factor / v^2, so the
# effective proportional gain on lateral-acceleration error is
# (1 + low_speed_factor / v^2) / latAccelFactor. With the table above and
# latAccelFactor 1.6 that is 14.4 at 10 km/h against 5.8 at 15, 3.1 at 20 and
# 0.6 at 50 -- the gain grows fastest exactly where the LKAS gate lets control
# start, because v^2 is collapsing faster than the table falls.
#
# Measured on 2026-09-03--11-00-22 in the 10-20 km/h band: hands off the wheel
# the controller is comfortable (|p| p95 1.01, command clipped 8.2% of the
# time), but with the driver holding the wheel -- where freeze_integrator
# leaves P alone -- |p| p95 reaches 6.70 and the command is clipped 52.3% of
# the time. That is the controller opposing the driver at several times full
# steering authority, and this band ended up with the drive's worst tracking
# error (|err| 0.124 m/s^2 against 0.051 at 20-30 km/h).
#
# Hold the effective gain at its 15 km/h value instead of letting it keep
# climbing below that. The cap binds under roughly 15 km/h only; from there up
# the table is untouched.
MAX_EFFECTIVE_KP = 6.0
LAT_ACCEL_FACTOR_MIN = 0.50
LAT_ACCEL_FACTOR_MAX = 5.00
FRICTION_MIN = 0.0
FRICTION_MAX = 0.50
# The offset is a constant steering command of offset / latAccelFactor, so this
# bound is what fraction of the EPS range a straight-line correction may claim.
# 0.03 allowed 1.9% and clipped the -0.114 the Equinox actually needs (see
# EQUINOX_LAT_ACCEL_OFFSET); 0.25 allows 15.6%, which still leaves the bound
# doing its job of rejecting a bad measurement.
LAT_ACCEL_OFFSET_MAX = 0.25

# Yield to a driver who steers past the plan at low speed.
#
# rlog 2026-11-18..20 (431 segments), 10-20 km/h: for 122 s the driver turned
# the car further than the plan (mostly intersection turns, blinker on 55-73%,
# wheel ~255 deg at 10-15 km/h, plan 0.55 against 1.13 m/s^2 actual) while the
# controller pushed back with a full 1.0 request -- P alone saturates here. The
# driver-torque cut trimmed what reached the EPS, but only once the driver put
# in about 1.5 + 0.75 = 2.25 Nm, which is the heavy wheel they feel.
#
# Holding the opposing request to 0.3 in exactly those frames lowers that to
# about 1.73 Nm and leaves 30% of today's resistance below it. Open-loop replay
# left the under-turn corner case (plan wants more turn, driver holds back) and
# hands-off driving untouched; scaling P, a lower kp cap, a blinker gate or a
# lower allowance below 20 km/h each did less or cost corner assist.
DRIVER_YIELD_MAX_SPEED = 20.0 / 3.6
DRIVER_YIELD_TORQUE = 1.0        # Nm, same as STEER_THRESHOLD (steeringPressed)
DRIVER_YIELD_MARGIN = 0.3        # m/s^2 past the plan before yielding
DRIVER_YIELD_OUTPUT = 0.3        # opposing request cap, fraction of STEER_MAX


def driver_yield_limit(v_ego, driver_torque, output_torque, desired_lat_accel, actual_lat_accel):
  """Return the opposing-output cap when the driver steers past the plan, else None.

  output_torque here is the PID output before the sign flip; it pushes lateral
  accel toward sign(output_torque). Driver torque pushes it toward
  -sign(driver_torque) on this car.
  """
  if v_ego >= DRIVER_YIELD_MAX_SPEED or abs(driver_torque) <= DRIVER_YIELD_TORQUE:
    return None
  if abs(output_torque) <= DRIVER_YIELD_OUTPUT:
    return None
  driver_dir = -1.0 if driver_torque > 0 else 1.0
  cmd_dir = 1.0 if output_torque > 0 else -1.0
  if driver_dir == cmd_dir:
    return None
  des_dir = 1.0 if desired_lat_accel >= 0 else -1.0
  # Plan wants a turn the car is short of and the driver holds it back: keep
  # full assist, this is the corner case the 1.5 Nm allowance was raised for.
  if (abs(desired_lat_accel) >= 0.5 and
      (desired_lat_accel - actual_lat_accel) * des_dir > DRIVER_YIELD_MARGIN and
      driver_dir == -des_dir):
    return None
  act_dir = 1.0 if actual_lat_accel > 0 else (-1.0 if actual_lat_accel < 0 else 0.0)
  if (actual_lat_accel - desired_lat_accel) * driver_dir > DRIVER_YIELD_MARGIN and driver_dir == act_dir:
    return DRIVER_YIELD_OUTPUT
  return None


# Never push against a driver who helps a tight low-speed turn.
#
# Under 20 km/h the plan reads tight bends too gently, so a driver adding
# torque toward the turn soon has the car past the plan, and the PID then
# steers back against the hand: rlog 2026-12-01..06 (839 segments, 193 such
# episodes, driver p50 1.41 Nm toward the turn) had the command pointing
# against the turn 24% of that time, and only 0.07 of full toward it (p50).
# While the driver pushes toward the turn the command may not point against
# it; it can still ease off to zero. Open-loop replay through the GM limiter:
# against-the-turn time 24% -> 1%, toward-turn command p50 0.07 -> 0.10, and
# after the hand lets go the extra heading is p90 1.5 deg, max 8.5 deg even
# at the nominal 1.6 m/s^2 per full command (about a third of that at the
# 0.5 m/s^2 this car really makes at 10-20 km/h). Also holding the pre-help
# command (0.20) tripled that after-release heading for ~0.05 m/s^2 more
# assist, so it was left out. driver_yield_limit still caps a push past the
# plan in the other direction.
DRIVER_HELP_MAX_SPEED = 20.0 / 3.6
DRIVER_HELP_DES_MIN = 0.6        # m/s^2, a tight bend
DRIVER_HELP_DES_OFF = 0.4
DRIVER_HELP_ON_NM = 1.0          # toward the turn, same as STEER_THRESHOLD
DRIVER_HELP_OFF_NM = 0.5
DRIVER_HELP_OFF_S = 0.1

# Same rule through a nav (ATC) turn, keyed on the turn desire instead of the
# plan. The model bends its path late, or the wrong way, for 1-3 s after the
# turn desire starts, so a driver who starts the turn by hand had the command
# pushing the wheel back: 2026-12-08..10 rlogs, 34 episodes in 316 s of turn
# desire (9.5% of it), 17 of them at the full command, mostly with the plan's
# lateral accel still ~0 (so DRIVER_HELP_DES_MIN never armed) and half above
# 20 km/h (no yield either). 12-10 boot 7365 s: 30 km/h, driver 3.2 Nm left,
# command -1.00 right for 1 s. While the turn desire is on and the driver turns
# toward it, the command may not point against the turn; it can still ease off
# to zero, and the latch ends when the hand lets go (same 0.5 Nm / 0.1 s).
# Easing to zero made the wheel go slack as soon as the driver helped: the
# plan reads the turn later and flatter than the hand, so the PID always
# wanted to back off. 2026-12-13 drive: the command was ~0 in 74% of turn-help
# time. The turn-help floor is now the plan's own feedforward. Open-loop replay
# through the GM limiter, 12-11..13: see the commit message.
TURN_HELP_MAX_SPEED = 50.0 / 3.6


class DriverHelpFloor:
  """Track a driver helping the turn; update() returns the turn's lateral
  accel direction (+1/-1) while the command must not point against it, else 0."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.direction = 0.0
    self.by_turn = False
    self.off_t = 0.0

  def update(self, v_ego, driver_torque, desired_lat_accel, turn_dir=0.0):
    """turn_dir: lateral accel direction of an active nav turn desire (+1/-1), else 0."""
    # Driver torque pushes lateral accel toward -sign(driver_torque).
    des_dir = 1.0 if desired_lat_accel > 0 else -1.0
    if self.direction == 0.0:
      if (turn_dir != 0.0 and v_ego < TURN_HELP_MAX_SPEED and
          -driver_torque * turn_dir >= DRIVER_HELP_ON_NM):
        self.direction = turn_dir
        self.by_turn = True
        self.off_t = 0.0
      elif (v_ego < DRIVER_HELP_MAX_SPEED and abs(desired_lat_accel) >= DRIVER_HELP_DES_MIN and
            -driver_torque * des_dir >= DRIVER_HELP_ON_NM):
        self.direction = des_dir
        self.by_turn = False
        self.off_t = 0.0
    else:
      help_nm = -driver_torque * self.direction
      self.off_t = self.off_t + DT_CTRL if help_nm < DRIVER_HELP_OFF_NM else 0.0
      if self.off_t >= DRIVER_HELP_OFF_S - 1e-6:
        self.reset()
      elif self.by_turn:
        if v_ego >= TURN_HELP_MAX_SPEED:
          self.reset()
      elif (abs(desired_lat_accel) < DRIVER_HELP_DES_OFF or
            v_ego >= DRIVER_HELP_MAX_SPEED or des_dir != self.direction):
        self.reset()
    return self.direction


class LatControlTorque(LatControl):
  def __init__(self, CP, CI):
    super().__init__(CP, CI)
    self.pid = PIDController(
      CP.lateralTuning.torque.kp,
      CP.lateralTuning.torque.ki,
      k_f=CP.lateralTuning.torque.kf,
      pos_limit=self.steer_max,
      neg_limit=-self.steer_max)
    self.torque_from_lateral_accel = CI.torque_from_lateral_accel()
    self.use_steering_angle = CP.lateralTuning.torque.useSteeringAngle
    self.steering_angle_deadzone_deg = CP.lateralTuning.torque.steeringAngleDeadzoneDeg
    # Fixed for the life of the controller, and the deadzone curvature below
    # needs it in radians on every frame.
    self.steering_angle_deadzone_rad = math.radians(self.steering_angle_deadzone_deg)
    self.fixed_torque_params = {
      'latAccelFactor': float(clip(
        CP.lateralTuning.torque.latAccelFactor,
        LAT_ACCEL_FACTOR_MIN, LAT_ACCEL_FACTOR_MAX)),
      'latAccelOffset': float(clip(
        CP.lateralTuning.torque.latAccelOffset,
        -LAT_ACCEL_OFFSET_MAX, LAT_ACCEL_OFFSET_MAX)),
      'friction': float(clip(
        CP.lateralTuning.torque.friction,
        FRICTION_MIN, FRICTION_MAX)),
    }
    self._last_requested_steer = 0.0
    self._last_applied_steer = 0.0
    self.driver_help = DriverHelpFloor()
    # Lateral accel direction of the nav turn desire (+1/-1, 0 = none); set by
    # controlsd from lateralPlan.desire before update().
    self.turn_dir = 0.0

  def reset(self):
    super().reset()
    self.pid.reset()
    self.driver_help.reset()
    self._last_requested_steer = 0.0
    self._last_applied_steer = 0.0

  def update_ntune_torque_params(self, latAccelFactor, friction):
    """Apply the current ntune request to the parameters used for torque control."""
    self.fixed_torque_params['latAccelFactor'] = float(clip(
      float(latAccelFactor), LAT_ACCEL_FACTOR_MIN, LAT_ACCEL_FACTOR_MAX))
    self.fixed_torque_params['friction'] = float(clip(
      float(friction), FRICTION_MIN, FRICTION_MAX))

  def set_path_stability(self, active, range_m=0.0, flips=0):
    # Compatibility hook. Official-style torque control is not modified by a
    # custom path-state machine.
    del active, range_m, flips

  def get_dynamic_debug_torque_params(self):
    """The torque values that actually move, for controlsState.

    This used to return thirty entries, twenty-five of them literals describing
    a dynamic-authority feature that is not implemented here. controlsd wrote
    every one of them into a 100 Hz message that nothing reads back, so only
    the five live values are returned now.
    """
    params = self.fixed_torque_params
    requested = float(self._last_requested_steer)
    return {
      'latAccelFactor': float(params['latAccelFactor']),
      'friction': float(params['friction']),
      'lowSpeedTorqueRawSteer': requested,
      'lowSpeedTorqueGuardedSteer': requested,
      'lowSpeedTorqueAppliedSteer': float(self._last_applied_steer),
    }

  def update(self, active, CS, VM, params, last_actuators, steer_limited,
             desired_curvature, desired_curvature_rate, llk):
    del desired_curvature_rate
    pid_log = log.ControlsState.LateralTorqueState.new_message()

    if CS.vEgo < MIN_STEER_SPEED or not active:
      output_torque = 0.0
      angle_steers_des = 0.0
      pid_log.active = False
      self.driver_help.reset()
      self._last_requested_steer = 0.0
      self._last_applied_steer = 0.0
    else:
      if self.use_steering_angle:
        actual_curvature = -VM.calc_curvature(
          math.radians(CS.steeringAngleDeg - params.angleOffsetDeg),
          CS.vEgo, params.roll)
        # calc_curvature() with roll=0 is curvature_factor(u) * sa / sR plus a
        # roll compensation of exactly zero, so call the half that does the
        # work. Same value, one fewer slip-factor-dependent term per frame.
        curvature_deadzone = abs(
          VM.curvature_factor(CS.vEgo) * self.steering_angle_deadzone_rad / VM.sR)
      else:
        actual_curvature_vm = -VM.calc_curvature(
          math.radians(CS.steeringAngleDeg - params.angleOffsetDeg),
          CS.vEgo, params.roll)
        actual_curvature_llk = llk.angularVelocityCalibrated.value[2] / CS.vEgo
        actual_curvature = interp(
          CS.vEgo, [2.0, 5.0],
          [actual_curvature_vm, actual_curvature_llk])
        curvature_deadzone = 0.0

      desired_lateral_accel = desired_curvature * CS.vEgo ** 2
      actual_lateral_accel = actual_curvature * CS.vEgo ** 2
      lateral_accel_deadzone = curvature_deadzone * CS.vEgo ** 2
      lat_accel_factor = self.fixed_torque_params['latAccelFactor']
      low_speed_factor = min(
        interp(CS.vEgo, LOW_SPEED_FACTOR_BP_MS, LOW_SPEED_FACTOR_V),
        max(0.0, (MAX_EFFECTIVE_KP * lat_accel_factor - 1.0) * CS.vEgo ** 2))
      setpoint = desired_lateral_accel + low_speed_factor * desired_curvature
      measurement = actual_lateral_accel + low_speed_factor * actual_curvature
      error = setpoint - measurement

      torque_params = self.fixed_torque_params
      pid_log.error = self.torque_from_lateral_accel(
        lateral_accel_value=error,
        torque_params=torque_params)
      feedforward = self.torque_from_lateral_accel(
        lateral_accel_value=(
          desired_lateral_accel -
          params.roll * ACCELERATION_DUE_TO_GRAVITY),
        torque_params=torque_params,
        lateral_accel_error=error,
        lateral_accel_deadzone=lateral_accel_deadzone,
        friction_compensation=True)
      # Keep the integrator frozen only at very low speed. Steering is already
      # active from about 10 km/h on this GM setup, so freezing I all the way to
      # 18 km/h can leave persistent curvature error in tight low-speed turns.
      freeze_integrator = bool(
        steer_limited or CS.steeringPressed or CS.vEgo < 3.5)
      output_torque = self.pid.update(
        pid_log.error,
        feedforward=feedforward,
        speed=CS.vEgo,
        freeze_integrator=freeze_integrator)
      yield_cap = driver_yield_limit(
        CS.vEgo, CS.steeringTorque, output_torque,
        desired_lateral_accel, actual_lateral_accel)
      if yield_cap is not None:
        output_torque = clip(output_torque, -yield_cap, yield_cap)
      help_dir = self.driver_help.update(CS.vEgo, CS.steeringTorque, desired_lateral_accel,
                                         self.turn_dir)
      if help_dir != 0.0:
        floor = 0.0
        if self.driver_help.by_turn:
          # Nav turn: keep at least the plan's own feedforward toward the
          # turn (no error-based friction, which backs off once the hand has
          # the car past the plan). See TURN_HELP_* above.
          plan_ff = self.torque_from_lateral_accel(
            lateral_accel_value=(
              desired_lateral_accel -
              params.roll * ACCELERATION_DUE_TO_GRAVITY),
            torque_params=torque_params,
            lateral_accel_error=0.0,
            lateral_accel_deadzone=lateral_accel_deadzone,
            friction_compensation=True)
          floor = clip(plan_ff * help_dir, 0.0, self.steer_max)
        if help_dir > 0:
          output_torque = max(output_torque, floor)
        else:
          output_torque = min(output_torque, -floor)

      angle_steers_des = math.degrees(
        VM.get_steer_from_curvature(
          -desired_curvature, CS.vEgo, params.roll)
      ) + params.angleOffsetDeg
      self._last_requested_steer = float(-output_torque)
      try:
        self._last_applied_steer = float(last_actuators.steer)
      except Exception:
        self._last_applied_steer = 0.0

      pid_log.active = True
      pid_log.p = self.pid.p
      pid_log.i = self.pid.i
      pid_log.d = self.pid.d
      pid_log.f = self.pid.f
      pid_log.output = -output_torque
      pid_log.actualLateralAccel = actual_lateral_accel
      pid_log.desiredLateralAccel = desired_lateral_accel
      pid_log.saturated = self._check_saturation(
        self.steer_max - abs(output_torque) < 1e-3,
        CS, steer_limited)

    return -output_torque, angle_steers_des, pid_log
