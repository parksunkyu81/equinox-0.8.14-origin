import math

from cereal import log
from common.realtime import DT_MDL
from common.conversions import Conversions as CV
from common.params import Params
from selfdrive.controls.lib.atc_desire import (
  SideState, classify_maneuver_type, BLINKER_NONE, BLINKER_LEFT, BLINKER_RIGHT,
)

AUTO_LCA_START_TIME = 1.0

LaneChangeState = log.LateralPlan.LaneChangeState
LaneChangeDirection = log.LateralPlan.LaneChangeDirection
Desire = log.LateralPlan.Desire

# Lane change minimum, for the driver blinker and AutoTurnControl alike. Was 50
# km/h (comma's value), then 30 (carrot's) until 2026-11-22; 10 is where LKAS
# itself stops on this car. Turns have no minimum.
LANE_CHANGE_SPEED_MIN = 10 * CV.KPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
# Side Blind Zone Alert on the driver-blinker path. A lane change toward a side
# with a car in its blind zone does not start -- no nudge overrides it -- and
# stays held BSM_HOLD_S after the alert clears (the ATC path already holds the
# same 2 s through SideState.update_obstacles). One that has just started is
# taken back to the lane if the alert comes up within BSM_ABORT_S.
BSM_HOLD_S = 2.0
BSM_ABORT_S = 1.0
# A wall, guardrail or kerb on the change side: the model's road edge (1 s
# ahead) closer than WALL_EDGE_M to our lane line for WALL_HOLD_S stops the
# start, at any speed. The edge reads 1.4-2.4 m at real walls and 1.2-2.2 m with
# a real lane there, so no cut splits them; on 1,092 segments (2026-11-18..25,
# 191 starts, 107 into the next lane) 1.5 m held back 4 real lane changes and
# caught the median fence of 2026-11-24--03-11-42 and the kerbs and walls on the
# right, but not the 2026-11-25 concrete barrier (read 1.9 m).
WALL_EDGE_M = 1.5
WALL_HOLD_S = 0.5
ATC_LANE_CHANGE_SPEED_MIN = LANE_CHANGE_SPEED_MIN
# Under 30 km/h a blinker is as often a turn or a merge in a queue as a lane
# change, and the car has no blind-spot signal, so a low-speed lane change:
#   - starts only on the driver's nudge toward that side, never on the
#     automatic timer (AutoLaneChangeEnabled) or on the blinker alone (ATC);
#   - needs room on that side (a lane, or a road edge more than a lane away).
#     The driver turn below wants the opposite (no lane, no edge), so the two
#     never both read true: at an intersection mouth the blinker turns.
# The default; the LaneChangeLowSpeed param (community menu: 30 / 40 / 50 / 60
# km/h, 2026-11-24) moves it, read once when plannerd starts.
LANE_CHANGE_LOW_SPEED = 30 * CV.KPH_TO_MS
LANE_CHANGE_LOW_SPEED_CHOICES_KPH = (30, 40, 50, 60)


def lane_change_low_speed(params):
  """LaneChangeLowSpeed [km/h] -> m/s; anything not offered in the menu reads as 30."""
  try:
    kph = int(params.get("LaneChangeLowSpeed", encoding='utf8') or 0)
  except (TypeError, ValueError):
    kph = 0
  return (kph if kph in LANE_CHANGE_LOW_SPEED_CHOICES_KPH else 30) * CV.KPH_TO_MS
# ATC lane change: the driver's blinker on the instruction's side must be seen
# this long. A tap of the lever (the three-flash lane-change blink) shows for
# 1.0-2.3 s in carState on this car (19 short runs, 2026-11-22 rlogs), so a
# tap is enough.
ATC_TAP_S = 0.5
# The ATC tap works from this speed (2026-11-23: was LANE_CHANGE_LOW_SPEED,
# 30 km/h; the pre-turn lane changes on the 22-42-17 drive came at 13-23 km/h).
ATC_TAP_SPEED_MIN = 15 * CV.KPH_TO_MS
# Under a fork instruction ("fork left/right") with the driver's blinker on the
# fork's side, the driver pushing the wheel that way this long starts the change
# without SideState.room, and also inside ATC_FORK_NO_LANE_CHANGE_M (2026-12-08,
# on request). At an exit the new lane has no outer line yet (prob 0.0-0.1) and
# the road edge reads 0.6-3.0 m from our line, so room stayed false: of 13 fork
# blinkers (2026-11-23..12-07) 2 finished; on 2026-12-06--07-17-49 (1666 s,
# 2264 s) the blinker went on at 148-158 m, the change waited 6-8 s on 공간 없음
# while the driver pushed toward the exit for 2.5-3 s, the 60 m block followed
# and the car went straight past the fork. A car beside still holds it.
# After the driver cancelled the fork ("fork ... canceled": a push the other way,
# auto_turn_control.FORK_CANCEL_PRESS_S) the push works again once the blinker
# toward the fork is put on afresh (2026-12-08: on 12-07--00-20-30 the driver
# cancelled at 297 m, put the blinker back on at 137 m and changed lanes).
ATC_FORK_PUSH_S = 0.3

# lateralPlan.laneChangeHoldReason (_hold_reason): why a waiting change that
# would otherwise start cannot start now.
HOLD_NONE = 0
HOLD_SIDE_CAR = 1    # a car in the blind zone on that side (or within the BSM hold after it)
HOLD_NO_ROOM = 2     # no lane / room seen on that side, or a wall right beyond our line

# Driver-blinker turn (no navigation). The driver's blinker alone, between 5
# and 30 km/h, sends a turn desire once the road opens on that side: no lane and
# no road edge there, open space beyond 4 m, for 0.25 s. carrot's
# classify_maneuver_type was too loose without a navigation instruction: in the
# outermost lane "no next lane" scores on its own, and replaying 2026-11-22
# (21 driver blinker episodes) it fired in 7 that were not turns (a lane change
# at 19-30 km/h, creeping in a queue); this gate fired in none of them and in 7
# of the 9 real turns (5 of 6 right turns before the wheel moved; left turns face
# the oncoming lanes, so their side rarely opens). Starts only while rolling, so
# a blinker held at a red light does not spend the model's one-frame desire
# pulse before the car moves, and not once the wheel is already well into the turn.
# It may take over a low-speed lane change still waiting for the nudge
# (preLaneChange), never one already moving.
DRIVER_TURN_SPEED_MIN = 5 * CV.KPH_TO_MS
# Fixed at 30 whatever LaneChangeLowSpeed says: a blinker-only turn above that is
# not an intersection turn.
DRIVER_TURN_SPEED_MAX = 30 * CV.KPH_TO_MS
DRIVER_TURN_EDGE_FAR_M = 4.
DRIVER_TURN_OPEN_FRAMES = 5
DRIVER_TURN_MAX_WHEEL_DEG = 90.
DRIVER_TURN_BLINKER_OFF_S = 0.5   # blinker back off (lever self-cancel): turn over

DESIRES = {
  LaneChangeDirection.none: {
    LaneChangeState.off: Desire.none,
    LaneChangeState.preLaneChange: Desire.none,
    LaneChangeState.laneChangeStarting: Desire.none,
    LaneChangeState.laneChangeFinishing: Desire.none,
  },
  LaneChangeDirection.left: {
    LaneChangeState.off: Desire.none,
    LaneChangeState.preLaneChange: Desire.none,
    LaneChangeState.laneChangeStarting: Desire.laneChangeLeft,
    LaneChangeState.laneChangeFinishing: Desire.laneChangeLeft,
  },
  LaneChangeDirection.right: {
    LaneChangeState.off: Desire.none,
    LaneChangeState.preLaneChange: Desire.none,
    LaneChangeState.laneChangeStarting: Desire.laneChangeRight,
    LaneChangeState.laneChangeFinishing: Desire.laneChangeRight,
  },
}

TURN_LEFT, TURN_RIGHT, TURN_NONE = Desire.turnLeft, Desire.turnRight, Desire.none

ATC_LANE_TYPES = ("fork left", "fork right", "atc left", "atc right")

# Turn latch. Once a turn desire starts it stays on until the car has turned.
# carrot dropped it when the wheel passed 80 deg and the model's yaw rate was
# falling, i.e. at the apex, and the navigation moves on to the next
# instruction a few metres past the turn point, which also ended it: replaying
# 2026-11-22--01-11-43 (12 intersection turns) the desire lasted ~2 s per turn.
# Heading is integrated from the wheel angle (Equinox geometry; carState.yawRate
# reads 0 for whole segments on this car).
TURN_LATCH_WHEELBASE = 2.72
TURN_LATCH_STEER_RATIO = 16.8
TURN_DONE_HEADING_DEG = 45.   # turned at least this much ...
TURN_DONE_WHEEL_DEG = 45.     # ... and the wheel is unwinding below this
TURN_DONE_MAX_HEADING_DEG = 100.  # or turned this much, whatever the wheel
TURN_ABORT_DIST_M = 120.      # still not turned this far after the start (approach <= 60 m + arc)
TURN_ABORT_WRONG_DEG = 30.    # turned this much the other way
TURN_ABORT_SPEED = 40 * CV.KPH_TO_MS
TURN_REARM_S = 10.            # after a finished turn, no new turn desire for this long
# ... unless the navigation shows a new turn point: one this much farther than
# what is left of the point the car turned at (its distance when the turn
# started, minus the distance driven since). The lift is for ATC turns only and
# only once that new point is inside ATC_TURN_FORCE_M, so a lever left on
# after the turn still cannot send the car into a driveway before it.
# 2026-11-24--01-18-04 at 784 s: a second left turn 16 s after the first; the
# navigation already showed the next point (67 m) before the first turn ended,
# but the rearm held the desire until exactly 10 s after it -- 19 m before the
# point instead of 40 -- and the driver turned the wheel himself.
TURN_REARM_NEW_POINT_M = 20.
# ATC turn stage: with the driver's blinker on the turn's side and the point
# this close, it is a turn whatever the road edge reads. 2026-11-22--22-42-17
# at 1453.5 s: a T-junction left turn 25.7 m ahead; the cross road was not in
# view yet (left edge < 4 m), so the blinker armed a lane change and the turn
# desire never came; the model only bent the path by itself 2 s later.
# 30 -> 40 m on 2026-11-24 after replaying 32 driven ATC turns (five drives,
# 11-22 22-42-17 .. 11-23 08-45-38) at 0/20/30/40/50 m: most turns get the
# desire ~4 s ahead from the road opening anyway; 40 m moved the latest 10%
# from 2.9 to 3.7 s ahead (four turns 0.7-1.5 s earlier), while the desire
# time before the road opened stayed 4.2 -> 4.3 s. 50 m gained no more on
# the late turns and only reaches further toward driveways before the point.
ATC_TURN_FORCE_M = 40.
# ... but no ATC turn desire before the point is inside turn_start_m(v):
# ATC_TURN_START_BASE_M + v * ATC_TURN_START_S, between ATC_TURN_START_MIN_M
# and ATC_TURN_FORCE_M. A blinker put on earlier (to move toward the turn
# lane, or just early) is held as the go-ahead and waits. Before 2026-11-27
# the turn could start much earlier: at 40 m, or anywhere on the instruction
# when the road edge on that side read more than 4 m away (carrot's
# classify_maneuver_type), which on a multi-lane road it does in every lane
# but the outermost. On 2026-11-27--01-27-06 two left turns started at 42.7 m
# that way and the car steered 50 deg left 35-42 m out, before the driver had
# reached the turn lane. Where real turns start: the heading reached 10 deg
# toward the side at a navigation distance of p50 12 m, p75 20 m, p90 28 m
# (121 navigation turns, 2026-11-22..25). The model bends 1-1.5 s after the
# desire pulse, and on 2026-11-25 moving the desire from 40 m to 15-25 m did
# not delay the bend in the three late slow turns (on-device modeld replay).
# When the road opens on that side (no lane, no edge, open beyond 4 m: the
# blinker-only turn's gate, which multi-lane roads do not pass) the
# intersection is in view and the turn may start from ATC_TURN_FORCE_M.
# 15 + 2 s: 23 m at 15 km/h, 26 m at 20, 32 m at 30, 40 m from 45. Navigation
# distance is off by +-10 m, so no distance alone fits every turn. Replay of
# 94 navigation turns on 17 drives (2026-11-22..27; desire start vs the real
# heading reaching 10 deg): starts beyond 30 m 65 -> 16, more than 4 s before
# the turn 53 -> 24, less than 0.5 s before it 0 -> 6, median lead 4.9 ->
# 3.0 s. 10 + 2 s had 11 late, 20 + 2 s 32 early.
ATC_TURN_START_BASE_M = 15.
ATC_TURN_START_S = 2.
ATC_TURN_START_MIN_M = 15.
# Right turns start this much further out (2026-12-01, on request). A right
# turn takes the near corner: over 113 navigation turns (2026-11-22..25 and
# 12-01) the heading reached 10 deg at a navigation distance of p50 17.4 m for
# right turns against 10.2 m for left. On 12-01--07-52-24 (4565 s, 12 km/h)
# the driver was already turning at 24-29 m and the desire came at 24 m.
ATC_TURN_RIGHT_EXTRA_M = 7.
# Already in the last lane on the turn's side, with the driver's blinker that
# way: the turn may start from this far out (2026-12-05, on request). On
# 2026-12-05--06-12-44 the car steered only 2 of 16 blinker turns: in three
# (492, 1572, 1711 s) the desire came at 25-43 m but the car was turning at a
# navigation distance of 15-35 m, 1.0-1.7 s later, and the driver had the
# wheel first; in another (887 s) the blinker went on at "atc left" 59 m and
# stayed a waiting lane change through the turn. The last-lane condition keeps
# the 2026-11-27--01-27-06 case out: two left turns started at 42.7 m from an
# inner lane and the car steered before it reached the turn lane. A left turn
# from any lane was let back in the same day (747c3f4d, 0716274f) and taken
# out again on 2026-12-07: on 2026-12-06--11-22-29 it started both left turns
# at 43-48 m, the car steered 7-20 deg left from 40 m, and the driver pushed
# it back at 28-33 m, which cancelled the turn for good (1680, 1699 s).
ATC_TURN_LAST_LANE_M = 60.


def turn_start_m(v_ego, right=False):
  base = ATC_TURN_START_BASE_M + max(0., v_ego) * ATC_TURN_START_S
  if right:
    base += ATC_TURN_RIGHT_EXTRA_M
  return min(ATC_TURN_FORCE_M, max(ATC_TURN_START_MIN_M, base))
# No lane change starts this close to an ATC turn point: the blinker waits as
# the turn, and ATC_TURN_FORCE_M turns it into the turn desire.
# 2026-11-24--01-18-04 at 747 s: the blinker put on 132 m before a left turn
# (navigation "atc left", the pre-turn lane stage) started a lane change only
# at 50 m, when room showed on the left; it ended 6 m before the point, the
# turn desire came there, and the turn was sharp with a -69 deg swing after it.
# 60 -> 100 m (2026-11-24, on request): five ATC lane changes the driver's hand
# cancelled that day (02-56-54 164 s, 03-11-42 896 s and 986 s, 06-07-36 597 s,
# 07-10-51 1175 s) had started 68-150 m before a left turn from the blinker the
# driver had put on for that turn; the blinker stayed on and the car turned left
# after each. 100 m stops the 68, 88 and 89 m ones; the day's completed ATC lane
# changes all started 123 m or further out.
ATC_TURN_NO_LANE_CHANGE_M = 100.
# A blinker on the turn's own side is the turn signal, not a lane request: no
# lane change toward the turn starts this far out of the point, at any stage of
# the instruction (prepare / atc / turn). The blinker waits and becomes the turn
# at turn_start_m(v) (2026-12-08, on request: "dangerous"). On the 2026-12-07
# drives seven turn-side lane changes started 111-334 m out (00-20-30 656 s
# 334 m, 2404 s 134 m, 2506/2512 s 264/222 m; 06-54-05 1643 s 118 m; 09-03-23
# 132 s 111 m, 342 s 265 m), all under the turn's own instruction, and the
# driver pushed every one of them back.
ATC_TURN_SIDE_NO_LANE_CHANGE_M = 500.
# No lane change starts this close to a fork (나들목 / 갈림길) point either, on
# any path: the ATC tap, the driver path's automatic start or a nudge, and on
# either side. The ATC rule above was made for turns only, and the driver path
# had none. Over 56 drives (2026-11-22..12-01) the lane changes that started
# 8-47 m before a fork point were all fought or cut short by the driver's hand
# (12-01--07-52-24 4318 s at 22 m, 4347 s at 47 m with -3.8 torque against it,
# which still finished 7 m out), while those from 74-81 m were not. 60 m sits
# between. Moving to the exit lane is what a fork asks for, so the limit is
# kept well short of the turn's 100 m. A change already under way finishes.
ATC_FORK_NO_LANE_CHANGE_M = 60.
ATC_TURN_TYPES = ("atc left", "atc right", "turn left", "turn right")

# Turn desire re-pulse. modeld hands the model a desire only on its rising
# edge (driving.cc: "desire input is just a pulse"), and the model forgets it
# while the car waits: on the 2026-11-22/23 drives, 9 turns held the desire
# 17-124 s at a standstill, and at the launch the model's turn probability had
# fallen from 0.25-0.95 to 0.00-0.36, its path pointing straight in 8. So while
# stopped with a turn desire out, and once more as the car moves off after at
# least TURN_REPULSE_STOP_S, the published desire drops to none for
# TURN_REPULSE_GAP_FRAMES model frames, which modeld turns into a fresh pulse.
# The latch and every other state keep the turn; only the output blinks.
TURN_REPULSE_STOP_V = 1. * CV.KPH_TO_MS
TURN_REPULSE_LAUNCH_V = 2. * CV.KPH_TO_MS
TURN_REPULSE_STOP_S = 3.
TURN_REPULSE_PERIOD_S = 2.5
TURN_REPULSE_GAP_FRAMES = 2
# Near-point re-pulse. An ATC turn desire starts ATC_TURN_FORCE_M (40 m) out,
# which at 10-20 km/h is 7-10 s before the turn, and the model does not hold a
# pulse that long. On 2026-11-25--06-53-47 three slow left turns (boot t 774,
# 794, 834 s; 10-19 km/h) kept the path straight or bent it RIGHT (+1..+6 m at
# 30 m, the model's turnLeft and turnRight states level at 0.3-0.5) and only
# turned left 9-15 m from the point; the driver braked to 7 km/h, under the
# LKAS cut-off, and turned the wheel 400 deg himself. The same drive's turns at
# 22-40 km/h bent the path 1-1.5 s after the pulse. Two desire blinks in the
# slow turns (799.56, 839.01) were followed by the left turn 1.5-2.5 s later.
# So while moving with an ATC turn desire and the point inside
# TURN_NEAR_REPULSE_M, the desire is re-pulsed every TURN_REPULSE_PERIOD_S as
# long as the model's path at TURN_NEAR_PATH_X is not yet TURN_NEAR_BENT_M
# toward the turn side (on that drive bent paths read 3-25 m there, unbent
# ones -0.6..+3.6 m the wrong way). Not once the car has turned
# TURN_NEAR_MAX_HEADING_DEG toward the side: on the turn's exit the path
# straightens and reads "unbent" too (replay of that drive: 2 such exit
# pulses, 0.6-5.4 m from the point after 60-90 deg), and a turn pulse there
# would hold the model in the turn. Nor inside TURN_NEAR_MIN_M: the model took
# 1.5-2.5 s to turn after a pulse, too late from there, and the navigation
# distance lags (one 2.6 m pulse in that replay came after the point).
TURN_NEAR_REPULSE_M = 25.
TURN_NEAR_MIN_M = 8.
TURN_NEAR_MAX_HEADING_DEG = 15.
TURN_NEAR_PATH_X = 20.
TURN_NEAR_BENT_M = 2.
# Past-point re-pulse. The navigation's turn point can come well before the
# real corner, and at it the instruction moves on to the next one, so the
# near re-pulse (keyed to the live navigation distance) stops just when it is
# needed. 2026-12-07--06-54-05: two right turns (1100, 1949 s) got the desire
# at 25-34 m and the model's turnRight rose to 0.93-0.99, but the corner came
# 51 and 18 m past the navigation point; by then the model's turn probability
# was 0.01-0.20, the path straight, and the driver turned the wheel himself
# (-2.4..-2.8). The left turns of that drive were turned 3-10 m before the
# point. So while an ATC turn is latched, from the point (by the car's own
# travel since the turn started: turn_point_left) to TURN_PAST_POINT_M past
# it, the same re-pulse runs with the same guards (path still unbent, heading
# under TURN_NEAR_MAX_HEADING_DEG). The 0..TURN_NEAR_MIN_M gap before the
# point stays quiet. The latch itself still ends at TURN_ABORT_DIST_M.
TURN_PAST_POINT_M = 60.

# Driver cancel lock. The driver steering against a turn desire (or putting
# the other blinker on) ends it ("cancel" in _apply_turn_latch). Before
# 2026-11-27 the very next model frame started it again -- the blinker was
# still on and the point still inside ATC_TURN_FORCE_M -- so the car pulled
# left again 0.05-0.6 s after every push: on 2026-11-27--01-27-06 one left
# turn (boot t 492-501 s, 38 -> 9 m out) started 5 times against the driver,
# and three others 2-3 times each. Now a cancelled turn stays off until the
# driver's blinker has gone off and come on again (a fresh go-ahead), for
# the ATC and the blinker-only turn alike. Since that is now final, a push
# must last TURN_CANCEL_PRESS_S: on that drive the deliberate ones lasted
# 0.25-3.4 s, while a hand catching the wheel mid-turn read steeringPressed
# for 0.10-0.15 s (5 of 12 cancels, e.g. 239.1 s at 84 deg in a turn the car
# then finished). The other blinker still cancels at once.
TURN_CANCEL_PRESS_S = 0.2
# A hold already there when the turn starts is not a cancel (2026-12-01, on
# request). 12-01--07-07-23 at 1041.8 s: the driver had held the wheel with
# -1.3..-2.5 (rightward) since before a left turn's desire; the latch read it
# as a 0.2 s push back and ended the turn as the wheel began to turn left (the
# car still turned on the model alone). Such a hold is ignored until the hand
# lets go for TURN_HOLD_RELEASE_S; a push that starts after that cancels as
# before, and a push this hard cancels even while the hold is ignored.
TURN_HOLD_RELEASE_S = 0.3
TURN_CANCEL_HARD_TORQUE = 3.0
# Once the car has turned this far, a push back is the hand catching the
# spinning wheel, not a cancel (only a TURN_CANCEL_HARD_TORQUE push still is).
# Same 07-07-23 turn: the hand let go for 1.3 s, then caught the wheel at
# 136 deg, ~13 deg into the turn, for 0.23 s. The 11-27 deliberate cancels
# came before the turn began; its mid-turn catches (e.g. 239.1 s at 84 deg)
# were the false ones.
TURN_CANCEL_MAX_HEADING_DEG = 10.
# ... but a push with the wheel already this far the other way is the driver
# winning against the turn, and cancels whatever came before: on
# 11-27--01-27-06 (497-501 s) the driver held a left turn off at 21-9 m with
# the wheel at -17..-36 deg; without this rule the desire stayed on.
TURN_CANCEL_WHEEL_AGAINST_DEG = 5.
# A push back before the turn has begun -- no heading gained yet and the ATC
# point still beyond turn_start_m(v) -- is the driver holding off an early
# start, not refusing the turn: the desire pauses and starts again by itself
# once the point is inside turn_start_m(v), with no blinker off -> on.
# 2026-12-06--11-22-29: both left turns (1680, 1699 s) started at 43-48 m, the
# car steered 7-20 deg left from 40 m, the driver pushed it back at 28-33 m
# (0.6-1.0 s, -1.2..-2.6), and the cancel lock left both turns without a
# desire at the intersection; turn_start_m was 22-24 m there. The other
# blinker, and any push once the point is inside turn_start_m, still cancel.
TURN_EARLY_PAUSE_MAX_HEADING_DEG = TURN_CANCEL_MAX_HEADING_DEG


class DesireHelper:
  """Lane change / turn desire.

  Two paths share one lane-change state:
    - the driver's blinker alone: the original 0.8.14 logic (_update_legacy),
      for lane changes from 10 km/h (nudge and room on that side under 30,
      LANE_CHANGE_LOW_SPEED); and under 30, a turn desire when the road opens
      on that side (_update_driver_turn, DRIVER_TURN_*), held by the turn latch
      until the turn is done or the blinker goes off;
    - an AutoTurnControl request (navigation turn / fork / pre-turn lane
      change), alone or with the driver's blinker on the same side: carrot's
      DesireHelper logic (_update_atc), ported from carrotpilot carrot-wip
      77dd33357a73 desire_helper.py with its default settings
      (LaneChangeNeedTorque 0, LaneChangeBsd 0, LaneLineCheck 0,
      LaneChangeDelay 0). Left out: the Tesla / HKG lamp control, voice and
      Bluetooth requests, the lever counters and the App LANECHANGE command
      -- none exist on this car.
  A driver blinker opposite to the ATC side cancels ATC until the navigation
  instruction changes (carrot's atc_active = 2) and hands back to the legacy path.

  Departure from carrot: an ATC lane change (fork / pre-turn lane) never starts
  on the navigation alone. carrot lights the lamp itself; this car cannot
  (gm/carcontroller.py sends no turn signal), has no blind-spot signal, and its
  camera cannot tell a centre line from a lane line. From 15 km/h the driver's
  blinker on the instruction's side -- a tap is enough -- moves the car one
  lane when there is room there; under 15 the driver changes lanes by hand. An ATC
  intersection turn still sends the turn desire, after the driver's blinker on
  the same side. A push of the wheel toward that side no longer starts it (it
  did until 2026-11-27): close to the point that push is mostly the driver moving into
  the turn lane by hand, and on 2026-11-27--01-27-06 it started two left turns
  30-35 m early with no blinker on (boot t 170.0 and 457.2 s).
  """

  def __init__(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.lane_change_ll_prob = 1.0
    self.keep_pulse_timer = 0.0
    self.prev_one_blinker = False
    self.desire = Desire.none
    self.bsm_hold_s = {'left': 0.0, 'right': 0.0}   # BSM_HOLD_S countdown per side
    self.wall_s = {'left': 0.0, 'right': 0.0}       # road edge inside WALL_EDGE_M this long

    params = Params()
    self.lane_change_enabled = params.get_bool('LaneChangeEnabled')
    self.auto_lane_change_enabled = params.get_bool('AutoLaneChangeEnabled')
    self.lane_change_low_speed = lane_change_low_speed(params)
    self.auto_lane_change_timer = 0.0
    self.prev_torque_applied = False

    # ── AutoTurnControl (carrot) ──
    self.left = SideState("left")
    self.right = SideState("right")
    self.maneuver_type = "none"     # "none" / "turn" / "lane_change"
    self.turn_direction = TURN_NONE
    self.enable_turn_desires = True
    self.turn_desire_state = False
    self.turn_disable_count = 0
    self.turn_point_left = 0.        # what is left of the point the last turn was for [m]
    self.turn_had_point = False      # the latched turn started with a navigation point ahead
    self.turn_rearm_new_point = False  # navigation shows a new point (TURN_REARM_NEW_POINT_M)
    self.blinker_ignore = False
    self.atc_type = ""
    self.atc_active = 0             # 0: none, 1: ATC acting, 2: cancelled by an opposite driver blinker
    self.auto_lane_change_enable = False
    self.next_lane_change = False
    self.prev_desire_enabled = False
    self.prev_atc_below_speed = False   # last ATC frame was under ATC_LANE_CHANGE_SPEED_MIN
    self.prev_driver_enabled = False
    self.atc_owner = False         # the current maneuver belongs to the ATC path
    self.atc_turn_confirmed = False  # driver confirmed this ATC turn (blinker)
    # driver cancel lock (see the comment above DesireHelper)
    self.turn_cancel_lock = False
    self.turn_cancel_saw_off = False   # the blinker has been off since the cancel
    self.turn_early_pause = False      # pushed back before the turn (TURN_EARLY_PAUSE_*)
    self.turn_opp_press_t = 0.         # driver pushing against the latched turn this long
    # Time since the driver last pressed the wheel each way (TURN_HOLD_RELEASE_S).
    self.drv_free_left_t = 1e3
    self.drv_free_right_t = 1e3
    self.turn_hold_ignore = False      # a hold already there at the turn's start
    self.turn_hold_free_t = 0.
    self.atc_turn_open = 0             # frames the ATC side has read as open road
    self.atc_dist = 0.               # navigation distance to the point [m] (0: unknown)
    self.atc_side = BLINKER_NONE     # side of the current instruction
    self.atc_stale_blinker = BLINKER_NONE  # driver blinker already on when it started
    self.atc_tap_t = 0.              # driver's blinker on this long on the ATC path
    self.atc_tap_used = False        # this tap already moved the car one lane
    self.fork_push_t = 0.            # driver pushing toward the blinker this long (ATC_FORK_PUSH_S)
    self.fork_cancel_off = False     # the fork-side blinker went off after a fork cancel
    self.auto_start_pending = False  # waiting change will still start by itself (_auto_start_pending)
    self.hold_reason = HOLD_NONE     # why that waiting change cannot start now (_hold_reason)
    self.turn_auto_ready = False     # an ATC turn on the blinker's side will start by itself (UI)
    self.atc_blinker = BLINKER_NONE  # side ATC asks for this frame (UI / log)
    # turn latch (see TURN_DONE_*)
    self.turn_latched = TURN_NONE
    self.turn_heading_deg = 0.      # turned toward the latched side so far
    self.turn_dist_m = 0.
    self.turn_end_reason = ""
    self.sides_valid = False
    # driver-blinker turn (see DRIVER_TURN_*)
    self.turn_by_driver = False     # the latched turn came from the driver's blinker alone
    self.driver_turn_open = 0       # frames the blinker side has read as open road
    self.driver_turn_off_t = 0.     # blinker off this long during a driver turn
    # turn desire re-pulse (TURN_REPULSE_*)
    self.turn_stop_t = 0.
    self.turn_repulse_clock = 0.
    self.turn_repulse_left = 0
    self.turn_near_clock = TURN_REPULSE_PERIOD_S   # first near re-pulse fires at once
    self.modeldata = None

  # ─────────────────────────────────────────────
  # entry
  # ─────────────────────────────────────────────
  def update(self, carstate, active, lane_change_prob, modeldata=None, atc_type="", atc_dist=0.):
    self.atc_dist = float(atc_dist)
    self.modeldata = modeldata
    # New navigation turn point during or after a turn (TURN_REARM_NEW_POINT_M).
    # The blinker-only driver turn keeps the full rearm either way.
    if self.turn_latched != TURN_NONE or self.turn_disable_count > 0:
      self.turn_point_left -= max(0., carstate.vEgo) * DT_MDL
      if self.atc_dist > 0. and self.atc_dist > self.turn_point_left + TURN_REARM_NEW_POINT_M:
        self.turn_rearm_new_point = True
    else:
      self.turn_rearm_new_point = False
    self._update_blindspot_hold(carstate)
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    driver_st = (BLINKER_LEFT if carstate.leftBlinker else 0) | (BLINKER_RIGHT if carstate.rightBlinker else 0)
    if self.turn_cancel_lock:
      if driver_st == BLINKER_NONE:
        self.turn_cancel_saw_off = True
      elif self.turn_cancel_saw_off:
        self.turn_cancel_lock = False   # blinker off, then on again: a fresh go-ahead

    if modeldata is not None:
      self._process_sides(carstate, modeldata)
      self._check_desire_state(modeldata, carstate)
    else:
      self.sides_valid = False
    self._update_wall()

    if not self.lane_change_enabled or not self.sides_valid:
      atc_type = ""
    atc_st, atc_enabled = self._update_atc_blinker(atc_type, driver_st)
    self.atc_blinker = atc_st

    # A driver turn keeps the legacy path until it ends; ATC waits.
    use_atc = not self.turn_by_driver and (
      atc_st != BLINKER_NONE or (self.atc_owner and driver_st == BLINKER_NONE))
    if use_atc:
      self.driver_turn_open = 0
      self._update_atc(carstate, active, lane_change_prob, driver_st, atc_st, atc_enabled)
      self.atc_owner = (self.lane_change_state != LaneChangeState.off or
                        self.turn_direction != TURN_NONE)
    else:
      if self.atc_owner and not self.turn_by_driver:
        # Driver took over with the other blinker (or ATC ended mid-way under a
        # driver blinker): drop the ATC maneuver and let the legacy path start fresh.
        self._reset_maneuver()
        self.atc_owner = False
        self.prev_one_blinker = False
      self.prev_desire_enabled = False
      self.prev_driver_enabled = False
      self._update_legacy(carstate, active, lane_change_prob, one_blinker)
      self._update_driver_turn(carstate, active, driver_st)

    self._apply_turn_latch(carstate, active, driver_st)
    self.auto_start_pending = self._auto_start_pending(carstate, use_atc, driver_st)
    self.hold_reason = self._hold_reason(carstate, use_atc, driver_st)
    # The driver's blinker on an ATC turn's side (any stage) and nothing stops
    # the car starting that turn at turn_start_m(v): the UI's 회전 자동 시작.
    turn_side = (BLINKER_LEFT if atc_type.startswith(("turn left", "atc left")) else
                 BLINKER_RIGHT if atc_type.startswith(("turn right", "atc right")) else BLINKER_NONE)
    self.turn_auto_ready = (turn_side != BLINKER_NONE and driver_st == turn_side and
                            self.atc_dist > 0. and self.enable_turn_desires and
                            not self.turn_cancel_lock)

    if self.sides_valid:
      # carrot commits every frame: lane_change_available_released is an edge.
      self.left.commit_last()
      self.right.commit_last()
    self.prev_one_blinker = one_blinker
    self._finish_desire()
    self._turn_repulse(carstate)

  def _update_driver_turn(self, carstate, active, driver_st):
    """Start a turn desire from the driver's blinker alone (DRIVER_TURN_*)."""
    if (self.turn_by_driver or self.turn_latched != TURN_NONE or self.turn_cancel_lock or
        self.turn_early_pause):
      self.driver_turn_open = 0
      return
    left = driver_st == BLINKER_LEFT
    side = self.left if left else (self.right if driver_st == BLINKER_RIGHT else None)
    open_now = (side is not None and active and self.lane_change_enabled and self.sides_valid and
                self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange) and
                self.turn_disable_count == 0 and
                DRIVER_TURN_SPEED_MIN <= carstate.vEgo < DRIVER_TURN_SPEED_MAX and
                not side.lane_available and not side.edge_available and
                side.dist_to_edge_far > DRIVER_TURN_EDGE_FAR_M)
    self.driver_turn_open = self.driver_turn_open + 1 if open_now else 0
    wheel_toward = carstate.steeringAngleDeg * (1. if left else -1.)
    if self.driver_turn_open >= DRIVER_TURN_OPEN_FRAMES and wheel_toward < DRIVER_TURN_MAX_WHEEL_DEG:
      self.turn_direction = TURN_LEFT if left else TURN_RIGHT
      self.lane_change_direction = LaneChangeDirection.left if left else LaneChangeDirection.right
      # Drop a waiting lane change; the legacy path re-arms only on a new blinker.
      self.lane_change_state = LaneChangeState.off
      self.turn_by_driver = True
      self.driver_turn_off_t = 0.
      self.driver_turn_open = 0

  def _turn_repulse(self, carstate):
    """Blink a held turn desire to none so modeld re-pulses it (TURN_REPULSE_*)."""
    if self.desire not in (Desire.turnLeft, Desire.turnRight):
      self.turn_stop_t = 0.
      self.turn_repulse_clock = 0.
      self.turn_repulse_left = 0
      self.turn_near_clock = TURN_REPULSE_PERIOD_S
      return
    v = carstate.vEgo
    fire = False
    if v < TURN_REPULSE_STOP_V:
      self.turn_stop_t += DT_MDL
      self.turn_repulse_clock += DT_MDL
      if self.turn_repulse_clock >= TURN_REPULSE_PERIOD_S:
        self.turn_repulse_clock = 0.
        fire = True
    elif v >= TURN_REPULSE_LAUNCH_V:
      if self.turn_stop_t >= TURN_REPULSE_STOP_S:
        fire = True   # moving off after the wait
      self.turn_stop_t = 0.
      self.turn_repulse_clock = 0.
      # near the point with the path still unbent (TURN_NEAR_*)
      self.turn_near_clock += DT_MDL
      if fire:
        self.turn_near_clock = 0.
      elif (self.atc_owner and not self.turn_by_driver and
            (TURN_NEAR_MIN_M <= self.atc_dist <= TURN_NEAR_REPULSE_M or self._past_point()) and
            self.turn_heading_deg < TURN_NEAR_MAX_HEADING_DEG and
            self.turn_near_clock >= TURN_REPULSE_PERIOD_S and self._path_unbent()):
        self.turn_near_clock = 0.
        fire = True
    if fire:
      self.turn_repulse_left = TURN_REPULSE_GAP_FRAMES
    if self.turn_repulse_left > 0:
      self.turn_repulse_left -= 1
      self.desire = Desire.none

  def _past_point(self):
    """A latched ATC turn whose navigation point is behind the car, by less than
    TURN_PAST_POINT_M (TURN_PAST_POINT_M; turn_point_left from the car's travel)."""
    return (self.turn_latched != TURN_NONE and self.turn_had_point and
            -TURN_PAST_POINT_M < self.turn_point_left <= 0.)

  def _path_unbent(self):
    """The model's path at TURN_NEAR_PATH_X is less than TURN_NEAR_BENT_M toward the turn side."""
    try:
      pos = self.modeldata.position
      xs, ys = pos.x, pos.y
      for i in range(1, len(xs)):
        if xs[i] >= TURN_NEAR_PATH_X:
          x0, x1 = xs[i - 1], xs[i]
          w = (TURN_NEAR_PATH_X - x0) / (x1 - x0) if x1 > x0 else 1.
          y = ys[i - 1] + (ys[i] - ys[i - 1]) * w
          break
      else:
        return False   # path shorter than that: the car is already turning hard or stopping
    except (AttributeError, IndexError, TypeError):
      return False
    toward = -y if self.desire == Desire.turnLeft else y   # modelV2 y is + to the right
    return toward < TURN_NEAR_BENT_M

  def _reset_maneuver(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.turn_direction = TURN_NONE
    self.maneuver_type = "none"
    self.lane_change_timer = 0.0

  def _finish_desire(self):
    if self.turn_direction != TURN_NONE:
      self.desire = self.turn_direction
      self.lane_change_direction = (LaneChangeDirection.left if self.turn_direction == TURN_LEFT
                                    else LaneChangeDirection.right)
    else:
      self.desire = DESIRES[self.lane_change_direction][self.lane_change_state]

    # Send keep pulse once per second during LaneChangeStart.preLaneChange
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.laneChangeStarting):
      self.keep_pulse_timer = 0.0
    elif self.lane_change_state == LaneChangeState.preLaneChange:
      self.keep_pulse_timer += DT_MDL
      if self.keep_pulse_timer > 1.0:
        self.keep_pulse_timer = 0.0
      elif self.desire in (Desire.keepLeft, Desire.keepRight):
        self.desire = Desire.none

  # ─────────────────────────────────────────────
  # legacy (0.8.14) driver-blinker path; under LANE_CHANGE_LOW_SPEED the
  # start needs the nudge and room on that side
  # ─────────────────────────────────────────────
  def _update_blindspot_hold(self, carstate):
    for key, on in (('left', carstate.leftBlindspot), ('right', carstate.rightBlindspot)):
      self.bsm_hold_s[key] = BSM_HOLD_S if on else max(0.0, self.bsm_hold_s[key] - DT_MDL)

  def _blindspot_held(self, direction):
    """A car in the blind zone on that side now or within BSM_HOLD_S."""
    if direction == LaneChangeDirection.left:
      return self.bsm_hold_s['left'] > 0.0
    if direction == LaneChangeDirection.right:
      return self.bsm_hold_s['right'] > 0.0
    return False

  def _update_wall(self):
    for key, side in (('left', self.left), ('right', self.right)):
      near = self.sides_valid and side.dist_to_edge < WALL_EDGE_M
      self.wall_s[key] = self.wall_s[key] + DT_MDL if near else 0.0

  def _wall_on(self, direction):
    """Wall / guardrail / kerb right beyond our lane line on that side (WALL_EDGE_M)."""
    if direction == LaneChangeDirection.left:
      return self.wall_s['left'] >= WALL_HOLD_S
    if direction == LaneChangeDirection.right:
      return self.wall_s['right'] >= WALL_HOLD_S
    return False

  def _auto_start_pending(self, carstate, use_atc, driver_st):
    """A waiting lane change the car will still start without a nudge
    (lateralPlan.autoLaneChangePending, the UI's orange 자동 대기).

    Legacy path: the automatic start fires only while auto_lane_change_timer
    is inside (AUTO_LCA_START_TIME, +0.25 s), and the timer stops past that
    window. So a blinker put on under LaneChangeLowSpeed and held while the
    car speeds up, or held on after a change, never starts by itself again,
    though the speed alone says it would (2026-12-02). A blind-zone or wall
    hold resets the timer, so that wait is still pending.
    ATC path: one lane per tap; after the tap is used the next needs a fresh
    one, and within ATC_TURN_NO_LANE_CHANGE_M of a turn point none starts.
    """
    if self.lane_change_state != LaneChangeState.preLaneChange:
      return False
    if use_atc:
      return (driver_st != BLINKER_NONE and not self.atc_tap_used and
              not self._near_point_no_lane_change() and
              carstate.vEgo >= ATC_TAP_SPEED_MIN)
    return (self.auto_lane_change_enabled and carstate.vEgo >= self.lane_change_low_speed and
            self.auto_lane_change_timer < AUTO_LCA_START_TIME + 0.25 and
            not self._near_point_no_lane_change())

  def _hold_reason(self, carstate, use_atc, driver_st):
    """Why a waiting lane change cannot start right now, for the UI
    (lateralPlan.laneChangeHoldReason, 2026-12-02 on request: 자동 대기 read
    the same whether the change was about to start or blocked).

    Only while something would otherwise start it -- an unused ATC tap from
    ATC_TAP_SPEED_MIN, or the driver path's automatic start / nudge -- and
    away from a turn or fork point, where nothing starts at all and the UI
    says 직접 변경. Each test is the one the start itself uses, so the label
    clears the moment the block does.
    """
    if self.lane_change_state != LaneChangeState.preLaneChange or self._near_point_no_lane_change():
      return HOLD_NONE
    direction = self.lane_change_direction
    if direction not in (LaneChangeDirection.left, LaneChangeDirection.right):
      return HOLD_NONE
    if use_atc:
      if driver_st == BLINKER_NONE or self.atc_tap_used or carstate.vEgo < ATC_TAP_SPEED_MIN:
        return HOLD_NONE
      side = self.left if direction == LaneChangeDirection.left else self.right
      if side.bsd_hold_counter > 0 or side.side_object_detected:
        return HOLD_SIDE_CAR
      if not side.room:
        return HOLD_NO_ROOM
      return HOLD_NONE
    if self._blindspot_held(direction):
      return HOLD_SIDE_CAR
    if self._wall_on(direction) or not self._low_speed_room(carstate):
      return HOLD_NO_ROOM
    return HOLD_NONE

  def _near_point_no_lane_change(self):
    """Within ATC_TURN_NO_LANE_CHANGE_M of a turn point or ATC_FORK_NO_LANE_CHANGE_M
    of a fork point, whatever the instruction's state (prepare / canceled) and
    whichever blinker: no lane change may start (2026-12-02). Before, the
    turn rule held only on the ATC path, so a blinker on the other side, or
    one after the driver had cancelled the instruction, went to the driver
    path and could start a change right before the point. A change toward
    the turn's own side is held from ATC_TURN_SIDE_NO_LANE_CHANGE_M."""
    if not self.atc_dist > 0.:
      return False
    if self.atc_type.startswith(("fork left", "fork right")):
      return self.atc_dist <= ATC_FORK_NO_LANE_CHANGE_M
    if self.atc_type.startswith(ATC_TURN_TYPES):
      turn_dir = (LaneChangeDirection.left if self.atc_type.startswith(("turn left", "atc left")) else
                  LaneChangeDirection.right)
      if self.lane_change_direction == turn_dir:
        return self.atc_dist <= ATC_TURN_SIDE_NO_LANE_CHANGE_M
      return self.atc_dist <= ATC_TURN_NO_LANE_CHANGE_M
    return False

  def _turn_side_push_zone(self):
    """Held only by ATC_TURN_SIDE_NO_LANE_CHANGE_M: a change toward an ATC turn,
    further out than ATC_TURN_NO_LANE_CHANGE_M. There the car starts nothing by
    itself, but the driver's push toward the blinker starts the change.
    2026-12-09, on request: on 2026-12-08--09-21-15 (41 s 173 m, 49 s 112 m,
    220 s 446 m, 430 s 100 m) the driver signalled into the turn lane and pushed
    for 3-4 s while lane keeping pushed back (steer output up to 0.99 against
    them). A push inside ATC_TURN_NO_LANE_CHANGE_M still starts nothing."""
    if not (self.atc_dist > ATC_TURN_NO_LANE_CHANGE_M and self.atc_type.startswith(ATC_TURN_TYPES)):
      return False
    turn_dir = (LaneChangeDirection.left if self.atc_type.startswith(("turn left", "atc left")) else
                LaneChangeDirection.right)
    return self.lane_change_direction == turn_dir and self.atc_dist <= ATC_TURN_SIDE_NO_LANE_CHANGE_M

  def _low_speed_room(self, carstate):
    """Under LANE_CHANGE_LOW_SPEED: a lane or a road edge a lane away on the change side."""
    if carstate.vEgo >= self.lane_change_low_speed:
      return True
    if not self.sides_valid or self.lane_change_direction == LaneChangeDirection.none:
      return False
    side = self.left if self.lane_change_direction == LaneChangeDirection.left else self.right
    return side.lane_available or side.edge_available

  def _update_legacy(self, carstate, active, lane_change_prob, one_blinker):
    v_ego = carstate.vEgo
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN
    low_speed = v_ego < self.lane_change_low_speed

    if (not active) or (self.lane_change_timer > LANE_CHANGE_TIME_MAX) or (not one_blinker) or (not self.lane_change_enabled):
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
    else:
      pushed = carstate.steeringPressed and \
               ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))
      torque_applied = pushed or \
                        self.auto_lane_change_enabled and not low_speed and \
                       (AUTO_LCA_START_TIME+0.25) > self.auto_lane_change_timer > AUTO_LCA_START_TIME
      torque_applied = torque_applied and self._low_speed_room(carstate)
      # Only the driver's push gets through the turn-side block (_turn_side_push_zone).
      point_block = self._near_point_no_lane_change() and not (pushed and self._turn_side_push_zone())

      # A wall on that side waits like a car in the blind zone does.
      blindspot_detected = (self._blindspot_held(self.lane_change_direction) or
                            self._wall_on(self.lane_change_direction))

      # State transitions
      # off
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        if carstate.leftBlinker:
          self.lane_change_direction = LaneChangeDirection.left
        elif carstate.rightBlinker:
          self.lane_change_direction = LaneChangeDirection.right

        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_ll_prob = 1.0

      # LaneChangeState.preLaneChange
      elif self.lane_change_state == LaneChangeState.preLaneChange:
        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
        elif blindspot_detected:
          # Car in that blind zone: wait. It used to take a second nudge as an
          # override (prev_torque_applied), and after a blocked automatic start
          # that flag was set on the very next frame, so any later nudge went
          # straight through with the zone still occupied. The automatic start
          # count restarts, so it runs again AUTO_LCA_START_TIME after the zone
          # has been clear for BSM_HOLD_S.
          self.auto_lane_change_timer = 0.0
        elif torque_applied and not point_block:
          self.lane_change_state = LaneChangeState.laneChangeStarting

      # LaneChangeState.laneChangeStarting
      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        if blindspot_detected and self.lane_change_timer < BSM_ABORT_S:
          # A car came into that blind zone just as the change began: back to
          # the lane and wait, as above.
          self.lane_change_state = LaneChangeState.preLaneChange
          self.lane_change_ll_prob = 1.0
          self.auto_lane_change_timer = 0.0
        else:
          # fade out over .5s
          self.lane_change_ll_prob = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)

          # 98% certainty
          if lane_change_prob < 0.02 and self.lane_change_ll_prob < 0.01:
            self.lane_change_state = LaneChangeState.laneChangeFinishing

      # LaneChangeState.laneChangeFinishing
      elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
        # fade in laneline over 1s
        self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL, 1.0)
        if self.lane_change_ll_prob > 0.99:
          self.lane_change_direction = LaneChangeDirection.none
          if one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
          else:
            self.lane_change_state = LaneChangeState.off

    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.lane_change_timer = 0.0
    else:
      self.lane_change_timer += DT_MDL

    if self.lane_change_state == LaneChangeState.off:
      self.auto_lane_change_timer = 0.0
      self.prev_torque_applied = False
    elif self.auto_lane_change_timer < (AUTO_LCA_START_TIME+0.25): # stop afer 3 sec resume from 10 when torque applied
      self.auto_lane_change_timer += DT_MDL

  # ─────────────────────────────────────────────
  # carrot: model / sides
  # ─────────────────────────────────────────────
  def _process_sides(self, carstate, modeldata):
    try:
      lines, probs, edges = modeldata.laneLines, modeldata.laneLineProbs, modeldata.roadEdges
      if len(lines) < 4 or len(probs) < 4 or len(edges) < 2:
        self.sides_valid = False
        return
      # left: outer laneLines[0], current laneLines[1], edge[0], cur_prob laneLineProbs[1]
      self.left.update_lane_geometry(lines[0], probs[0], lines[1], edges[0], cur_prob=probs[1])
      # right: outer laneLines[3], current laneLines[2], edge[1], cur_prob laneLineProbs[2]
      self.right.update_lane_geometry(lines[3], probs[3], lines[2], edges[1], cur_prob=probs[2])
    except (ValueError, IndexError, TypeError):
      self.sides_valid = False
      return
    self.sides_valid = True

    # No camera lane-line type on this car: raw 0 (carrot reads HKG leftLaneLine).
    self.left.update_lane_line_info(0)
    self.right.update_lane_line_info(0)

    ignore_bsd = False   # LaneChangeBsd 0
    self.left.update_obstacles(carstate.leftBlindspot, ignore_bsd, bsd_hold_sec=2.0)
    self.right.update_obstacles(carstate.rightBlindspot, ignore_bsd, bsd_hold_sec=2.0)

    # LaneLineCheck 0: only a yellow line (HKG colour 2) blocks; raw 0 here.
    left_line_ok = self.left.lane_line_info_raw // 10 != 2
    right_line_ok = self.right.lane_line_info_raw // 10 != 2
    self.left.compute_lane_change_available(lane_line_info_lt_20=left_line_ok, ignore_bsd=ignore_bsd)
    self.right.compute_lane_change_available(lane_line_info_lt_20=right_line_ok, ignore_bsd=ignore_bsd)

    self.left.update_triggers()
    self.right.update_triggers()

  def _check_desire_state(self, modeldata, carstate):
    try:
      desire_state = modeldata.meta.desireState
      self.turn_desire_state = len(desire_state) > 2 and (desire_state[1] + desire_state[2]) > 0.1
    except (AttributeError, IndexError, TypeError):
      self.turn_desire_state = False

    # carrot set turn_disable_count here when the wheel passed 80 deg with the
    # model's yaw rate falling -- the apex, mid-turn. The turn latch now ends
    # the turn and sets it (_apply_turn_latch).
    self.turn_disable_count = max(0, self.turn_disable_count - 1)

  def _apply_turn_latch(self, carstate, active, driver_st):
    """Hold a started turn desire until the car has turned (TURN_DONE_*)."""
    # Every frame, latched or not: how long since the hand last pressed each way
    # (GM steeringTorque: + left, - right).
    pressed = bool(carstate.steeringPressed)
    self.drv_free_left_t = 0. if pressed and carstate.steeringTorque > 0 else self.drv_free_left_t + DT_MDL
    self.drv_free_right_t = 0. if pressed and carstate.steeringTorque < 0 else self.drv_free_right_t + DT_MDL

    if self.turn_latched == TURN_NONE:
      if self.turn_direction == TURN_NONE:
        return
      self.turn_latched = self.turn_direction
      self.turn_point_left = max(0., self.atc_dist)
      self.turn_had_point = self.atc_dist > 0.
      self.turn_rearm_new_point = False
      self.turn_heading_deg = 0.
      self.turn_dist_m = 0.
      self.turn_end_reason = ""
      self.turn_opp_press_t = 0.
      # A hand already pressing against the turn's side (within the last
      # TURN_HOLD_RELEASE_S) is a hold, not a cancel (TURN_HOLD_RELEASE_S).
      against_free_t = (self.drv_free_right_t if self.turn_latched == TURN_LEFT
                        else self.drv_free_left_t)
      self.turn_hold_ignore = against_free_t < TURN_HOLD_RELEASE_S
      self.turn_hold_free_t = 0.

    left = self.turn_latched == TURN_LEFT
    v = max(0., carstate.vEgo)
    k = math.tan(math.radians(carstate.steeringAngleDeg) / TURN_LATCH_STEER_RATIO) / TURN_LATCH_WHEELBASE
    self.turn_heading_deg += math.degrees(k * v * DT_MDL) * (1. if left else -1.)
    self.turn_dist_m += v * DT_MDL

    opposite_blinker = driver_st == (BLINKER_RIGHT if left else BLINKER_LEFT)
    pushing_back = carstate.steeringPressed and (
      carstate.steeringTorque < 0 if left else carstate.steeringTorque > 0)
    if self.turn_hold_ignore:
      self.turn_hold_free_t = 0. if pushing_back else self.turn_hold_free_t + DT_MDL
      if self.turn_hold_free_t >= TURN_HOLD_RELEASE_S - 1e-6:
        self.turn_hold_ignore = False      # let go: a new push counts again
    wheel_toward = carstate.steeringAngleDeg * (1. if left else -1.)
    soft_push_counts = (not self.turn_hold_ignore and
                        self.turn_heading_deg < TURN_CANCEL_MAX_HEADING_DEG)
    counted_push = pushing_back and (soft_push_counts or
                                     abs(carstate.steeringTorque) >= TURN_CANCEL_HARD_TORQUE or
                                     wheel_toward <= -TURN_CANCEL_WHEEL_AGAINST_DEG)
    self.turn_opp_press_t = self.turn_opp_press_t + DT_MDL if counted_push else 0.
    opposite_press = self.turn_opp_press_t >= TURN_CANCEL_PRESS_S - 1e-6
    wheel_toward = carstate.steeringAngleDeg * (1. if left else -1.)
    self.driver_turn_off_t = self.driver_turn_off_t + DT_MDL if driver_st == BLINKER_NONE else 0.

    reason = ""
    if self.turn_heading_deg >= TURN_DONE_MAX_HEADING_DEG or (
        self.turn_heading_deg >= TURN_DONE_HEADING_DEG and wheel_toward < TURN_DONE_WHEEL_DEG):
      reason = "done"
    elif self.turn_by_driver and self.driver_turn_off_t > DRIVER_TURN_BLINKER_OFF_S:
      reason = "blinker off"
    elif not active:
      reason = "inactive"
    elif opposite_blinker or opposite_press:
      reason = "cancel"
    elif v > TURN_ABORT_SPEED:
      reason = "speed"
    elif self.turn_heading_deg <= -TURN_ABORT_WRONG_DEG:
      reason = "wrong way"
    elif self.turn_dist_m > TURN_ABORT_DIST_M and self.turn_heading_deg < TURN_DONE_HEADING_DEG:
      reason = "distance"

    if reason:
      self.turn_end_reason = reason
      self.turn_latched = TURN_NONE
      self.turn_direction = TURN_NONE
      self.lane_change_direction = LaneChangeDirection.none
      if reason == "done":
        self.turn_disable_count = int(TURN_REARM_S / DT_MDL)
      elif reason == "cancel" and self._early_push(opposite_blinker, v, left):
        self.turn_early_pause = True
      elif reason == "cancel":
        self.turn_cancel_lock = True
        self.turn_cancel_saw_off = driver_st == BLINKER_NONE
        self.atc_turn_confirmed = False
      self.turn_by_driver = False
      return

    # still turning: keep the desire whatever the navigation or the FSM say
    self.turn_direction = self.turn_latched
    self.maneuver_type = "turn"
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.left if left else LaneChangeDirection.right
    self.atc_owner = not self.turn_by_driver

  def _early_push(self, opposite_blinker, v_ego, left):
    """A push back on an ATC turn that has not begun yet (TURN_EARLY_PAUSE_*)."""
    return (not opposite_blinker and not self.turn_by_driver and
            self.atc_type in ATC_TURN_TYPES and
            self.turn_heading_deg < TURN_EARLY_PAUSE_MAX_HEADING_DEG and
            self.atc_dist > turn_start_m(v_ego, right=not left))

  def _get_selected_side(self, blinker_state):
    return self.left if blinker_state == BLINKER_LEFT else self.right

  @staticmethod
  def _is_last_lane(side):
    return side.lane_exist_count.counter <= 0 and not side.lane_change_available_geom

  def _update_atc_blinker(self, atc_type, driver_blinker_state):
    atc_blinker_state = BLINKER_NONE

    # A blinker already on when an instruction (or its side) starts belongs to
    # the previous maneuver -- the lever often stays on after a turn -- so it
    # does not cancel the new one; it only keeps ATC quiet until it goes off.
    # 2026-11-22--22-42-17: the right blinker left on from the 1410 s right
    # turn was still on when "atc left" began at 1437 s and cancelled the
    # whole left-turn instruction (three left blinker episodes, no desire).
    side = (BLINKER_LEFT if atc_type in ("turn left", "fork left", "atc left") else
            BLINKER_RIGHT if atc_type in ("turn right", "fork right", "atc right") else BLINKER_NONE)
    if side != BLINKER_NONE and side != self.atc_side:
      self.atc_stale_blinker = driver_blinker_state
      if self.atc_active == 2:
        self.atc_active = 0   # an earlier cancel does not carry over to a new instruction
    self.atc_side = side
    if driver_blinker_state == BLINKER_NONE:
      self.atc_stale_blinker = BLINKER_NONE

    if atc_type in ("turn left", "turn right"):
      if self.atc_active != 2:
        atc_blinker_state = BLINKER_LEFT if atc_type == "turn left" else BLINKER_RIGHT
        self.atc_active = 1
        self.blinker_ignore = False
    elif atc_type in ATC_LANE_TYPES:
      if self.atc_active != 2:
        atc_blinker_state = BLINKER_LEFT if atc_type in ("fork left", "atc left") else BLINKER_RIGHT
        self.atc_active = 1
    else:
      self.atc_active = 0

    # Opposite driver blinker: ATC off -- for good if the driver put it on
    # during this instruction, only while it stays on if it was left over.
    # Hazards (both, 2026-12-02: carstate reads TurnSignals 3 as both) are not
    # an opposite blinker: they hold nothing to cancel, since every ATC action
    # waits for a single driver blinker anyway.
    if driver_blinker_state in (BLINKER_LEFT, BLINKER_RIGHT) and atc_blinker_state != BLINKER_NONE and \
       driver_blinker_state != atc_blinker_state:
      atc_blinker_state = BLINKER_NONE
      if driver_blinker_state != self.atc_stale_blinker:
        self.atc_active = 2

    atc_desire_enabled = atc_blinker_state in (BLINKER_LEFT, BLINKER_RIGHT)

    # blinker_ignore
    if driver_blinker_state == BLINKER_NONE:
      self.blinker_ignore = False
    if self.blinker_ignore:
      atc_blinker_state = BLINKER_NONE
      atc_desire_enabled = False

    # Ignore one frame when the type changes
    if self.atc_type != atc_type:
      atc_desire_enabled = False
      self.atc_turn_confirmed = False   # a new instruction needs a new confirmation
    self.atc_type = atc_type

    return atc_blinker_state, atc_desire_enabled

  # ─────────────────────────────────────────────
  # carrot: ATC maneuver FSM
  # ─────────────────────────────────────────────
  def _update_atc(self, carstate, lateral_active, lane_change_prob, driver_st, atc_st, atc_enabled):
    v_ego = carstate.vEgo
    below_lane_change_speed = v_ego < ATC_LANE_CHANGE_SPEED_MIN
    driver_enabled = driver_st in (BLINKER_LEFT, BLINKER_RIGHT)

    desire_enabled = driver_enabled or atc_enabled
    blinker_state = driver_st if driver_enabled else atc_st

    self.atc_tap_t = self.atc_tap_t + DT_MDL if driver_enabled else 0.
    push_toward = carstate.steeringPressed and (
      (driver_st == BLINKER_LEFT and carstate.steeringTorque > 0) or
      (driver_st == BLINKER_RIGHT and carstate.steeringTorque < 0))
    self.fork_push_t = self.fork_push_t + DT_MDL if push_toward else 0.
    # The fork instruction's side ("fork left/right", also after a cancel; not
    # "prepare") and whether a push toward it may start the change (ATC_FORK_PUSH_S).
    fork_side = (BLINKER_NONE if self.atc_type.endswith("prepare") else
                 BLINKER_LEFT if self.atc_type.startswith("fork left") else
                 BLINKER_RIGHT if self.atc_type.startswith("fork right") else BLINKER_NONE)
    fork_canceled = self.atc_type.endswith("canceled")
    if not fork_canceled:
      self.fork_cancel_off = False
    elif driver_st != fork_side:
      self.fork_cancel_off = True
    fork_push_ok = (fork_side != BLINKER_NONE and driver_st == fork_side and
                    (not fork_canceled or self.fork_cancel_off))
    if driver_enabled and not self.prev_driver_enabled:
      # A fresh blinker (tap) is the go-ahead for the next lane.
      self.next_lane_change = False
      self.atc_tap_used = False

    side = self._get_selected_side(blinker_state) if blinker_state in (BLINKER_LEFT, BLINKER_RIGHT) else None
    # The road opens on the turn side (same gate as the blinker-only turn):
    # the intersection is in view, so the turn may start from ATC_TURN_FORCE_M.
    open_now = (side is not None and not side.lane_available and not side.edge_available and
                side.dist_to_edge_far > DRIVER_TURN_EDGE_FAR_M)
    self.atc_turn_open = self.atc_turn_open + 1 if open_now else 0
    atc_lane_change_requested = atc_enabled and self.atc_type in ATC_LANE_TYPES
    # carrot lets a right fork start on its own; here any ATC request (fork,
    # pre-turn lane, or a turn) needs the driver's blinker, since the car
    # cannot light its own lamp.
    atc_needs_driver = atc_enabled and not driver_enabled
    atc_lane_change_manual_only = atc_lane_change_requested and not driver_enabled
    atc_lane_change_only = atc_lane_change_requested and not driver_enabled
    # Do not treat a blocked->available retry as permission to cross solid/unknown lines.
    atc_lane_change_retry_line_blocked = (
      atc_lane_change_only and
      side is not None and
      side.lane_line_info_mod not in (0, 5)
    )

    auto_lane_change_trigger = False
    if desire_enabled and side is not None:
      auto_lane_change_trigger = (
        self.auto_lane_change_enable and
        (not atc_needs_driver) and
        side.edge_available and
        (side.lane_available_trigger or side.lane_appeared) and
        (not side.side_object_detected) and
        (side.bsd_hold_counter == 0)
      )
    else:
      self.auto_lane_change_enable = False
      self.next_lane_change = False

    # ───────────────────────── FSM ─────────────────────────
    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
      self._reset_maneuver()

    else:
      if desire_enabled and side is not None:
        new_type = classify_maneuver_type(
          blinker_state=blinker_state,
          carstate=carstate,
          side=side,
          turn_desire_state=self.turn_desire_state,
          atc_type=self.atc_type,
          old_type=self.maneuver_type,
        )
      else:
        new_type = "none"

      # switching rules
      if self.maneuver_type == "lane_change" and new_type == "turn" and self.lane_change_state not in (
        LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting
      ):
        self.maneuver_type = "turn"
        self.lane_change_state = LaneChangeState.off
      elif self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
        self.maneuver_type = new_type

      # ─ TURN mode ─
      # A fork / lane request read as a turn at low speed must not steer across
      # without the driver either.
      if atc_lane_change_manual_only and self.maneuver_type == "turn":
        self.maneuver_type = "lane_change"

      # Not yet inside turn_start_m of an ATC turn point: no turn, whatever the
      # road edge reads. The blinker waits as a lane change that cannot start
      # inside ATC_TURN_NO_LANE_CHANGE_M (further out a tap still moves the car
      # one lane toward the turn).
      start_m = turn_start_m(v_ego, right="right" in self.atc_type)
      if self.atc_turn_open >= DRIVER_TURN_OPEN_FRAMES:
        start_m = ATC_TURN_FORCE_M
      # The driver's blinker on the instruction's side, from the last lane on
      # that side: the turn may start from ATC_TURN_LAST_LANE_M. The pre-turn
      # lane stage ("atc left/right") counts here too -- the car is already in
      # the lane it asks for -- but only here: from an inner lane it stays a
      # lane change (2026-12-05--06-12-44 887 s).
      instr_side = (BLINKER_LEFT if self.atc_type in ("turn left", "atc left") else
                    BLINKER_RIGHT if self.atc_type in ("turn right", "atc right") else BLINKER_NONE)
      in_last_lane = (instr_side != BLINKER_NONE and driver_st == instr_side and
                      side is not None and self._is_last_lane(side))
      if in_last_lane:
        start_m = max(start_m, ATC_TURN_LAST_LANE_M)
      # A turn the driver pushed back before it began waits for turn_start_m(v)
      # (TURN_EARLY_PAUSE_*), then starts again on its own.
      if self.turn_early_pause and (self.atc_type not in ATC_TURN_TYPES or not driver_enabled or
                                    self.atc_dist <= turn_start_m(v_ego, right="right" in self.atc_type)):
        self.turn_early_pause = False
      if (self.atc_type in ATC_TURN_TYPES and self.maneuver_type == "turn" and
          self.turn_latched == TURN_NONE and self.atc_dist > start_m):
        self.maneuver_type = "lane_change"

      # Close to an ATC turn point with the driver's blinker on that side, a
      # waiting (or not yet armed) lane change becomes the turn (turn_start_m).
      # Nothing has moved yet in preLaneChange, so nothing is cut short.
      atc_turn_side = (BLINKER_LEFT if self.atc_type == "turn left" else
                       BLINKER_RIGHT if self.atc_type == "turn right" else
                       instr_side if in_last_lane else BLINKER_NONE)
      if (atc_turn_side != BLINKER_NONE and driver_st == atc_turn_side and
          0. < self.atc_dist <= start_m and
          self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange)):
        self.maneuver_type = "turn"

      # An ATC turn waits for the driver too: the blinker on that side, which
      # then holds until the instruction changes (or the driver cancels the
      # turn). A push of the wheel no longer counts (see the class docstring).
      if driver_enabled and not self.turn_cancel_lock:
        self.atc_turn_confirmed = True

      if desire_enabled and self.maneuver_type == "turn" and self.enable_turn_desires:
        self.lane_change_state = LaneChangeState.off
        new_point_close = (self.turn_rearm_new_point and self.atc_type in ("turn left", "turn right") and
                           0. < self.atc_dist <= start_m)
        rearm_hold = self.turn_disable_count > 0 and not new_point_close
        if (rearm_hold or self.turn_cancel_lock or self.turn_early_pause or
            not (driver_enabled or self.atc_turn_confirmed)):
          self.turn_direction = TURN_NONE
          self.lane_change_direction = LaneChangeDirection.none
        else:
          self.turn_direction = TURN_LEFT if blinker_state == BLINKER_LEFT else TURN_RIGHT
          self.lane_change_direction = (LaneChangeDirection.left if blinker_state == BLINKER_LEFT
                                        else LaneChangeDirection.right)

      # ─ Lane change FSM ─
      else:
        self.turn_direction = TURN_NONE

        if self.lane_change_state == LaneChangeState.off:
          # carrot enters only on the request's first frame. An ATC request stays
          # on for the whole instruction, so once the car dipped under the
          # minimum speed (the turn slowdown, or traffic) the change never came
          # back, and re-blinking did not help either. Also enter when the
          # speed comes back up or the driver puts the blinker on.
          speed_back = self.prev_atc_below_speed and not below_lane_change_speed
          driver_on = driver_enabled and not self.prev_driver_enabled
          entry = not self.prev_desire_enabled or speed_back or driver_on
          if desire_enabled and entry and not below_lane_change_speed and side is not None:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_ll_prob = 1.0
            # Not the last lane on that side: no automatic ATC lane change
            self.auto_lane_change_enable = self._is_last_lane(side)
            self.next_lane_change = False

        elif self.lane_change_state == LaneChangeState.preLaneChange:
          if side is None:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none
          else:
            self.lane_change_direction = LaneChangeDirection.left if blinker_state == BLINKER_LEFT else LaneChangeDirection.right

            torque_cond = (carstate.steeringTorque > 0) if blinker_state == BLINKER_LEFT else (carstate.steeringTorque < 0)
            torque_applied = carstate.steeringPressed and torque_cond

            # LaneChangeBsd 0: BSD holds, torque overrides it
            bsd_active = side.bsd_hold_counter > 0
            side_clear_without_line = (side.lane_available or side.edge_available) and \
                                      (not side.side_object_detected) and (not bsd_active)
            atc_driver_confirm = atc_lane_change_requested and driver_enabled
            atc_geometry_release = atc_lane_change_only and auto_lane_change_trigger
            atc_line_release = (atc_driver_confirm or atc_geometry_release) and side_clear_without_line

            # Arm automatic ATC only after this side has actually become the last lane.
            # Keep it latched so a newly appearing lane can start the maneuver later.
            if atc_lane_change_only and self._is_last_lane(side):
              self.auto_lane_change_enable = True

            if not desire_enabled or below_lane_change_speed:
              self.lane_change_state = LaneChangeState.off
              self.lane_change_direction = LaneChangeDirection.none
            else:
              # LaneLineCheck 0: no solid-line block; LaneChangeDelay 0
              block_released = side.lane_change_available_released
              block_released_auto = block_released and (driver_enabled or self.auto_lane_change_enable) and \
                                    not atc_lane_change_retry_line_blocked
              start_gate = side.lane_change_available_geom or \
                           side.lane_line_info_edge_detect or block_released_auto or atc_line_release
              can_start = False
              if start_gate:
                if bsd_active:
                  if torque_applied:
                    can_start = True
                elif self.next_lane_change:   # LaneChangeNeedTorque 0
                  if torque_applied:
                    can_start = True
                elif driver_enabled:
                  if side.lane_change_available or atc_line_release:
                    can_start = True
                else:
                  if torque_applied or ((not atc_needs_driver) and (
                    auto_lane_change_trigger or side.lane_line_info_edge_detect or block_released_auto
                  )):
                    if side.lane_change_available or atc_line_release:
                      can_start = True
              # Under a navigation instruction the car moves across only on the
              # driver's go-ahead, decided here and nowhere else: the blinker on
              # the instruction's side (a tap of the lever is enough) seen for
              # ATC_TAP_S, from ATC_TAP_SPEED_MIN, with room on that side
              # (SideState.room: a confident lane line, or the road edge a lane
              # away) and nothing seen there -- one lane per tap (a fresh
              # blinker re-arms the next). No nudge is asked for at any speed:
              # the navigation asked and the driver looked and signalled.
              # Otherwise the driver changes lanes by hand; lane keeping yields.
              can_start = (driver_enabled and not self.atc_tap_used and
                           self.atc_tap_t >= ATC_TAP_S and v_ego >= ATC_TAP_SPEED_MIN and
                           side.room and not side.side_object_detected and not bsd_active)
              # Close to a turn point the blinker is the turn, and close to a fork
              # point no change starts either (_near_point_no_lane_change).
              if self._near_point_no_lane_change():
                can_start = False
              # At a fork the driver's push toward the fork's side is the go-ahead
              # even without room, and inside the fork block (ATC_FORK_PUSH_S).
              if (fork_push_ok and self.atc_dist > 0. and
                  self.fork_push_t >= ATC_FORK_PUSH_S and not self.atc_tap_used and
                  v_ego >= ATC_TAP_SPEED_MIN and not side.side_object_detected and not bsd_active):
                can_start = True
              # The turn-side block stops the car's own start, not the driver's:
              # a push toward the turn, outside ATC_TURN_NO_LANE_CHANGE_M, starts it
              # (_turn_side_push_zone).
              if (self._turn_side_push_zone() and
                  self.fork_push_t >= ATC_FORK_PUSH_S and not self.atc_tap_used and
                  v_ego >= ATC_TAP_SPEED_MIN and not side.side_object_detected and not bsd_active):
                can_start = True
              if can_start:
                self.atc_tap_used = True
                self.lane_change_state = LaneChangeState.laneChangeStarting

        elif self.lane_change_state == LaneChangeState.laneChangeStarting:
          self.lane_change_ll_prob = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)
          if lane_change_prob < 0.02 and self.lane_change_ll_prob < 0.01:
            self.lane_change_state = LaneChangeState.laneChangeFinishing

        elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
          self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL, 1.0)
          if self.lane_change_ll_prob > 0.99:
            self.lane_change_direction = LaneChangeDirection.none
            if desire_enabled:
              self.lane_change_state = LaneChangeState.preLaneChange
              # Another change in the same direction needs the driver's nudge.
              self.next_lane_change = True
            else:
              self.lane_change_state = LaneChangeState.off

    # timer
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.lane_change_timer = 0.0
    else:
      self.lane_change_timer += DT_MDL

    self.prev_desire_enabled = desire_enabled
    self.prev_atc_below_speed = below_lane_change_speed
    self.prev_driver_enabled = driver_enabled

    # Opposite steering torque cancels
    steering_pressed_cancel = carstate.steeringPressed and (
      (carstate.steeringTorque < 0 and blinker_state == BLINKER_LEFT) or
      (carstate.steeringTorque > 0 and blinker_state == BLINKER_RIGHT)
    )
    if steering_pressed_cancel and self.lane_change_state != LaneChangeState.off:
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_state = LaneChangeState.off
      self.blinker_ignore = True
