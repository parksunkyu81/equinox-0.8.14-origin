#!/usr/bin/env python3
from cereal import car
from common.numpy_fast import interp
from common.realtime import DT_CTRL
from math import fabs
from common.conversions import Conversions as CV
from selfdrive.ntune import ntune_scc_get
from selfdrive.car.gm.values import CAR, CanBus, CruiseButtons, CarControllerParams, NO_ASCM
from selfdrive.car import STD_CARGO_KG, scale_rot_inertia, scale_tire_stiffness, gen_empty_fingerprint, \
    get_safety_config
from selfdrive.car.interfaces import CarInterfaceBase
from selfdrive.ntune import ntune_common_get, ntune_torque_get
from common.params import Params
from selfdrive.car.gm.steering_limits import GM_MIN_STEER_SPEED_MS
from decimal import Decimal

ButtonType = car.CarState.ButtonEvent.Type
EventName = car.CarEvent.EventName
GearShifter = car.CarState.GearShifter

PEDAL_MAIN_ON_SIGNAL_SYNC_FRAMES = int(1.0 / DT_CTRL)

# This car does not hold a straight line on its own. On route 2026-09-13--01-44-20,
# over the 341 s of hands-off straight running (|desired lateral accel| < 0.15),
# the wheel sat at about -2.3 deg and the integrator carried +0.071 of steering
# command for 94% of that time -- 7% of the EPS torque range spent on going
# straight, every frame, and ramped up from zero again on every engagement.
#
# Feedforward is the right place for a constant: FF = (lat_accel - offset) /
# latAccelFactor, so the offset that makes FF supply the same +0.071 at zero
# lateral demand is -0.071 * 1.6 = -0.114 m/s^2.
#
# Checked against the obvious alternative explanation -- that this is the route's
# shape rather than the car's. It is not: the integrator sat at +0.069 through
# left turns, +0.074 through right turns and +0.071 on straights, so it is not
# tracking the direction of the bend. It does drift with the road (+0.025 to
# +0.131 across sixths of the drive) and rise mildly with speed (+0.052 in the
# 10-20 km/h band against +0.091 above 40), so this removes the steady part and
# leaves the integrator the part that actually varies.
#
# What it buys: freeze_integrator stalls the correction whenever the driver
# touches the wheel or the command saturates, which was 14.3% of engaged time,
# and mean tracking error in those frames was 0.262 m/s^2 against 0.061
# elsewhere. Feedforward does not freeze.
#
# What it does not buy, despite what the commit that introduced it claimed, is
# the left/right asymmetry in the aggregate numbers -- left turns under-turned
# by 0.119 m/s^2 against 0.053 for right. That is the road, not the car.
# Compared at matched corner strength the two sides are the same: 0.054 against
# 0.059 in the 0.2-0.5 m/s^2 band, 0.071 against 0.071 in 0.5-1.0, 0.018
# against 0.014 in 1.0-1.5. Tracking only falls apart past about 1.5, and only
# left turns got there -- the route asked for more than 2.0 m/s^2 for 10.5 s to
# the left against 2.4 s to the right, and more than 2.5 for 4.5 s against
# 0.2 s. Nothing here is direction-specific; the aggregate split is the sample.
#
# Re-measure after any alignment or tyre work: this is a property of the car,
# not of the tune.
EQUINOX_LAT_ACCEL_OFFSET = -0.114


def get_steer_feedforward_sigmoid(desired_angle, v_ego, ANGLE, ANGLE_OFFSET, SIGMOID_SPEED, SIGMOID, SPEED):
    x = ANGLE * (desired_angle + ANGLE_OFFSET)
    sigmoid = x / (1 + fabs(x))
    return (SIGMOID_SPEED * sigmoid * v_ego) + (SIGMOID * sigmoid) + (SPEED * v_ego)

class CarInterface(CarInterfaceBase):

    @staticmethod
    def get_pid_accel_limits(CP, current_speed, cruise_speed):
       params = CarControllerParams(CP)
       # 누적된 값을 흔히 적분 와인드업이라고 합니다. 이후 상황이 바뀌었을 때 반응이 늦거나 이상해질 수 있습니다. --> 콤마 페달 차량에서는 최저 출력을 0.0으로 제한
       # 플래너는 감속이 얼마나 필요한지 계산하지만, 콤마 페달은 브레이크를 사용할 수 없으므로 실제 PID 출력은 0까지만 내립니다.
       accel_min = 0.0 if CP.enableGasInterceptor else params.ACCEL_MIN
       accel_max = params.ACCEL_MAX
       if CP.enableGasInterceptor:
         # The pedal is acc_mult (~0.17) x this command, so 2.0 capped it at
         # 0.34 on the highway, where holding speed alone costs 0.15-0.21: at
         # the cap the car gained only +0.19 m/s^2 and lost speed uphill
         # (2026-11-21 rlogs). 3.0 above 70 km/h lets it reach ~0.52-0.55;
         # the 0.85 clip and the rise limiter in carcontroller still apply.
         # Below 50 km/h launches and jam driving are unchanged.
         accel_max = interp(current_speed * CV.MS_TO_KPH, [50., 70.], [params.ACCEL_MAX, 3.0])
       return accel_min, accel_max
       #v_current_kph = current_speed * CV.MS_TO_KPH
       #accel_max_bp = [10., 20., 50.]
       #accel_max_v = [0.7, 1.0, 0.95]
       #return params.ACCEL_MIN, interp(v_current_kph, accel_max_bp, accel_max_v)

    # Determined by iteratively plotting and minimizing error for f(angle, speed) = steer.
    @staticmethod
    def get_steer_feedforward_bolt_euv(desired_angle, v_ego):
        ANGLE = 0.0758345580739845
        ANGLE_OFFSET = 0.31396926577596984
        SIGMOID_SPEED = 0.04367532050459129
        SIGMOID = 0.43144116109994846
        SPEED = -0.002654134623368279
        return get_steer_feedforward_sigmoid(desired_angle, v_ego, ANGLE, ANGLE_OFFSET, SIGMOID_SPEED, SIGMOID, SPEED)

    @staticmethod
    def get_steer_feedforward_bolt(desired_angle, v_ego):
        ANGLE = 0.06370624896135679
        ANGLE_OFFSET = 0.32536345911579184
        SIGMOID_SPEED = 0.06479105208670367
        SIGMOID = 0.34485246691603205
        SPEED = -0.0010645479469461995
        return get_steer_feedforward_sigmoid(desired_angle, v_ego, ANGLE, ANGLE_OFFSET, SIGMOID_SPEED, SIGMOID, SPEED)

    def get_steer_feedforward_function(self):
        lateral_control = Params().get("LateralControl", encoding='utf-8')
        if lateral_control == 'PID':
            return self.get_steer_feedforward_bolt_euv    # bolt EUV
        else:
            return CarInterfaceBase.get_steer_feedforward_default

    @staticmethod
    def get_params(candidate, fingerprint=gen_empty_fingerprint(), car_fw=None, disable_radar=False):
        ret = CarInterfaceBase.get_std_params(candidate, fingerprint)
        ret.carName = "gm"
        ret.safetyConfigs = [get_safety_config(car.CarParams.SafetyModel.gm)]
        ret.alternativeExperience = 1  # UNSAFE_DISABLE_DISENGAGE_ON_GAS
        ret.pcmCruise = False  # stock cruise control is kept off
        ret.openpilotLongitudinalControl = True  # ASCM vehicles use OP for long
        # NO_ASCM variants have no physical radar CAN. radard still runs for
        # modelV2 lead fusion, but its GM interface correctly uses the
        # vision-only RadarInterfaceBase path for these vehicles.
        ret.radarOffCan = candidate in NO_ASCM

        # Default to normal torque limits
        ret.safetyConfigs[0].safetyParam = 0

        # Start with a baseline lateral tuning for all GM vehicles. Override tuning as needed in each model section below.
        ret.enableGasInterceptor = 0x201 in fingerprint[0]
        # Side Blind Zone Alert (0x142, BCMBlindSpotMonitor), when the car sends it.
        ret.enableBsm = 0x142 in fingerprint[CanBus.POWERTRAIN]
        #ret.minEnableSpeed = 18 * CV.MPH_TO_MS
        ret.minSteerSpeed = GM_MIN_STEER_SPEED_MS
        ret.minEnableSpeed = -1
        #ret.steerRateCost = 0.35  # def : 2.0

        # steerActuatorDelay, steerMaxV 커질수록 인으로 붙고, scale 작을수록 인으로 붙는다.
        # steeractuatordelay는 계산된 주행곡선을 좀더 빠르게 혹은 느리게 반영할지를 결정합니다
        ret.steerActuatorDelay = max(ntune_common_get('steerActuatorDelay'), 0.1)

        ret.mass = 3500. * CV.LB_TO_KG + STD_CARGO_KG
        ret.wheelbase = 2.72
        ret.centerToFront = ret.wheelbase * 0.4
        ret.steerRatio = 16.8  # default Equinox 2019
        # no rear steering, at least on the listed cars above
        ret.steerRatioRear = 0.
        ret.steerControlType = car.CarParams.SteerControlType.torque

        tire_stiffness_factor = 0.444  # 1. 을 기준으로 줄면 민감(오버), 커지면 둔감(언더) DEF : 0.5
        ret.maxSteeringAngleDeg = 1000.  # 최대 조향 각도
        #ret.disableLateralLiveTuning = True

        lateral_control = Params().get("LateralControl", encoding='utf-8')
        if lateral_control == 'INDI':
            ret.lateralTuning.init('indi')
            ret.lateralTuning.indi.innerLoopGainBP = [0.]
            ret.lateralTuning.indi.innerLoopGainV = [3.3]
            ret.lateralTuning.indi.outerLoopGainBP = [0.]
            ret.lateralTuning.indi.outerLoopGainV = [2.8]
            ret.lateralTuning.indi.timeConstantBP = [0.]
            ret.lateralTuning.indi.timeConstantV = [1.4]
            ret.lateralTuning.indi.actuatorEffectivenessBP = [0.]
            ret.lateralTuning.indi.actuatorEffectivenessV = [1.8]
        elif lateral_control == 'LQR':
            ret.lateralTuning.init('lqr')
            ret.lateralTuning.lqr.scale = 1955.0
            ret.lateralTuning.lqr.ki = 0.0315
            ret.lateralTuning.lqr.dcGain = 0.002237852961363602
            ret.lateralTuning.lqr.a = [0., 1., -0.22619643, 1.21822268]
            ret.lateralTuning.lqr.b = [-1.92006585e-04, 3.95603032e-05]
            ret.lateralTuning.lqr.c = [1., 0.]
            ret.lateralTuning.lqr.k = [-110.73572306, 451.22718255]
            ret.lateralTuning.lqr.l = [0.3233671, 0.3185757]
        elif lateral_control == 'PID':
            ret.lateralTuning.init('pid')
            ret.minEnableSpeed = -1
            ret.mass = 1616. + STD_CARGO_KG
            ret.wheelbase = 2.60096
            ret.steerRatio = 16.8
            ret.steerRatioRear = 0.
            ret.centerToFront = 2.0828  # ret.wheelbase * 0.4 # wild guess
            tire_stiffness_factor = 1.0
            # still working on improving lateral
            # ret.steerRateCost = 0.5
            ret.steerActuatorDelay = 0.
            ret.lateralTuning.pid.kpBP, ret.lateralTuning.pid.kiBP = [[10., 41.0], [10., 41.0]]
            ret.lateralTuning.pid.kpV, ret.lateralTuning.pid.kiV = [[0.14, 0.24], [0.01, 0.021]]
            # ret.lateralTuning.pid.kdBP = [0.]
            # ret.lateralTuning.pid.kdV = [0.5]
            ret.lateralTuning.pid.kf = 1.  # for get_steer_feedforward_bolt()
        else:
            params = Params()
            ret.lateralTuning.init('torque')

            try:
              torque_lat_accel_factor = ntune_torque_get('latAccelFactor')  # LAT_ACCEL_FACTOR
              torque_friction = ntune_torque_get('friction')  # FRICTION
            except:
              torque_lat_accel_factor = float(
                    Decimal(params.get("TorqueMaxLatAccel", encoding="utf8")) * Decimal('0.1'))  # LAT_ACCEL_FACTOR
              torque_friction = float(
                    Decimal(params.get("TorqueFriction", encoding="utf8")) * Decimal('0.001'))  # FRICTION
            CarInterfaceBase.configure_torque_tune(ret.lateralTuning, torque_lat_accel_factor, torque_friction,
                                                   LAT_ACCEL_OFFSET=EQUINOX_LAT_ACCEL_OFFSET)


        # TODO: get actual value, for now starting with reasonable value for
        # civic and scaling by mass and wheelbase
        ret.rotationalInertia = scale_rot_inertia(ret.mass, ret.wheelbase)

        # TODO: start from empirically derived lateral slip stiffness for the civic and scale by
        # mass and CG position, so all cars will have approximately similar dyn behaviors
        ret.tireStiffnessFront, ret.tireStiffnessRear = scale_tire_stiffness(ret.mass, ret.wheelbase, ret.centerToFront,
                                                                             tire_stiffness_factor=tire_stiffness_factor)

        # Longitudinal baseline. Adjust kp/ki and actuator delay only after the
        # pedal-command/vehicle-acceleration response has been measured in logs.
        """ret.longitudinalTuning.kpBP = [0., 5. * CV.KPH_TO_MS, 10. * CV.KPH_TO_MS, 20. * CV.KPH_TO_MS,
                                       30. * CV.KPH_TO_MS, 50. * CV.KPH_TO_MS, 60. * CV.KPH_TO_MS,
                                       80. * CV.KPH_TO_MS, 130. * CV.KPH_TO_MS]
        ret.longitudinalTuning.kpV = [0.8, 0.74, 0.66, 0.61, 0.56, 0.51, 0.46, 0.42, 0.38]
        ret.longitudinalTuning.kiBP = [0., 25. * CV.KPH_TO_MS, 130. * CV.KPH_TO_MS]
        ret.longitudinalTuning.kiV = [0.16, 0.12, 0.08]"""

        # 가속감이 줄어들고, 더 부드러운 가속 및 감속이 가능해지며, 연비가 개선
        # 10-50 km/h kp lowered (2026-12-07): at 10-30 km/h the car swung its
        # acceleration by > 0.6 m/s^2 within 2 s 7-10 times a minute against
        # 1.5 at 50-80, and the PID part moved more than the plan (range p50
        # 0.37 vs 0.25). Closed-loop pedal sim (25 drives 12-01..06, plant
        # fitted from the logs) with the delay below: swings 10-20 km/h
        # 5.4 -> 3.9 /min, 20-30 1.9 -> 1.5, 30-50 0.74 -> 0.51, speed
        # tracking 0.02-0.03 m/s looser. 0 km/h stays 0.85 for launches.
        ret.longitudinalTuning.kpBP = [0., 10. * CV.KPH_TO_MS, 30. * CV.KPH_TO_MS, 50. * CV.KPH_TO_MS,
                                       60. * CV.KPH_TO_MS, 80. * CV.KPH_TO_MS, 130. * CV.KPH_TO_MS]
        ret.longitudinalTuning.kpV = [0.85, 0.62, 0.5, 0.5, 0.5, 0.45, 0.4]
        #ret.longitudinalTuning.kpV = [0.8, 0.74, 0.66, 0.61, 0.56, 0.51, 0.46, 0.42, 0.38]
        ret.longitudinalTuning.kiBP = [0., 25. * CV.KPH_TO_MS, 130. * CV.KPH_TO_MS]
        # ret.longitudinalTuning.kiV = [0.18, 0.13, 0.1]  # [0.1, 0.075, 0.05] Ki 값을 높이면 시스템이 오차를 빠르게 보상하려고 하여 반응이 빨라짐
        ret.longitudinalTuning.kiV = [0.16, 0.12, 0.08]

        # Measured pedal -> acceleration lag (2026-12-07, 25 drives): the
        # pedal command shows in d(vEgo)/dt after ~0.35 s (plant fit: 0.35 s
        # dead time + 0.1 s lag at 10-30 km/h, 0.25 + 0.2 at 30-50). 0.05/0.1
        # read the plan's acceleration for "now", so it arrived ~0.3 s late and
        # the PID chased the speed error it left.
        ret.longitudinalActuatorDelayLowerBound = 0.3
        ret.longitudinalActuatorDelayUpperBound = 0.4

        ret.steerLimitTimer = 0.4
        ret.radarTimeStep = 0.0667  # GM radar runs at 15Hz instead of standard 20Hz

        return ret

    def _update(self, c: car.CarControl) -> car.CarState:
        pass

    # returns a car.CarState
    def update(self, c, can_strings):
        self.cp.update_strings(can_strings)
        self.cp_loopback.update_strings(can_strings)

        ret = self.CS.update(self.cp, self.cp_loopback)

        ret.canValid = self.cp.can_valid and self.cp_loopback.can_valid
        ret.cruiseState.enabled = ret.cruiseState.available

        buttonEvents = []

        if self.CS.cruise_buttons != self.CS.prev_cruise_buttons and self.CS.prev_cruise_buttons != CruiseButtons.INIT:
            be = car.CarState.ButtonEvent.new_message()
            be.type = ButtonType.unknown
            if self.CS.cruise_buttons != CruiseButtons.UNPRESS:
                be.pressed = True
                but = self.CS.cruise_buttons
            else:
                be.pressed = False
                but = self.CS.prev_cruise_buttons
            if but == CruiseButtons.RES_ACCEL:
                if not (ret.cruiseState.enabled and ret.standstill):
                    be.type = ButtonType.accelCruise  # Suppress resume button if we're resuming from stop so we don't adjust speed.
            elif but == CruiseButtons.DECEL_SET:
                be.type = ButtonType.decelCruise
            elif but == CruiseButtons.CANCEL:
                be.type = ButtonType.cancel
            elif but == CruiseButtons.MAIN:
                be.type = ButtonType.altButton3
            buttonEvents.append(be)

        # Distance (FCA gap) button: one event per edge. The first frame only
        # seeds prev_distance_button, so a button read as held at start-up
        # does not count as a press.
        if self.CS.distance_button != self.CS.prev_distance_button and self.CS.prev_cruise_buttons != CruiseButtons.INIT:
            be = car.CarState.ButtonEvent.new_message()
            be.type = ButtonType.gapAdjustCruise
            be.pressed = bool(self.CS.distance_button)
            buttonEvents.append(be)

        ret.buttonEvents = buttonEvents
        # TODO: JJS Move this to appropriate place (check other brands)
        EXTRA_GEARS = [GearShifter.sport, GearShifter.low, GearShifter.eco, GearShifter.manumatic]
        events = self.create_common_events(ret, extra_gears=EXTRA_GEARS, pcm_enable=self.CS.CP.pcmCruise)

        # if ret.vEgo < self.CP.minEnableSpeed:
        #  events.add(EventName.belowEngageSpeed)
        # if self.CS.park_brake:
        #  events.add(EventName.parkBrake)
        # if ret.cruiseState.standstill:
        #  events.add(EventName.resumeRequired)
        # if (self.CS.CP.carFingerprint not in NO_ASCM) and self.CS.pcm_acc_status == AccState.FAULTED:
        #  events.add(EventName.accFaulted)
        # if ret.vEgo < self.CP.minSteerSpeed:
        #  events.add(car.CarEvent.EventName.belowSteerSpeed)

        # handle button presses
        # for b in ret.buttonEvents:
        # do enable on both accel and decel buttons
        #  if b.type in (ButtonType.accelCruise, ButtonType.decelCruise) and not b.pressed:
        #    events.add(EventName.buttonEnable)
        # do disable on button down
        #  if b.type == ButtonType.cancel and b.pressed:
        #    events.add(EventName.buttonCancel)

        ###

        if self.CP.enableGasInterceptor:
            # 가속 페달 장착 차량
            main_button_pressed = False
            for b in ret.buttonEvents:
                if (b.type in [ButtonType.decelCruise, ButtonType.accelCruise]) and not b.pressed:
                    self.CS.adaptive_Cruise = True
                    self.CS.enable_lkas = True
                    events.add(EventName.buttonEnable)
                    break
                if (b.type == ButtonType.cancel and b.pressed):
                    self.CS.adaptive_Cruise = False
                    self.CS.enable_lkas = False
                    events.add(EventName.buttonCancel)
                    break
                if (b.type == ButtonType.altButton3 and b.pressed):
                    # MAIN 버튼은 단순히 main_on 플래그를 토글하는 역할로만 두고
                    # adaptive_Cruise 상태는 main_on 상태에 맞춰 아래에서 반영
                    main_button_pressed = True
                    break

            raw_main_on = bool(self.CS.main_on)
            main_filter_initialized = hasattr(self, "_pedal_main_on_filtered")
            if not main_filter_initialized:
                # Adopt the current MAIN level at boot so ACC matches the
                # physical button from the very first frame: MAIN on -> ACC off,
                # MAIN off -> ACC on (polarity block below).
                #
                # This only arms adaptive_Cruise, it cannot engage openpilot by
                # itself: State.disabled -> enabled needs an ET.ENABLE event,
                # which on this car only comes from a SET/RES button release --
                # the same press panda must witness before it grants
                # controlsAllowed. So boot-time init cannot desync the two, and
                # the controlsAllowed mismatch counter only runs while enabled.
                self._pedal_main_on_filtered = raw_main_on
                self._pedal_main_on_sync_frames = 0

            # An explicit MAIN button event is authoritative and remains an
            # immediate pedal kill switch. Without that event, require a
            # sustained raw-signal mismatch before changing pedal state, and
            # never auto-sync into the engaged state without a witnessed
            # button press -- panda requires the same before it grants
            # controlsAllowed, so doing so here would desync from panda again.
            if main_button_pressed:
                if main_filter_initialized:
                    if raw_main_on != self._pedal_main_on_filtered:
                        self._pedal_main_on_filtered = raw_main_on
                    else:
                        self._pedal_main_on_filtered = not self._pedal_main_on_filtered
                self._pedal_main_on_sync_frames = 0
            elif raw_main_on == self._pedal_main_on_filtered:
                self._pedal_main_on_sync_frames = 0
            elif self._pedal_main_on_filtered:
                # ACC disabled, and raw_main_on disagrees (raw is False) without
                # a witnessed button press: do not auto-engage.
                self._pedal_main_on_sync_frames = 0
            else:
                # ACC enabled, and raw_main_on disagrees (raw is True): allow the
                # existing debounce to fail safely back to disabled.
                self._pedal_main_on_sync_frames = min(
                    self._pedal_main_on_sync_frames + 1,
                    PEDAL_MAIN_ON_SIGNAL_SYNC_FRAMES,
                )
                if self._pedal_main_on_sync_frames >= PEDAL_MAIN_ON_SIGNAL_SYNC_FRAMES:
                    self._pedal_main_on_filtered = raw_main_on
                    self._pedal_main_on_sync_frames = 0

            # MAIN 상태에 따라 adaptiveCruise 반영
            if self._pedal_main_on_filtered:
                self.CS.adaptive_Cruise = False
                self.CS.enable_lkas = True
            else:
                self.CS.adaptive_Cruise = True
                self.CS.enable_lkas = True

            ret.adaptiveCruise = self.CS.adaptive_Cruise
            ret.lkasEnable = self.CS.enable_lkas
            ret.cruiseState.available = ret.adaptiveCruise
            ret.cruiseState.enabled = ret.adaptiveCruise

        else:
            # 페달 없는 차량
            if self.CS.main_on:
                self.CS.adaptive_Cruise = True
                self.CS.enable_lkas = True
            else:
                self.CS.adaptive_Cruise = False
                self.CS.enable_lkas = True

        ###

        # The event names go to controlsd as a plain list. Writing them into
        # ret.events (to_msg, ~50 us) only for controlsd to read them straight
        # back out (add_from_msg) was wasted work: controlsd overwrites
        # carState.events with its own full list before it publishes.
        self.event_names = events.events

        # copy back carState packet to CS
        self.CS.out = ret.as_reader()

        return self.CS.out

    def apply(self, c, controls):
        hud_control = c.hudControl
        hud_v_cruise = hud_control.setSpeed
        if hud_v_cruise > 70:
            hud_v_cruise = 0

        # For Openpilot, "enabled" includes pre-enable.
        # In GM, PCM faults out if ACC command overlaps user gas.
        # Does not apply when no built-in ACC
        # TODO: This isn't working right... should maybe use unsafe blah blah
        # pedal was disengaging
        if not self.CP.enableGasInterceptor or self.CP.carFingerprint in NO_ASCM:
            enabled = c.enabled  # and not self.CS.out.gasPressed
        else:
            enabled = c.enabled

        new_actuators, can_sends = self.CC.update(c, enabled, self.CS, self.frame,
                                                  controls,
                                                  c.actuators,
                                                  hud_v_cruise, hud_control.lanesVisible,
                                                  hud_control.leadVisible, hud_control.visualAlert)

        self.frame += 1
        return new_actuators, can_sends
