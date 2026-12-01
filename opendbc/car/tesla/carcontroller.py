import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.tesla.teslacan import TeslaCAN
from opendbc.car.tesla.values import CANBUS, CarControllerParams, TeslaSafetyFlags
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.tesla.coop_steering import CoopSteeringCarController
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP, TeslaSafetyFlagsSP
from opendbc.sunnypilot.car.tesla.dynamic_acc_debug import log_dynamic_acc
from opendbc.sunnypilot.car.tesla.ars408.transmitter import ARS408Transmitter
from opendbc.sunnypilot.car.tesla.speed_limit_controller import TeslaSpeedLimitController

try:
  from openpilot.common.params import Params
except ImportError:
  Params = None

SP_TAKEOVER_RAMP_FRAMES = 100
SP_TAKEOVER_ACCEL_RATE_UP = 0.6
SP_TAKEOVER_ACCEL_RATE_DOWN = 1.5
SERVICE_MODE_FRAME = bytes.fromhex("0000000000800000")
SERVICE_MODE_FRAME_COUNT = 4
SERVICE_MODE_POLL_FRAMES = 25
FOLLOW_UNLIMIT_DREL_M = 35.0
FOLLOW_UNLIMIT_SPEED_KPH = 60.0
ACCEL_MAX_SLEW_DOWN = 0.6
KICK_ASS_MAX_STEER_DEG = 10.0
KEEP_CLOSE_DREL_M = 15.0
KEEP_CLOSE_MAX_STEER_DEG = 20.0
KEEP_CLOSE_EXIT_SPEED_KPH = 10.0
KEEP_CLOSE_STOP_SPEED_KPH = 12.0
KEEP_CLOSE_STOP_EXIT_LOW_KPH = 0.5
EARLY_BRAKE_MIN_SPEED_KPH = 20.0
CUSTOM_ACC_SPEED_MIN_KPH = 5
CUSTOM_ACC_SPEED_MAX_KPH = 140
CUSTOM_ACC_SCROLL_FAST_THRESHOLD = 2
CUSTOM_ACC_SCROLL_FAST_STEP_KPH = 5
JERK_SIGNAL_MIN = -15.36
JERK_SIGNAL_MAX = 15.24
JERK_LIMIT_DEFAULT_MIN = -3.0
JERK_LIMIT_DEFAULT_MAX = 3.0


class TeslaSettings:
  def __init__(self, bridge_lat: bool, bridge_long: bool, alpha_long: bool, kick_ass: bool, catch_up: bool,
               keep_close: bool, early_brake: bool, custom_acc_speed_enabled: bool,
               custom_acc_min_enabled: bool, custom_acc_min_kph: int, bus1_radar: bool):
    self.bridge_lat = bridge_lat
    self.bridge_long = bridge_long
    self.alpha_long = alpha_long
    self.kick_ass = kick_ass
    self.catch_up = catch_up
    self.keep_close = keep_close
    self.early_brake = early_brake
    self.custom_acc_speed_enabled = custom_acc_speed_enabled
    self.custom_acc_min_enabled = custom_acc_min_enabled
    self.custom_acc_min_kph = custom_acc_min_kph
    self.bus1_radar = bus1_radar


def get_safety_CP():
  # We use the TESLA_MODEL_Y platform for lateral limiting to match safety
  # A Model 3 at 40 m/s using the Model Y limits sees a <0.3% difference in max angle (from curvature factor)
  from opendbc.car.tesla.interface import CarInterface
  return CarInterface.get_non_essential_params("TESLA_MODEL_Y")


class CarController(CarControllerBase):
  STEERING_OUTPUT_MAX_DEG = 359.0

  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    self.coop_steer = CoopSteeringCarController()
    self.speed_limit_controller = TeslaSpeedLimitController(CP_SP)
    self.fsd_bridge_enabled = bool(CP_SP.flags & TeslaFlagsSP.FSD_BRIDGE_LAT.value)
    if Params is not None:
      try:
        self.fsd_bridge_enabled = Params().get_bool("TeslaFsdBridgeLat")
      except Exception:
        pass
    self.apply_angle_last = 0
    self.apply_angle_mixed = 0
    self.packer = CANPacker(dbc_names[Bus.party])
    self.tesla_can = TeslaCAN(CP, self.packer)
    self.ars408_transmitter = ARS408Transmitter(CP_SP)

    # Track longitudinal source transitions independently of the 25 Hz TX phase.
    self.prev_stock_longitudinal = False
    self.prev_stock_lateral = False
    self.leaving_stock_pending = False
    self.long_control_counter = None
    self.last_long_control_frame = -4
    self.dynamic_acc_debug_followup_frames = 0
    self.sp_takeover_accel = 0.0
    self.sp_takeover_ramp_frames = 0
    self.das_control_counter_last = None
    self.das_long_control_counter_last = None
    self._service_mode_frames_remaining = 0
    try:
      self._params = Params() if Params is not None else None
    except Exception:
      self._params = None
    self.fsd_long_chill_accel_start = 1.68
    self.fsd_long_chill_accel_end = 0.68
    self.fsd_long_chill_speed_start = 0.0
    self.fsd_long_chill_speed_end = 45.0
    self._follow_unlimit_active = False
    self._keep_close_active = False
    self._keep_close_stop_active = False
    self._early_brake_streak = 0
    self.custom_acc_speed_kph = None
    self._custom_acc_scroll_active = False
    self._custom_acc_scroll_total = 0
    self._custom_acc_scroll_fast = False
    self._accel_max_slew = None
    self.jerk_limits = None
    self.settings = TeslaSettings(False, False, bool(CP.openpilotLongitudinalControl), False, False,
                                  False, False, False, True, 60, False)
    self.update_params(self._params)
    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(get_safety_CP())

  def _safety_flag_enabled(self, flag) -> bool:
    return any(bool(getattr(cfg, "safetyParam", 0) & int(flag.value))
               for cfg in getattr(self.CP, "safetyConfigs", []))

  @staticmethod
  def _param_bool(params, key, default=False) -> bool:
    if params is None:
      return bool(default)
    try:
      return bool(params.get_bool(key))
    except Exception:
      return bool(default)

  @staticmethod
  def _param_value(params, key, default, cast):
    if params is None:
      return default
    try:
      try:
        value = params.get(key, return_default=True)
      except TypeError:
        value = params.get(key)
      if value is None:
        return default
      return cast(value)
    except Exception:
      return default

  def update_params(self, params) -> None:
    self._params = params
    long_chill_safety = self._safety_flag_enabled(TeslaSafetyFlags.FSD_LONG_CHILL)
    long_chill_enabled = self._param_bool(params, "TeslaFsdLongChill", False) and long_chill_safety
    custom_acc_safety = bool(getattr(self.CP_SP, "safetyParam", 0) & int(TeslaSafetyFlagsSP.CUSTOM_ACC_SPEED))
    custom_acc_enabled = self._param_bool(params, "CustomAccSpeedEnabled", False) and custom_acc_safety
    min_kph = self._param_value(params, "CustomAccMinKph", 60, int)
    min_kph = int(np.clip(min_kph, CUSTOM_ACC_SPEED_MIN_KPH, CUSTOM_ACC_SPEED_MAX_KPH))

    self.settings = TeslaSettings(
      self._param_bool(params, "TeslaFsdBridgeLat", bool(self.CP_SP.flags & TeslaFlagsSP.FSD_BRIDGE_LAT.value)),
      long_chill_enabled,
      bool(self.CP.openpilotLongitudinalControl),
      self._param_bool(params, "TeslaKickAss"),
      self._param_bool(params, "TeslaCatchUp"),
      self._param_bool(params, "TeslaKeepClose"),
      self._param_bool(params, "TeslaEarlyBrake"),
      custom_acc_enabled,
      self._param_bool(params, "CustomAccMinEnabled", True),
      min_kph,
      self._param_bool(params, "TeslaBus1Radar"),
    )
    self.fsd_long_chill_enabled = long_chill_enabled
    self.fsd_long_chill_accel_start = float(np.clip(
      self._param_value(params, "TeslaFsdLongChillAccelMaxStart", 1.68, float), 0.1, CarControllerParams.ACCEL_MAX))
    self.fsd_long_chill_accel_end = float(np.clip(
      self._param_value(params, "TeslaFsdLongChillAccelMaxEnd", 0.68, float), 0.1, CarControllerParams.ACCEL_MAX))
    self.fsd_long_chill_speed_start = float(np.clip(
      self._param_value(params, "TeslaFsdLongChillSpeedStart", 0, int), 0, 150))
    self.fsd_long_chill_speed_end = float(np.clip(
      self._param_value(params, "TeslaFsdLongChillSpeedEnd", 45, int), 1, 150))
    if self.fsd_long_chill_speed_end <= self.fsd_long_chill_speed_start:
      self.fsd_long_chill_speed_end = min(150.0, self.fsd_long_chill_speed_start + 5.0)
    self.jerk_limits = self._load_209_jerk_limits()

    if params is not None and self._param_bool(params, "TeslaServiceModeRequest", False):
      self._service_mode_frames_remaining = SERVICE_MODE_FRAME_COUNT
      try:
        params.put_bool("TeslaServiceModeRequest", False)
      except Exception:
        pass

  def _poll_service_mode_request(self) -> None:
    if self._params is None:
      return
    try:
      if self._param_bool(self._params, "TeslaServiceModeRequest", False):
        self._service_mode_frames_remaining = SERVICE_MODE_FRAME_COUNT
        self._params.put_bool("TeslaServiceModeRequest", False)
    except Exception:
      pass

  def _load_209_jerk_limits(self):
    if self._params is None or not self._param_bool(self._params, "TeslaFsdJerkLimit"):
      return None
    jerk_min = self._param_value(self._params, "TeslaFsdJerkMin", JERK_LIMIT_DEFAULT_MIN, float)
    jerk_max = self._param_value(self._params, "TeslaFsdJerkMax", JERK_LIMIT_DEFAULT_MAX, float)
    jerk_min = float(np.clip(jerk_min, JERK_SIGNAL_MIN, 0.0))
    jerk_max = float(np.clip(jerk_max, 0.0, JERK_SIGNAL_MAX))
    return jerk_min, jerk_max

  def _get_fsd_long_chill_accel_max(self, v_ego):
    accel_max = np.interp(
      float(v_ego) * CV.MS_TO_KPH,
      [self.fsd_long_chill_speed_start, self.fsd_long_chill_speed_end],
      [self.fsd_long_chill_accel_start, self.fsd_long_chill_accel_end],
    )
    return float(np.floor((accel_max + 1e-9) / 0.04) * 0.04)

  def _close_follow_unlimit(self, CC_SP, v_ego):
    if not self.settings.catch_up:
      return False
    lead = getattr(CC_SP, "leadOne", None)
    if lead is None or not bool(getattr(lead, "status", False)):
      return False
    return (float(getattr(lead, "dRel", 1e3)) < FOLLOW_UNLIMIT_DREL_M and
            float(v_ego) * CV.MS_TO_KPH <= FOLLOW_UNLIMIT_SPEED_KPH)

  def _get_accel_max_limit(self, v_ego, CC_SP):
    if not self.fsd_long_chill_enabled:
      self._follow_unlimit_active = False
      self._accel_max_slew = None
      return None

    target = self._get_fsd_long_chill_accel_max(v_ego)
    if self._close_follow_unlimit(CC_SP, v_ego):
      self._follow_unlimit_active = True
      self._accel_max_slew = None
      return None

    if self._follow_unlimit_active:
      self._follow_unlimit_active = False
      self._accel_max_slew = CarControllerParams.ACCEL_MAX
    elif self._accel_max_slew is None:
      self._accel_max_slew = target

    if self._accel_max_slew > target:
      self._accel_max_slew = max(target, self._accel_max_slew - ACCEL_MAX_SLEW_DOWN * DT_CTRL)
    else:
      self._accel_max_slew = target
    return self._accel_max_slew

  def _reset_custom_acc_scroll(self):
    self._custom_acc_scroll_active = False
    self._custom_acc_scroll_total = 0
    self._custom_acc_scroll_fast = False

  def _update_custom_acc_reference_speed(self, current_speed_ms, speed_limit_ms, assisted_driving_enabled, min_speed_kph):
    if assisted_driving_enabled and self.custom_acc_speed_kph is not None:
      return

    reference_kph = round(max(float(current_speed_ms), float(speed_limit_ms)) * CV.MS_TO_KPH)
    self.custom_acc_speed_kph = int(np.clip(reference_kph, min_speed_kph, CUSTOM_ACC_SPEED_MAX_KPH))

  @staticmethod
  def _decode_custom_acc_scroll_events(scroll_frames):
    events = []
    for dat in scroll_frames:
      if len(dat) >= 4 and (dat[0] & 0x03) == 1:
        raw_ticks = dat[3] & 0x3F
        events.append(raw_ticks - 0x40 if raw_ticks & 0x20 else raw_ticks)
    return events

  def _process_custom_acc_scroll_events(self, scroll_events, enabled):
    if not enabled:
      self._reset_custom_acc_scroll()
      return

    for ticks in scroll_events:
      ticks = int(ticks)
      if ticks != 0:
        self._custom_acc_scroll_active = True
        self._custom_acc_scroll_total += ticks
        self._custom_acc_scroll_fast |= abs(ticks) >= CUSTOM_ACC_SCROLL_FAST_THRESHOLD
        continue

      if not self._custom_acc_scroll_active:
        continue

      total = self._custom_acc_scroll_total
      if total != 0 and self.custom_acc_speed_kph is not None:
        if self._custom_acc_scroll_fast:
          delta = CUSTOM_ACC_SCROLL_FAST_STEP_KPH if total > 0 else -CUSTOM_ACC_SCROLL_FAST_STEP_KPH
        else:
          delta = total
        self.custom_acc_speed_kph = int(np.clip(self.custom_acc_speed_kph + delta,
                                                CUSTOM_ACC_SPEED_MIN_KPH,
                                                CUSTOM_ACC_SPEED_MAX_KPH))
      self._reset_custom_acc_scroll()

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []
    if self.frame % SERVICE_MODE_POLL_FRAMES == 0:
      self._poll_service_mode_request()
    if self._service_mode_frames_remaining > 0:
      can_sends.append((0x339, SERVICE_MODE_FRAME, CANBUS.vehicle))
      self._service_mode_frames_remaining -= 1
    can_sends.extend(self.ars408_transmitter.update(self.frame, CS.out))
    speed_limit_sends = self.speed_limit_controller.update(CC, CS, now_nanos)
    can_sends.extend(speed_limit_sends)
    if speed_limit_sends:
      log_dynamic_acc(
        "carcontroller", "auto_speed_limit_tick", frame=self.frame,
        target_speed=float(CS.tesla_speed_limit_target),
        current_set_speed=float(CS.out.cruiseState.speedCluster),
        target_display_speed=self.speed_limit_controller.target_display,
        current_display_speed=self.speed_limit_controller.current_display,
        remaining_steps=self.speed_limit_controller.remaining_steps,
        data=speed_limit_sends[0].dat.hex(),
      )

    # Wait until the override condition clears before steering
    # Canceling is done on rising edge of CS.out.steeringDisengage and is handled generically with CC.cruiseControl.cancel
    lat_active = CC.latActive and not CS.out.steeringDisengage
    stock_lateral = bool(getattr(CS, "tesla_stock_lateral_active", False))
    entering_stock_lateral = stock_lateral and not self.prev_stock_lateral
    leaving_stock_lateral = not stock_lateral and self.prev_stock_lateral

    if entering_stock_lateral:
      lateral_handoff_msg = self.tesla_can.create_stock_lateral_handoff(CS.out.steeringAngleDeg)
      can_sends.append(lateral_handoff_msg)
      self._log_lateral_transition("entering_stock_lateral", CC, CS, handoff_msg=lateral_handoff_msg)
    elif leaving_stock_lateral:
      self.apply_angle_last = CS.out.steeringAngleDeg
      self.coop_steer.reset_override_state(self.apply_angle_last)
      self._log_lateral_transition("leaving_stock_lateral", CC, CS)

    if self.frame % 2 == 0 and not stock_lateral:
      stock_steering = getattr(CS, "das_steering_control", None)
      fsd_bridge_active = self.fsd_bridge_enabled and stock_steering is not None
      if fsd_bridge_active:
        # Tesla CAN steering angles use the opposite sign from openpilot's convention.
        apply_angle = -float(stock_steering["DAS_steeringAngleRequest"])
        stock_control_type = int(stock_steering["DAS_steeringControlType"])
      else:
        # Angular rate limit based on speed
        self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw,
                                                            CS.out.steeringAngleDeg, lat_active, CarControllerParams, self.VM)
        apply_angle = self.apply_angle_last
        stock_control_type = None

      coop_steering = self.coop_steer.update(
        apply_angle, lat_active, self.CP_SP, CS, self.VM,
        apply_limits=not fsd_bridge_active, control_type=stock_control_type,
      )
      apply_angle = float(np.clip(coop_steering.steeringAngleDeg, -self.STEERING_OUTPUT_MAX_DEG, self.STEERING_OUTPUT_MAX_DEG))
      self.apply_angle_mixed = apply_angle

      if fsd_bridge_active:
        can_sends.append(self.tesla_can.create_steering_control(
          apply_angle, True, control_type=coop_steering.control_type,
          haptic_request=stock_steering.get("DAS_steeringHapticRequest", 0), raw_control_type=True,
        ))
      else:
        can_sends.append(self.tesla_can.create_steering_control(
          apply_angle, coop_steering.lat_active, coop_steering.control_type,
        ))

    if self.frame % 10 == 0:
      can_sends.append(self.tesla_can.create_steering_allowed())

    # Longitudinal control
    stock_aeb = bool(CS.out.stockAeb)
    autopark = bool(getattr(CS, "summon", False)) or bool(getattr(CS, "autopark", False))
    alpha_long = bool(self.CP.openpilotLongitudinalControl)
    bridge_stock_long = self.settings.bridge_long and not alpha_long
    accel_max_limit = self._get_accel_max_limit(CS.out.vEgo, CC_SP) if self.fsd_long_chill_enabled else None
    accel_max = CarControllerParams.ACCEL_MAX if accel_max_limit is None else min(CarControllerParams.ACCEL_MAX, accel_max_limit)
    comma_accel = (float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, accel_max))
                   if CC.longActive else 0.0)
    CS.comma2B9Accel = comma_accel
    CS.comma2B9Speed = min(max(CS.out.vEgo + comma_accel, 0.0) * CV.MS_TO_KPH, 400.0)

    das_long = getattr(CS, "das_long_control", None)
    kick_ass_active = False
    keep_close_active = False
    keep_close_stop_active = False
    early_brake_active = False
    bridge_ready = (bridge_stock_long and CS.out.cruiseState.enabled and not autopark and
                    not stock_aeb and not CS.tesla_stock_longitudinal_active and das_long is not None)
    if bridge_ready:
      current_speed_kph = CS.out.vEgo * CV.MS_TO_KPH
      cruise_speed_kph = CS.out.cruiseState.speed * CV.MS_TO_KPH
      stock_accel = float(das_long["DAS_velocityProfile_accelFwd_t0"])
      stock_speed = float(das_long["DAS_velocityProfile_futureTargetSpeedFwd"])
      lead = getattr(CC_SP, "leadOne", None)
      has_lead = lead is not None and bool(getattr(lead, "status", False))
      blinker_on = CS.out.leftBlinker or CS.out.rightBlinker

      if self._keep_close_active:
        if (not self.settings.keep_close or not has_lead or
            current_speed_kph >= KEEP_CLOSE_EXIT_SPEED_KPH or stock_accel >= CS.comma2B9Accel):
          self._keep_close_active = False
      elif (False and self.settings.keep_close and has_lead and
            float(getattr(lead, "dRel", 1e3)) < KEEP_CLOSE_DREL_M and
            abs(CS.out.steeringAngleDeg) <= KEEP_CLOSE_MAX_STEER_DEG and
            float(getattr(lead, "vLead", 0.0)) > 0.0 and
            current_speed_kph == 0.0 and CS.comma2B9Accel > 0.0 and
            stock_accel == 0.0 and not blinker_on):
        self._keep_close_active = True
      keep_close_active = self._keep_close_active

      if self._keep_close_stop_active:
        if (not self.settings.keep_close or not has_lead or
            current_speed_kph <= KEEP_CLOSE_STOP_EXIT_LOW_KPH or
            current_speed_kph > KEEP_CLOSE_STOP_SPEED_KPH or stock_accel > CS.comma2B9Accel):
          self._keep_close_stop_active = False
      elif (self.settings.keep_close and not keep_close_active and has_lead and
            float(getattr(lead, "dRel", 1e3)) < KEEP_CLOSE_DREL_M and
            abs(CS.out.steeringAngleDeg) <= KEEP_CLOSE_MAX_STEER_DEG and
            float(getattr(lead, "vLead", 0.0)) <= 0.0 and
            0.0 < current_speed_kph <= KEEP_CLOSE_STOP_SPEED_KPH and
            stock_accel < CS.comma2B9Accel):
        self._keep_close_stop_active = True
      keep_close_stop_active = self._keep_close_stop_active

      kick_ass_active = (self.settings.kick_ass and
                         not bool(getattr(CC_SP, "kickAssNavigationBlocked", True)) and
                         not has_lead and cruise_speed_kph >= 80.0 and
                         current_speed_kph < cruise_speed_kph and current_speed_kph > 70.0 and
                         abs(CS.out.steeringAngleDeg) <= KICK_ASS_MAX_STEER_DEG and not blinker_on and
                         -0.2 < stock_accel <= 0.04 and CS.comma2B9Accel > stock_accel and
                         CS.comma2B9Accel > 0.0)
      early_brake_active = (self.settings.early_brake and has_lead and
                            stock_accel > CS.comma2B9Accel and
                            float(getattr(lead, "vRel", 0.0)) < 0.0 and
                            not keep_close_active and not keep_close_stop_active and
                            not blinker_on and current_speed_kph > EARLY_BRAKE_MIN_SPEED_KPH)
      if early_brake_active:
        self._early_brake_streak += 1
      else:
        self._early_brake_streak = 0

      long_counter = int(das_long["DAS_longControlCounter"])
      if long_counter != self.das_long_control_counter_last:
        das_long_to_send = dict(das_long)
        if keep_close_active or keep_close_stop_active:
          das_long_to_send["DAS_velocityProfile_accelFwd_t0"] = CS.comma2B9Accel
          das_long_to_send["DAS_velocityProfile_futureTargetSpeedFwd"] = CS.comma2B9Speed
        elif kick_ass_active:
          das_long_to_send["DAS_velocityProfile_accelFwd_t0"] = min(stock_accel + 0.12, CS.comma2B9Accel)
        elif early_brake_active:
          sp_share = min(1.0, 0.2 + 0.008 * (self._early_brake_streak - 1))
          das_long_to_send["DAS_velocityProfile_accelFwd_t0"] = stock_accel * (1.0 - sp_share) + CS.comma2B9Accel * sp_share
          das_long_to_send["DAS_velocityProfile_futureTargetSpeedFwd"] = stock_speed * (1.0 - sp_share) + CS.comma2B9Speed * sp_share
        can_sends.append(self.tesla_can.create_longitudinal_209_bridge(das_long_to_send, None, self.jerk_limits))
        self.das_long_control_counter_last = long_counter
    else:
      self.das_long_control_counter_last = None
      self._early_brake_streak = 0
      if not bridge_stock_long:
        self._keep_close_active = False
        self._keep_close_stop_active = False

    CS.kickAssActive = kick_ass_active
    CS.catchUpActive = bool(self.fsd_long_chill_enabled and accel_max_limit is None)
    CS.keepCloseActive = keep_close_active
    CS.keepCloseStopActive = keep_close_stop_active
    CS.earlyBrakeActive = early_brake_active

    if self.CP.openpilotLongitudinalControl:
      entering_stock = CS.tesla_stock_longitudinal_active and not self.prev_stock_longitudinal
      leaving_stock = not CS.tesla_stock_longitudinal_active and self.prev_stock_longitudinal
      if entering_stock:
        # Safety consumes the marker as an internal handoff request; it is never
        # transmitted onto the vehicle bus.
        handoff_msg = self.tesla_can.create_stock_longitudinal_handoff(CS.das_control)
        self.das_control_counter_last = None
        can_sends.append(handoff_msg)
        self.dynamic_acc_debug_followup_frames = 100
        self._log_longitudinal_transition("entering_stock", CC, CS, handoff_msg=handoff_msg)
        self.leaving_stock_pending = False
        self.sp_takeover_ramp_frames = 0
      elif leaving_stock:
        self.leaving_stock_pending = True
        self.sp_takeover_accel = self._stock_takeover_accel(CS)
        self.sp_takeover_ramp_frames = SP_TAKEOVER_RAMP_FRAMES
        self.dynamic_acc_debug_followup_frames = 100
        self._log_longitudinal_transition("leaving_stock", CC, CS)

      long_control_due = (self.frame - self.last_long_control_frame) >= 4
      if long_control_due or self.leaving_stock_pending:
        # SP mode sends OP's own DAS_control. Stock mode lets panda forward the OEM DAS_control.
        if not CS.tesla_stock_longitudinal_active and not autopark and not stock_aeb:
          state, accel = self._longitudinal_state_accel(
            self.leaving_stock_pending, self._cruise_enabled(CS), CC.longActive,
            CC.cruiseControl.cancel, self._limited_sp_takeover_accel(CC.longActive, comma_accel),
          )
          cntr = self._next_long_control_counter(CS.das_control["DAS_controlCounter"], self.leaving_stock_pending)
          long_msg = self.tesla_can.create_longitudinal_command(state, accel, cntr, CS.out.vEgo, CC.longActive, CS.cruise_override)
          can_sends.append(long_msg)
          if self.leaving_stock_pending or self.dynamic_acc_debug_followup_frames > 0:
            self._log_longitudinal_transition("sp_command", CC, CS, state=state, accel=accel, counter=cntr, long_msg=long_msg)
          self.last_long_control_frame = self.frame
          self.leaving_stock_pending = False

      if self.dynamic_acc_debug_followup_frames > 0:
        self.dynamic_acc_debug_followup_frames -= 1

    else:
      # Increment counter so cancel is prioritized even without openpilot longitudinal
      if CC.cruiseControl.cancel:
        self.das_control_counter_last = None
        cntr = (CS.das_control["DAS_controlCounter"] + 1) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False, True))
      elif (bridge_stock_long and CS.out.cruiseState.enabled and not autopark and
            not stock_aeb and not CS.tesla_stock_longitudinal_active):
        stock_counter = int(CS.das_control["DAS_controlCounter"])
        if stock_counter != self.das_control_counter_last:
          can_sends.append(self.tesla_can.create_longitudinal_bridge(CS.das_control, None))
          self.das_control_counter_last = stock_counter
      else:
        self.das_control_counter_last = None

    # TODO: HUD control
    reference_min_kph = self.settings.custom_acc_min_kph if self.settings.custom_acc_min_enabled else CUSTOM_ACC_SPEED_MIN_KPH
    self._update_custom_acc_reference_speed(CS.out.vEgo, CS.out_sp.speedLimit, CC.enabled, reference_min_kph)
    custom_acc_scroll_active = (self.settings.custom_acc_speed_enabled and not self.settings.bus1_radar and
                                CC.enabled)
    scroll_events = self._decode_custom_acc_scroll_events(CS.custom_acc_scroll_frames) if custom_acc_scroll_active else []
    self._process_custom_acc_scroll_events(scroll_events, custom_acc_scroll_active)
    if (self.settings.custom_acc_speed_enabled and not autopark and self.custom_acc_speed_kph is not None and
        bool(getattr(CS, "das_status2_updated", False)) and getattr(CS, "das_status2_raw", None) is not None):
      can_sends.append(self.tesla_can.create_custom_acc_speed(CS.das_status2_raw, self.custom_acc_speed_kph))

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_mixed
    new_actuators.accel = self.coop_steer.coop_apply_angle_sat_last # debug
    new_actuators.curvature = float(self.coop_steer.debug_angle_desired_limited) # debug
    new_actuators.torque = float(self.coop_steer.angle_override) # debug

    self.prev_stock_longitudinal = CS.tesla_stock_longitudinal_active
    self.prev_stock_lateral = stock_lateral
    self.frame += 1
    return new_actuators, can_sends

  def _next_long_control_counter(self, stock_counter, resync=False):
    if self.long_control_counter is None or resync:
      self.long_control_counter = int(stock_counter)
    self.long_control_counter = (self.long_control_counter + 1) % 8
    return self.long_control_counter

  @staticmethod
  def _longitudinal_state_accel(leaving_stock, cruise_enabled, long_active, cancel, requested_accel):
    if leaving_stock:
      state = 4 if cruise_enabled else 13
    else:
      state = 13 if cancel else 4
    accel = float(np.clip(requested_accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX)) if long_active else 0.0
    return state, accel

  @staticmethod
  def _cruise_enabled(CS):
    return CS.out.cruiseState.enabled

  @staticmethod
  def _stock_accel_midpoint(CS):
    das = CS.das_control
    return float(np.clip((float(das["DAS_accelMin"]) + float(das["DAS_accelMax"])) / 2.0,
                         CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))

  @staticmethod
  def _stock_takeover_accel(CS):
    # The OEM min/max values are an allowed envelope, not the acceleration
    # currently applied to the vehicle. Start at measured acceleration so the
    # source edge does not briefly release or add braking.
    measured_accel = float(CS.out.aEgo)
    if not np.isfinite(measured_accel):
      return CarController._stock_accel_midpoint(CS)
    return float(np.clip(measured_accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))

  def _limited_sp_takeover_accel(self, long_active, requested_accel):
    requested_accel = float(np.clip(requested_accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    if not long_active or self.sp_takeover_ramp_frames <= 0:
      self.sp_takeover_accel = requested_accel
      return requested_accel

    elapsed_frames = min(4, max(1, self.frame - self.last_long_control_frame))
    dt = elapsed_frames * DT_CTRL
    rate = SP_TAKEOVER_ACCEL_RATE_UP if requested_accel > self.sp_takeover_accel else SP_TAKEOVER_ACCEL_RATE_DOWN
    max_delta = rate * dt
    self.sp_takeover_accel = float(np.clip(requested_accel,
                                           self.sp_takeover_accel - max_delta,
                                           self.sp_takeover_accel + max_delta))
    self.sp_takeover_ramp_frames = max(0, self.sp_takeover_ramp_frames - elapsed_frames)
    if abs(self.sp_takeover_accel - requested_accel) < 1e-3:
      self.sp_takeover_ramp_frames = 0
    return self.sp_takeover_accel

  def _log_lateral_transition(self, event, CC, CS, **extra):
    can_payloads = {
      key: value[1].hex() if value is not None else None
      for key, value in extra.items() if key.endswith("_msg")
    }
    log_dynamic_acc(
      "carcontroller", event,
      frame=self.frame,
      stock_lateral_active=bool(getattr(CS, "tesla_stock_lateral_active", False)),
      previous_stock_lateral_active=self.prev_stock_lateral,
      cc_lat_active=CC.latActive,
      sp_steering_angle_request=CC.actuators.steeringAngleDeg,
      steering_angle=CS.out.steeringAngleDeg,
      steering_torque=CS.out.steeringTorque,
      oem_steering_angle_request=(getattr(CS, "das_steering_control", {}) or {}).get("DAS_steeringAngleRequest"),
      oem_steering_control_type=(getattr(CS, "das_steering_control", {}) or {}).get("DAS_steeringControlType"),
      **can_payloads,
    )

  def _log_longitudinal_transition(self, event, CC, CS, **extra):
    das = CS.das_control
    can_payloads = {
      key: value[1].hex() if value is not None else None
      for key, value in extra.items() if key.endswith("_msg")
    }
    values = {key: value for key, value in extra.items() if not key.endswith("_msg")}
    log_dynamic_acc(
      "carcontroller", event,
      frame=self.frame,
      python_stock_active=CS.tesla_stock_longitudinal_active,
      previous_stock_active=self.prev_stock_longitudinal,
      leaving_stock_pending=self.leaving_stock_pending,
      cc_enabled=CC.enabled,
      cc_long_active=CC.longActive,
      cc_cancel=CC.cruiseControl.cancel,
      cruise_enabled=self._cruise_enabled(CS),
      cruise_override=CS.cruise_override,
      ego_speed=CS.out.vEgo,
      requested_accel=CC.actuators.accel,
      sp_takeover_accel=self.sp_takeover_accel,
      sp_takeover_ramp_frames=self.sp_takeover_ramp_frames,
      das_acc_state=das.get("DAS_accState"),
      das_set_speed=das.get("DAS_setSpeed"),
      das_accel_min=das.get("DAS_accelMin"),
      das_accel_max=das.get("DAS_accelMax"),
      das_aeb_event=das.get("DAS_aebEvent"),
      das_counter=das.get("DAS_controlCounter"),
      **values,
      **can_payloads,
    )
