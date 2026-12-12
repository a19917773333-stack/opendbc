from dataclasses import dataclass

import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.tesla.teslacan import TeslaCAN
from opendbc.car.tesla.values import CANBUS, CarControllerParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.tesla.coop_steering import CoopSteeringCarController
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP

try:
  from openpilot.common.params import Params
except ImportError:
  Params = None


def get_safety_CP():
  # We use the TESLA_MODEL_Y platform for lateral limiting to match safety.
  # A Model 3 at 40 m/s using the Model Y limits sees a <0.3% angle difference.
  from opendbc.car.tesla.interface import CarInterface
  return CarInterface.get_non_essential_params("TESLA_MODEL_Y")


@dataclass(frozen=True)
class TeslaFsdSettings:
  bridge_lat: bool = False
  bridge_long: bool = False
  alpha_long: bool = False
  kick_ass: bool = False
  catch_up: bool = False
  jerk_limit: bool = False
  jerk_min: float = -3.0
  jerk_max: float = 3.0


class CarController(CarControllerBase):
  STEERING_OUTPUT_MAX_DEG = 359.0
  JERK_SIGNAL_MIN = -15.36
  JERK_SIGNAL_MAX = 15.24
  FOLLOW_UNLIMIT_DREL_M = 35.0
  FOLLOW_UNLIMIT_SPEED_KPH = 60.0
  ACCEL_MAX_SLEW_DOWN = 0.6
  KICK_ASS_MAX_STEER_DEG = 10.0
  KICK_ASS_BOOST = 0.12

  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    self.coop_steer = CoopSteeringCarController()
    self.apply_angle_last = 0.0
    self.apply_angle_mixed = 0.0
    self.fsd_bridge_active = False
    self.das_control_counter_last = None
    self.das_long_control_counter_last = None

    self.packer = CANPacker(dbc_names[Bus.party])
    self.tesla_can = TeslaCAN(CP, self.packer)
    self._params = Params() if Params is not None else None
    self._service_mode_frames_remaining = 0
    self._service_mode_status_until_ns = 0
    self._follow_unlimit_active = False
    self._accel_max_slew = None

    self._load_dynamic_curve_from_cp_sp()
    self.settings = self._read_settings()
    self._request_service_mode_if_needed()

    # Vehicle model used by openpilot's normal lateral limiter.
    self.VM = VehicleModel(get_safety_CP())

  def _load_dynamic_curve_from_cp_sp(self):
    flags = int(self.CP_SP.flags)
    accel_start_units = (flags & int(TeslaFlagsSP.FSD_LONG_CHILL_DYNAMIC_ACCEL_START_MASK)) >> 8
    accel_end_units = (flags & int(TeslaFlagsSP.FSD_LONG_CHILL_DYNAMIC_ACCEL_END_MASK)) >> 15
    speed_start_units = (flags & int(TeslaFlagsSP.FSD_LONG_CHILL_DYNAMIC_SPEED_START_MASK)) >> 22
    speed_end_units = (flags & int(TeslaFlagsSP.FSD_LONG_CHILL_DYNAMIC_SPEED_END_MASK)) >> 27
    self.fsd_long_chill_accel_start = accel_start_units * 0.04 if accel_start_units else 1.68
    self.fsd_long_chill_accel_end = accel_end_units * 0.04 if accel_end_units else 0.68
    self.fsd_long_chill_speed_start = speed_start_units * 5.0
    self.fsd_long_chill_speed_end = max(speed_end_units * 5.0, self.fsd_long_chill_speed_start + 5.0)

  def _get_param(self, key):
    if self._params is None:
      return None
    try:
      return self._params.get(key, return_default=True)
    except TypeError:
      try:
        return self._params.get(key)
      except Exception:
        return None

  def _get_param_float(self, key, default):
    try:
      return float(self._get_param(key))
    except (TypeError, ValueError):
      return float(default)

  def _read_settings(self) -> TeslaFsdSettings:
    if self._params is None:
      return TeslaFsdSettings(
        bridge_lat=bool(self.CP_SP.flags & TeslaFlagsSP.FSD_BRIDGE_LAT),
        bridge_long=bool(self.CP_SP.flags & TeslaFlagsSP.FSD_LONG_CHILL),
        alpha_long=bool(self.CP.openpilotLongitudinalControl),
        kick_ass=False,
        catch_up=False,
      )

    jerk_limit = bool(self._params.get_bool("TeslaFsdJerkLimit"))
    jerk_min = float(np.clip(self._get_param_float("TeslaFsdJerkMin", -3.0),
                             self.JERK_SIGNAL_MIN, 0.0))
    jerk_max = float(np.clip(self._get_param_float("TeslaFsdJerkMax", 3.0),
                             0.0, self.JERK_SIGNAL_MAX))
    return TeslaFsdSettings(
      bridge_lat=bool(self._params.get_bool("TeslaFsdBridgeLat")),
      bridge_long=bool(self._params.get_bool("TeslaFsdLongChill")),
      alpha_long=bool(self._params.get_bool("AlphaLongitudinalEnabled")),
      kick_ass=bool(self._params.get_bool("TeslaKickAss")),
      catch_up=bool(self._params.get_bool("TeslaCatchUp")),
      jerk_limit=jerk_limit,
      jerk_min=jerk_min,
      jerk_max=jerk_max,
    )

  def _request_service_mode_if_needed(self):
    if self._params is not None and self._params.get_bool("TeslaServiceModeRequest"):
      self._service_mode_frames_remaining = 4
      self._params.put_bool("TeslaServiceModeRequest", False)

  def _get_fsd_long_chill_accel_max(self, v_ego):
    speed_kph = v_ego * 3.6
    accel_max = np.interp(
      speed_kph,
      [self.fsd_long_chill_speed_start, self.fsd_long_chill_speed_end],
      [self.fsd_long_chill_accel_start, self.fsd_long_chill_accel_end],
    )
    return float(np.floor((accel_max + 1e-9) / 0.04) * 0.04)

  def _close_follow_unlimit(self, CC_SP, v_ego):
    """Catch Up releases the dynamic accel cap during close, low-speed following."""
    if not self.settings.catch_up:
      return False
    lead = getattr(CC_SP, "leadOne", None)
    if lead is None or not bool(getattr(lead, "status", False)):
      return False
    return (float(getattr(lead, "dRel", 1e3)) < self.FOLLOW_UNLIMIT_DREL_M and
            (v_ego * 3.6) <= self.FOLLOW_UNLIMIT_SPEED_KPH)

  def _get_catch_up_accel_max_limit(self, v_ego, CC_SP):
    """Returns None while Catch Up is releasing the cap, otherwise the active limit."""
    if not self.settings.catch_up:
      self._follow_unlimit_active = False
      self._accel_max_slew = None
      return None

    target = float(self._get_fsd_long_chill_accel_max(v_ego))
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
      self._accel_max_slew = max(target, self._accel_max_slew - self.ACCEL_MAX_SLEW_DOWN * DT_CTRL)
    else:
      self._accel_max_slew = target
    return self._accel_max_slew

  def _jerk_limits(self):
    if not self.settings.jerk_limit:
      return None
    return self.settings.jerk_min, self.settings.jerk_max

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []
    self.settings = self._read_settings()
    autopark_active = bool(getattr(CS, "autopark", False) or getattr(CS, "summon", False))

    if not autopark_active and self.frame % 50 == 0:
      self._request_service_mode_if_needed()

    if not autopark_active and self._service_mode_frames_remaining > 0:
      can_sends.append((0x339, bytes.fromhex("0000000000800000"), CANBUS.vehicle))
      self._service_mode_frames_remaining -= 1
      self._service_mode_status_until_ns = now_nanos + 3_000_000_000

    # Wait until a driver override clears before steering.
    lat_active = CC.latActive and not CS.out.steeringDisengage

    if not autopark_active and self.frame % CarControllerParams.STEER_STEP == 0:
      stock_steering = getattr(CS, "das_steering_control", None)
      bridge_lat = self.settings.bridge_lat and stock_steering is not None

      if bridge_lat:
        # Tesla requests use the opposite sign from openpilot's convention.
        apply_angle = -float(stock_steering["DAS_steeringAngleRequest"])
        self.apply_angle_last = apply_angle
      else:
        apply_angle = apply_steer_angle_limits_vm(
          actuators.steeringAngleDeg,
          self.apply_angle_last,
          CS.out.vEgoRaw,
          CS.out.steeringAngleDeg,
          lat_active,
          CarControllerParams,
          self.VM,
        )
        self.apply_angle_last = apply_angle

      apply_angle, steer_enabled = self.coop_steer.update(
        apply_angle,
        lat_active,
        self.CP_SP,
        CS,
        self.VM,
        apply_limits=not bridge_lat,
      )
      apply_angle = float(np.clip(apply_angle, -self.STEERING_OUTPUT_MAX_DEG, self.STEERING_OUTPUT_MAX_DEG))
      self.apply_angle_mixed = apply_angle

      if bridge_lat:
        can_sends.append(self.tesla_can.create_steering_control(
          apply_angle,
          True,
          control_type=int(stock_steering["DAS_steeringControlType"]),
          haptic_request=stock_steering["DAS_steeringHapticRequest"],
        ))
      else:
        can_sends.append(self.tesla_can.create_steering_control(apply_angle, steer_enabled))
      self.fsd_bridge_active = bridge_lat

    elif autopark_active and self.frame % CarControllerParams.STEER_STEP == 0:
      # Native Tesla Autopark owns lateral control. Do not inject a competing
      # steering or steering-allowed frame while it is active.
      self.fsd_bridge_active = False
      self.apply_angle_last = float(CS.out.steeringAngleDeg)
      self.apply_angle_mixed = self.apply_angle_last
      self.coop_steer.reset_override_state(self.apply_angle_last)

    if not autopark_active and self.frame % 10 == 0:
      can_sends.append(self.tesla_can.create_steering_allowed())

    stock_aeb = bool(CS.out.stockAeb)
    block_long_replacement = stock_aeb or autopark_active

    bridge_stock_long = self.settings.bridge_long and not self.settings.alpha_long
    das_long = getattr(CS, "das_long_control", None)
    catch_up_accel_max_limit = self._get_catch_up_accel_max_limit(CS.out.vEgo, CC_SP)
    planned_accel = (float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
                     if CC.longActive else 0.0)
    kick_ass_active = False
    fsd_bridge_long_active = False

    if bridge_stock_long and CS.out.cruiseState.enabled and not block_long_replacement and das_long is not None:
      if int(das_long["DAS_longControlStack"]) == 3:
        fsd_bridge_long_active = True
        long_counter = int(das_long["DAS_longControlCounter"])
        if long_counter != self.das_long_control_counter_last:
          stock_accel = float(das_long["DAS_velocityProfile_accelFwd_t0"])
          cruise_speed = float(getattr(CS, "vCruise", CS.out.cruiseState.speed * 3.6))
          current_speed = CS.out.vEgo * 3.6
          lead = getattr(CC_SP, "leadOne", None)
          has_lead = lead is not None and bool(getattr(lead, "status", False))
          blinker_on = bool(CS.out.leftBlinker or CS.out.rightBlinker)
          kick_ass_active = (
            self.settings.kick_ass and
            not has_lead and
            cruise_speed >= 80.0 and
            current_speed < cruise_speed and
            current_speed > 70.0 and
            abs(CS.out.steeringAngleDeg) <= self.KICK_ASS_MAX_STEER_DEG and
            not blinker_on and
            -0.2 < stock_accel <= 0.04 and
            planned_accel > stock_accel and
            planned_accel > 0.0
          )

          das_long_to_send = dict(das_long)
          if kick_ass_active:
            das_long_to_send["DAS_velocityProfile_accelFwd_t0"] = min(
              stock_accel + self.KICK_ASS_BOOST, planned_accel
            )
          can_sends.append(self.tesla_can.create_longitudinal_209_bridge(
            das_long_to_send,
            accel_max_limit=catch_up_accel_max_limit,
            jerk_limits=self._jerk_limits(),
          ))
          self.das_long_control_counter_last = long_counter
      else:
        self.das_long_control_counter_last = None
    else:
      self.das_long_control_counter_last = None

    CS.kickAssActive = kick_ass_active
    CS.catchUpActive = self.settings.catch_up and catch_up_accel_max_limit is None
    CS.fsdBridgeLatActive = self.fsd_bridge_active
    CS.fsdBridgeLongActive = fsd_bridge_long_active
    CS.serviceModeActive = now_nanos < self._service_mode_status_until_ns

    if self.settings.alpha_long:
      self.das_control_counter_last = None
      if not block_long_replacement and self.frame % 4 == 0:
        state = 13 if CC.cruiseControl.cancel else 4  # ACC_ON / ACC_CANCEL_GENERIC_SILENT
        if self.settings.catch_up:
          alpha_accel_max_limit = (CarControllerParams.ACCEL_MAX if catch_up_accel_max_limit is None
                                   else catch_up_accel_max_limit)
        else:
          alpha_accel_max_limit = self._get_fsd_long_chill_accel_max(CS.out.vEgo)
        accel_max = min(CarControllerParams.ACCEL_MAX, alpha_accel_max_limit)
        accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, accel_max)) if CC.longActive else 0.0
        cntr = (self.frame // 4) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(
          state, accel, cntr, CS.out.vEgo, CC.longActive, getattr(CS, "cruise_override", False)
        ))

    elif bridge_stock_long and CS.out.cruiseState.enabled:
      if not block_long_replacement and getattr(CS, "das_control", None) is not None:
        stock_counter = int(CS.das_control["DAS_controlCounter"])
        if stock_counter != self.das_control_counter_last:
          can_sends.append(self.tesla_can.create_longitudinal_bridge(CS.das_control))
          self.das_control_counter_last = stock_counter
      else:
        self.das_control_counter_last = None
    else:
      # Both bridge switches off: leave Tesla longitudinal CAN untouched.
      self.das_control_counter_last = None

    # TODO: HUD control
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_mixed
    new_actuators.accel = self.coop_steer.coop_apply_angle_sat_last  # debug
    new_actuators.curvature = float(self.coop_steer.debug_angle_desired_limited)  # debug
    new_actuators.torque = float(self.coop_steer.angle_override)  # debug

    self.frame += 1
    return new_actuators, can_sends
