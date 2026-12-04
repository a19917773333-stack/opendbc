import math

from opendbc.car import DT_CTRL
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CANBUS, CarControllerParams, TeslaFlags


def get_steer_ctrl_type(flags: int, ctrl_type: int) -> int:
  if flags & TeslaFlags.FSD_14:
    return {1: 2, 2: 1}.get(ctrl_type, ctrl_type)
  else:
    return ctrl_type


class TeslaCAN:
  def __init__(self, CP, packer):
    self.CP = CP
    self.packer = packer
    self.jerk = 0.0

  def create_steering_control(self, angle, enabled, control_type=None, haptic_request=0):
    # On FSD 14+, ANGLE_CONTROL behavior changed to allow user winddown while actuating.
    # with openpilot, after overriding w/ ANGLE_CONTROL the wheel snaps back to the original angle abruptly
    # so we now use LANE_KEEP_ASSIST to match stock FSD.
    # see carstate.py for more details
    # control_type is already in vehicle wire format when supplied by the stock
    # AP/FSD bridge. Otherwise use openpilot's ANGLE_CONTROL equivalent.
    steer_control_type = int(control_type) if enabled and control_type is not None else get_steer_ctrl_type(self.CP.flags, 1 if enabled else 0)
    values = {
      "DAS_steeringAngleRequest": -angle,
      "DAS_steeringHapticRequest": int(haptic_request),
      "DAS_steeringControlType": steer_control_type,
    }

    return self.packer.make_can_msg("DAS_steeringControl", CANBUS.party, values)

  def create_longitudinal_command(self, acc_state, accel, counter, v_ego, active, cruise_override):
    set_speed = min(max(v_ego + accel, 0) * CV.MS_TO_KPH, 400)

    # ramping max jerk fixes jerkiness after gas override when above max speed
    self.jerk = 0 if cruise_override else (self.jerk + CarControllerParams.JERK_RATE_UP * DT_CTRL * 4)

    values = {
      "DAS_setSpeed": set_speed,
      "DAS_accState": acc_state,
      "DAS_aebEvent": 0,
      "DAS_jerkMin": CarControllerParams.JERK_LIMIT_MIN,
      "DAS_jerkMax": min(self.jerk, CarControllerParams.JERK_LIMIT_MAX), # ramping max jerk is enough for some reason
      "DAS_accelMin": accel,
      "DAS_accelMax": max(accel, 0),
      "DAS_controlCounter": counter,
    }
    return self.packer.make_can_msg("DAS_control", CANBUS.party, values)

  def create_longitudinal_bridge(self, stock_control):
    # Preserve Tesla's complete 0x2B9 profile, including the stock counter.
    values = dict(stock_control)
    values.pop("DAS_controlChecksum", None)
    return self.packer.make_can_msg("DAS_control", CANBUS.party, values)

  def create_longitudinal_209_bridge(self, stock_control, accel_max_limit=None, jerk_limits=None):
    accel_fwd_t0 = float(stock_control["DAS_velocityProfile_accelFwd_t0"])
    if accel_max_limit is not None:
      accel_fwd_t0 = min(accel_fwd_t0, accel_max_limit)
    accel_fwd_t0 = math.floor(((accel_fwd_t0 + 0.216) / 0.012) + 1e-9) * 0.012 - 0.216
    jerk_t0t1 = float(stock_control["DAS_velocityProfile_jerkFwd_t0t1"])
    jerk_t1t2 = float(stock_control["DAS_velocityProfile_jerkFwd_t1t2"])
    if jerk_limits is not None:
      jerk_min, jerk_max = jerk_limits
      jerk_t0t1 = min(max(jerk_t0t1, jerk_min), jerk_max)
      jerk_t1t2 = min(max(jerk_t1t2, jerk_min), jerk_max)
    values = {
      "DAS_longControlCounter": int(stock_control["DAS_longControlCounter"]),
      "DAS_gearRequest": int(stock_control["DAS_gearRequest"]),
      "DAS_velocityProfile_accelFwd_t0": accel_fwd_t0,
      "DAS_velocityProfile_jerkFwd_t0t1": jerk_t0t1,
      "DAS_velocityProfile_futureTargetSpeedFwd": float(stock_control["DAS_velocityProfile_futureTargetSpeedFwd"]),
      "DAS_velocityProfile_jerkFwd_t1t2": jerk_t1t2,
      "DAS_velocityProfile_maxAllowedTargetErrorReg": float(stock_control["DAS_velocityProfile_maxAllowedTargetErrorReg"]),
      "DAS_velocityProfile_calcDelay": float(stock_control["DAS_velocityProfile_calcDelay"]),
      "DAS_longControlStack": 3,
    }
    return self.packer.make_can_msg("DAS_longControl", CANBUS.party, values)

  def create_steering_allowed(self):
    values = {
      "APS_eacAllow": 1,
    }

    return self.packer.make_can_msg("APS_eacMonitor", CANBUS.party, values)


def tesla_checksum(address: int, sig, d: bytearray) -> int:
  checksum = (address & 0xFF) + ((address >> 8) & 0xFF)
  checksum_byte = sig.start_bit // 8
  for i in range(len(d)):
    if i != checksum_byte:
      checksum += d[i]
  return checksum & 0xFF
