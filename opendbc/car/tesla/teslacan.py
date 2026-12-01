import math

from opendbc.car import DT_CTRL
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CANBUS, CarControllerParams, TeslaFlags


SCCM_LEFT_STALK_MAGIC_BYTES = (0x9B, 0xE8, 0x2A, 0xD3, 0xD3, 0x83, 0x4C, 0x5E,
                               0x3F, 0x5E, 0xE2, 0x28, 0x3A, 0x13, 0xAF, 0xCE)
SCCM_LEFT_STALK_ADDRESS = 0x249
SCCM_TURN_IDLE = 0
SCCM_TURN_RIGHT = 2
SCCM_TURN_LEFT = 6


def _crc8_opensafety(data: bytes) -> int:
  crc = 0
  for value in data:
    crc ^= value
    for _ in range(8):
      crc = ((crc << 1) ^ 0x2F) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc


def create_sccm_left_stalk(turn_state: int, counter: int) -> CanData:
  """Build the observed 4-byte Model 3/Y left-stalk frame for a validation pulse."""
  if turn_state not in (SCCM_TURN_IDLE, SCCM_TURN_RIGHT, SCCM_TURN_LEFT):
    raise ValueError(f"unvalidated SCCM turn state: {turn_state}")
  if not 0 <= counter <= 15:
    raise ValueError(f"invalid SCCM counter: {counter}")

  data = bytearray(4)
  data[1] = counter
  data[2] = turn_state
  crc_payload = bytes((data[1] & 0xF0, data[2], data[3], 0))
  data[0] = _crc8_opensafety(crc_payload) ^ SCCM_LEFT_STALK_MAGIC_BYTES[counter]
  return CanData(SCCM_LEFT_STALK_ADDRESS, bytes(data), CANBUS.vehicle)


def get_steer_ctrl_type(flags: int, ctrl_type: int) -> int:
  # Returns the flipped signal value for DAS_steeringControlType on FSD 14
  if flags & TeslaFlags.FSD_14:
    return {1: 2, 2: 1}.get(ctrl_type, ctrl_type)
  else:
    return ctrl_type


class TeslaCAN:
  def __init__(self, CP, packer):
    self.CP = CP
    self.packer = packer
    self.jerk = 0.0

  def create_steering_control(self, angle, enabled, control_type=None, haptic_request=0, raw_control_type=False):
    # Cooperative steering uses LANE_KEEP_ASSIST so the EPS can accept the
    # driver's angle offset without the ANGLE_CONTROL snap-back behavior.
    # On FSD 14+, ANGLE_CONTROL behavior changed to allow user winddown while actuating.
    # with openpilot, after overriding w/ ANGLE_CONTROL the wheel snaps back to the original angle abruptly
    # so we now use LANE_KEEP_ASSIST to match stock FSD.
    # see carstate.py for more details
    # control_type is already in the vehicle wire format when supplied by the stock AP/FSD bridge.
    # Otherwise openpilot supplies its own control type and the FSD 14 mapping is applied.
    if enabled and control_type is not None:
      steer_control_type = int(control_type) if raw_control_type else get_steer_ctrl_type(self.CP.flags, control_type)
    else:
      steer_control_type = get_steer_ctrl_type(self.CP.flags, 1 if enabled else 0)
    values = {
      "DAS_steeringAngleRequest": -angle,
      "DAS_steeringHapticRequest": int(haptic_request),
      "DAS_steeringControlType": steer_control_type,
    }

    return self.packer.make_can_msg("DAS_steeringControl", CANBUS.party, values)

  def create_stock_lateral_handoff(self, steering_angle):
    values = {
      "DAS_steeringAngleRequest": -steering_angle,
      "DAS_steeringHapticRequest": 0,
      "DAS_steeringControlType": 3,  # Internal handoff marker; panda safety blocks this frame.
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

  def create_longitudinal_bridge(self, stock_control, accel_max_limit):
    values = dict(stock_control)
    values.pop("DAS_controlChecksum", None)
    if accel_max_limit is not None:
      accel_max = min(float(values["DAS_accelMax"]), accel_max_limit)
      values["DAS_accelMax"] = accel_max
      values["DAS_accelMin"] = min(float(values["DAS_accelMin"]), accel_max)
    return self.packer.make_can_msg("DAS_control", CANBUS.party, values)

  def create_longitudinal_209_bridge(self, stock_control, accel_max_limit, jerk_limits=None):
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

  def create_custom_acc_speed(self, stock_status2, target_kph):
    # Model 3/Y DAS_accSpeedLimit is 10 bits at 0.4 mph/bit.
    raw_acc_speed = round(float(target_kph) / 1.609344 / 0.4)
    dat = bytearray(stock_status2)
    if len(dat) != 8:
      raise ValueError("DAS_status2 must be 8 bytes")

    dat[0] = raw_acc_speed & 0xFF
    dat[1] = (dat[1] & 0xFC) | ((raw_acc_speed >> 8) & 0x03)

    class _ChecksumSignal:
      start_bit = 56

    dat[7] = tesla_checksum(0x389, _ChecksumSignal(), dat)
    return 0x389, bytes(dat), CANBUS.party

  def create_stock_longitudinal_handoff(self, das_control):
    values = {
      "DAS_setSpeed": das_control["DAS_setSpeed"],
      "DAS_accState": das_control["DAS_accState"],
      "DAS_aebEvent": 3,  # Internal handoff marker; panda safety blocks this frame.
      "DAS_jerkMin": das_control["DAS_jerkMin"],
      "DAS_jerkMax": das_control["DAS_jerkMax"],
      "DAS_accelMin": das_control["DAS_accelMin"],
      "DAS_accelMax": das_control["DAS_accelMax"],
      "DAS_controlCounter": das_control["DAS_controlCounter"],
    }
    return self.packer.make_can_msg("DAS_control", CANBUS.party, values)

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
