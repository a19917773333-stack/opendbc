import re
import unittest
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.structs import CarParams, CarParamsSP
from opendbc.car.tesla.carstate import CarState
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.fingerprints import FW_VERSIONS
from opendbc.car.tesla.radar_interface import RADAR_START_ADDR
from opendbc.car.tesla.values import CAR, CANBUS, DBC, TeslaFlags
from opendbc.sunnypilot.car.tesla.carstate_ext import CarStateExt

Ecu = CarParams.Ecu

class TestTeslaCarState(unittest.TestCase):
  @staticmethod
  def _make_car_state(candidate, flags=0):
    CP = CarParams(carFingerprint=candidate.value, flags=int(flags), steerRatio=12.0)
    CP_SP = CarParamsSP()
    cs = CarState(CP, CP_SP)
    return cs, cs.get_can_parsers(CP, CP_SP)

  @staticmethod
  def _update(cs, parsers, candidate, autopilot_state, steering_control_type=1, autosteer_enabled=0):
    parsers[Bus.ap_party].vl["DAS_settings"]
    parsers[Bus.ap_party].vl["DAS_status"]
    parsers[Bus.ap_party].vl["DAS_steeringControl"]
    counter = getattr(cs, "_test_can_counter", 0)
    cs._test_can_counter = (counter + 1) % 16
    packer = CANPacker(DBC[candidate][Bus.party])
    parsers[Bus.ap_party].update([(0, [
      packer.make_can_msg("DAS_settings", CANBUS.autopilot_party, {"DAS_autosteerEnabled": autosteer_enabled}),
      packer.make_can_msg("DAS_status", CANBUS.autopilot_party, {
        "DAS_autopilotState": autopilot_state,
        "DAS_autopilotHandsOnState": 2,
        "DAS_statusCounter": counter,
      }),
      packer.make_can_msg("DAS_steeringControl", CANBUS.autopilot_party, {
        "DAS_steeringControlType": steering_control_type,
        "DAS_steeringControlCounter": counter,
      }),
    ])])

    with patch.object(CarStateExt, "update", lambda *args: None):
      ret, _ = cs.update(parsers)
    return ret

  def test_idle_state_with_autosteer_enabled_is_not_invalid(self):
    for candidate in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y):
      for autopilot_state in (0, 1, 2):
        with self.subTest(candidate=candidate, autopilot_state=autopilot_state):
          cs, parsers = self._make_car_state(candidate)
          ret = self._update(cs, parsers, candidate, autopilot_state, steering_control_type=0, autosteer_enabled=1)
          self.assertFalse(ret.invalidLkasSetting)

  def test_active_stock_ap_session_suppresses_invalid_lkas(self):
    for candidate in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y):
      for autopilot_state in (3, 4, 5, 6):
        with self.subTest(candidate=candidate, autopilot_state=autopilot_state):
          cs, parsers = self._make_car_state(candidate)
          ret = self._update(cs, parsers, candidate, autopilot_state)
          self.assertFalse(ret.invalidLkasSetting)

  def test_exit_state_without_observed_session_keeps_protection(self):
    candidate = CAR.TESLA_MODEL_3
    cs, parsers = self._make_car_state(candidate)
    ret = self._update(cs, parsers, candidate, 8, steering_control_type=0)
    self.assertTrue(ret.invalidLkasSetting)

  def test_abort_tail_is_suppressed_until_oem_control_settles(self):
    candidate = CAR.TESLA_MODEL_3
    cs, parsers = self._make_car_state(candidate)
    self.assertFalse(self._update(cs, parsers, candidate, 6).invalidLkasSetting)
    self.assertFalse(self._update(cs, parsers, candidate, 8, steering_control_type=0).invalidLkasSetting)
    self.assertFalse(self._update(cs, parsers, candidate, 9, steering_control_type=0).invalidLkasSetting)
    for _ in range(5):
      self.assertFalse(self._update(cs, parsers, candidate, 1, steering_control_type=0).invalidLkasSetting)
    self.assertFalse(cs._stock_ap_lkas_session)
    self.assertTrue(self._update(cs, parsers, candidate, 8, steering_control_type=0).invalidLkasSetting)

  def test_stock_ap_fault_states_are_always_reported(self):
    candidate = CAR.TESLA_MODEL_3
    cs, parsers = self._make_car_state(candidate)
    self.assertFalse(self._update(cs, parsers, candidate, 6).invalidLkasSetting)
    self.assertTrue(self._update(cs, parsers, candidate, 14).invalidLkasSetting)
    self.assertFalse(self._update(cs, parsers, candidate, 6).invalidLkasSetting)
    self.assertTrue(self._update(cs, parsers, candidate, 15).invalidLkasSetting)

  def test_missing_das_settings_skips_invalid_lkas_check(self):
    candidate = CAR.TESLA_MODEL_3
    cs, parsers = self._make_car_state(candidate, TeslaFlags.MISSING_DAS_SETTINGS)
    ret = self._update(cs, parsers, candidate, 14, autosteer_enabled=1)
    self.assertFalse(ret.invalidLkasSetting)


# Fields prefixed unknown_* we observe structurally but don't know the meaning of.
# Only `platform` has evidence-backed semantic meaning (matches car_model in FW_VERSIONS).
#
# unknown_prefix is everything before the comma; we don't split it because we don't know what its
# parts mean, but observed shape is: <family>_<package>_<triplet> (<build>), e.g.
#   TeMYG4 _ Main     _ 0.0.0 (78)     or     TeM3 _ SP_XP002p2 _ 0.0.0 (23)
#   family   package    triplet build           family  package    triplet build
#
# After the comma, the version string decomposes into:
#   platform             : E/Y/X = car model (Model 3 / Y / X). The only field with known meaning.
#   variant_code         : differentiator WITHIN a platform — hardware/trim/calibration bits packed
#                          into <digit?><letters?><3-digit series>, e.g. '4HP015', '4003', 'L014',
#                          'PR003'. We don't fully know what the parts mean individually, but the
#                          whole string identifies a specific variant within the car model.
#   software_major/minor : numeric components after the first '.' — conventional release numbers.
#                          minor is optional (e.g. 'E4S014.27' has no minor).
#
# Suspected (not confirmed): for M3/MY, `TeM3_*` outer + no-leading-digit variant_code == HW3, and
# `TeMYG4_*` outer + leading-'4' variant_code == HW4 (the 'G4' in TeMYG4 likely denotes Gen 4).
#
# Example full parse of 'TeMYG4_Main_0.0.0 (78),E4HP015.05.0':
#   unknown_prefix='TeMYG4_Main_0.0.0 (78)'
#   platform=E  variant_code=4HP015  software_major=05  software_minor=0
FW_RE = re.compile(
  rb'^(?P<unknown_prefix>.+),' +
  rb'(?P<platform>[EYX])' +
  rb'(?P<variant_code>\d?[A-Z]*\d{3})' +
  rb'\.(?P<software_major>\d+)' +
  rb'(?:\.(?P<software_minor>\d+))?$'
)

PLATFORM_TO_CAR = {
  b'E': CAR.TESLA_MODEL_3,
  b'Y': CAR.TESLA_MODEL_Y,
  b'X': CAR.TESLA_MODEL_X,
}


class TestTeslaFingerprint(unittest.TestCase):
  def test_fw_platform_code(self):
    # Every EPS FW must parse and its platform letter must match the car it's filed under.
    for car_model, ecus in FW_VERSIONS.items():
      for fw in ecus.get((Ecu.eps, 0x730, None), []):
        m = FW_RE.match(fw)

        assert m is not None, f"Unparsable FW: {fw}"
        assert PLATFORM_TO_CAR[m['platform']] == car_model, f"Platform letter {m['platform']!r} != {car_model.value}: {fw}"

  def test_radar_detection(self):
    # Test radar availability detection for cars with radar DBC defined
    for radar in (True, False):
      fingerprint = gen_empty_fingerprint()
      if radar:
        fingerprint[1][RADAR_START_ADDR] = 8
      CP = CarInterface.get_params(CAR.TESLA_MODEL_3, fingerprint, [], False, False, False)
      assert CP.radarUnavailable != radar

  def test_no_radar_car(self):
    # Model X doesn't have radar DBC defined, should always be unavailable
    for radar in (True, False):
      fingerprint = gen_empty_fingerprint()
      if radar:
        fingerprint[1][RADAR_START_ADDR] = 8
      CP = CarInterface.get_params(CAR.TESLA_MODEL_X, fingerprint, [], False, False, False)
      assert CP.radarUnavailable  # Always unavailable since no radar DBC
