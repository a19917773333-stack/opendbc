import unittest
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.tesla.carcontroller import CarController
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CANBUS, CarControllerParams, DBC


class Actuators:
  def __init__(self, steer_angle=0.0, accel=0.0):
    self.steeringAngleDeg = steer_angle
    self.accel = accel

  def as_builder(self):
    return self


class FakeParams:
  def __init__(self, values=None):
    self.values = values or {}

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key, return_default=False):
    return self.values.get(key)

  def put_bool(self, key, value):
    self.values[key] = value


def make_cs(v_ego=20.0, cruise_enabled=True, stock_aeb=False,
            stock_counter=3, long_counter=2, autopark=False,
            steer_angle=10.0, control_type=2, haptic=1,
            jerk_t0t1=-1.0, jerk_t1t2=1.0, v_cruise=100.0,
            stock_accel=1.2, left_blinker=False, right_blinker=False):
  out = structs.CarState()
  out.vEgo = v_ego
  out.vEgoRaw = v_ego
  out.steeringAngleDeg = 0.0
  out.steeringRateDeg = 0.0
  out.steeringTorque = 0.0
  out.cruiseState.enabled = cruise_enabled
  out.stockAeb = stock_aeb
  out.leftBlinker = left_blinker
  out.rightBlinker = right_blinker
  out.vCruise = v_cruise

  return SimpleNamespace(
    out=out,
    vCruise=v_cruise,
    cruise_override=False,
    hands_on_level=0,
    autopark=autopark,
    summon=False,
    das_control={
      "DAS_controlCounter": stock_counter,
      "DAS_accelMax": 2.4,
      "DAS_accelMin": -1.0,
      "DAS_setSpeed": 80.0,
      "DAS_accState": 4,
      "DAS_aebEvent": 0,
      "DAS_jerkMin": -1.0,
      "DAS_jerkMax": 1.0,
    },
    das_long_control={
      "DAS_longControlCounter": long_counter,
      "DAS_gearRequest": 0,
      "DAS_velocityProfile_accelFwd_t0": stock_accel,
      "DAS_velocityProfile_jerkFwd_t0t1": jerk_t0t1,
      "DAS_velocityProfile_futureTargetSpeedFwd": 80.0,
      "DAS_velocityProfile_jerkFwd_t1t2": jerk_t1t2,
      "DAS_velocityProfile_maxAllowedTargetErrorReg": 0.0,
      "DAS_velocityProfile_calcDelay": 0.0,
      "DAS_longControlStack": 3,
    },
    das_steering_control={
      "DAS_steeringAngleRequest": steer_angle,
      "DAS_steeringControlType": control_type,
      "DAS_steeringHapticRequest": haptic,
    },
  )


def make_cc(steer_angle=0.0, accel=0.0, lat_active=False, long_active=False):
  return SimpleNamespace(
    enabled=lat_active,
    latActive=lat_active,
    actuators=Actuators(steer_angle, accel),
    cruiseControl=SimpleNamespace(cancel=False),
    longActive=long_active,
  )


def make_cc_sp(has_lead=False, d_rel=20.0):
  lead = SimpleNamespace(status=has_lead, dRel=d_rel)
  return SimpleNamespace(leadOne=lead)


class TestTeslaFsdBridge(unittest.TestCase):
  def setUp(self):
    self.CP = CarInterface.get_non_essential_params("TESLA_MODEL_Y")
    self.CP_SP = structs.CarParamsSP()
    self.dbc_names = {Bus.party: DBC[self.CP.carFingerprint][Bus.party]}
    with patch("opendbc.car.tesla.carcontroller.Params", None):
      self.cc = CarController(self.dbc_names, self.CP, self.CP_SP)

  def configure(self, **settings):
    defaults = {
      "TeslaFsdBridgeLat": False,
      "TeslaFsdLongChill": False,
      "AlphaLongitudinalEnabled": False,
      "TeslaKickAss": False,
      "TeslaCatchUp": False,
      "TeslaFsdJerkLimit": False,
      "TeslaFsdJerkMin": "-3.0",
      "TeslaFsdJerkMax": "3.0",
    }
    defaults.update(settings)
    self.cc._params = FakeParams(defaults)
    self.cc.settings = self.cc._read_settings()

  @staticmethod
  def send_for(sends, address):
    return next(send for send in sends if send[0] == address)

  @staticmethod
  def long_addresses(sends):
    return [send[0] for send in sends if send[0] in (0x209, 0x2B9)]

  def accel_209(self, sends):
    addr, dat, bus = self.send_for(sends, 0x209)
    parser = CANParser(self.dbc_names[Bus.party], [("DAS_longControl", 0)], CANBUS.party)
    parser.update((1, [(addr, dat, bus)]))
    return parser.vl["DAS_longControl"]["DAS_velocityProfile_accelFwd_t0"]

  def test_bridge_lat_negates_and_clamps_stock_angle(self):
    self.configure(TeslaFsdBridgeLat=True)
    cs = make_cs(steer_angle=365.35, control_type=1)
    actuators, sends = self.cc.update(make_cc(lat_active=True), SimpleNamespace(), cs, 0)

    self.assertTrue(self.cc.fsd_bridge_active)
    self.assertEqual(actuators.steeringAngleDeg, -359.0)
    self.assertEqual(self.send_for(sends, 0x488)[1][2] >> 5, 1)

  def test_bridge_lat_preserves_haptic_request(self):
    self.configure(TeslaFsdBridgeLat=True)
    cs = make_cs(steer_angle=12.0, control_type=2, haptic=1)
    _, sends = self.cc.update(make_cc(lat_active=False), SimpleNamespace(), cs, 0)

    addr, dat, bus = self.send_for(sends, 0x488)
    parser = CANParser(self.dbc_names[Bus.party], [("DAS_steeringControl", 0)], CANBUS.party)
    parser.update((1, [(addr, dat, bus)]))
    self.assertEqual(parser.vl["DAS_steeringControl"]["DAS_steeringControlType"], 2)
    self.assertEqual(parser.vl["DAS_steeringControl"]["DAS_steeringHapticRequest"], 1)

  def test_bridge_long_preserves_both_stock_streams_and_counters(self):
    self.configure(TeslaFsdLongChill=True)
    cs = make_cs(stock_counter=3, long_counter=2)
    _, first = self.cc.update(make_cc(), SimpleNamespace(), cs, 0)

    self.assertEqual(self.long_addresses(first), [0x209, 0x2B9])
    self.assertEqual(self.send_for(first, 0x2B9)[1][6] >> 5, 3)
    self.assertEqual(self.send_for(first, 0x209)[1][1] & 0x07, 2)

    _, second = self.cc.update(make_cc(), SimpleNamespace(), cs, 0)
    self.assertEqual(self.long_addresses(second), [])

  def test_alpha_long_wins_over_bridge_and_owns_2b9_counter(self):
    self.configure(TeslaFsdLongChill=True, AlphaLongitudinalEnabled=True)
    cs = make_cs(stock_counter=3, long_counter=2)
    _, sends = self.cc.update(make_cc(long_active=True), SimpleNamespace(), cs, 0)

    self.assertEqual(self.long_addresses(sends), [0x2B9])
    self.assertEqual(self.send_for(sends, 0x2B9)[1][6] >> 5, 0)

  def test_stock_mode_sends_no_longitudinal_replacement(self):
    self.configure()
    _, sends = self.cc.update(make_cc(), SimpleNamespace(), make_cs(), 0)
    self.assertEqual(self.long_addresses(sends), [])

  def test_autopark_stops_all_control_and_restores_bridges(self):
    self.configure(TeslaFsdBridgeLat=True, TeslaFsdLongChill=True)
    cs = make_cs(autopark=True)
    actuators, sends = self.cc.update(make_cc(lat_active=True, long_active=True), SimpleNamespace(), cs, 0)

    self.assertEqual(sends, [])
    self.assertFalse(self.cc.fsd_bridge_active)
    self.assertEqual(actuators.steeringAngleDeg, cs.out.steeringAngleDeg)

    cs.autopark = False
    sends = []
    for _ in range(2):
      _, restored_sends = self.cc.update(make_cc(lat_active=True, long_active=True), SimpleNamespace(), cs, 0)
      sends.extend(restored_sends)

    self.assertTrue(self.cc.fsd_bridge_active)
    self.assertIn(0x488, [send[0] for send in sends])
    self.assertEqual(self.long_addresses(sends), [0x209, 0x2B9])

  def test_209_jerk_limit_only_modifies_when_enabled(self):
    stock = make_cs(jerk_t0t1=-4.2, jerk_t1t2=3.72)

    self.configure(TeslaFsdLongChill=True)
    _, passthrough = self.cc.update(make_cc(), SimpleNamespace(), stock, 0)
    expected = self.cc.tesla_can.create_longitudinal_209_bridge(stock.das_long_control, jerk_limits=None)
    self.assertEqual(self.send_for(passthrough, 0x209), expected)

    with patch("opendbc.car.tesla.carcontroller.Params", None):
      self.cc = CarController(self.dbc_names, self.CP, self.CP_SP)
    self.configure(TeslaFsdLongChill=True, TeslaFsdJerkLimit=True,
                   TeslaFsdJerkMin="-3.0", TeslaFsdJerkMax="3.0")
    _, clamped = self.cc.update(make_cc(), SimpleNamespace(), stock, 0)
    addr, dat, bus = self.send_for(clamped, 0x209)
    parser = CANParser(self.dbc_names[Bus.party], [("DAS_longControl", 0)], CANBUS.party)
    parser.update((1, [(addr, dat, bus)]))
    self.assertAlmostEqual(parser.vl["DAS_longControl"]["DAS_velocityProfile_jerkFwd_t0t1"], -3.0)
    self.assertAlmostEqual(parser.vl["DAS_longControl"]["DAS_velocityProfile_jerkFwd_t1t2"], 3.0)

  def test_catch_up_off_preserves_existing_209_bridge(self):
    self.configure(TeslaFsdLongChill=True)
    stock = make_cs(v_ego=5.0 / 3.6, stock_accel=1.8)
    _, sends = self.cc.update(make_cc(long_active=True), make_cc_sp(True, 10.0), stock, 0)

    expected = self.cc.tesla_can.create_longitudinal_209_bridge(stock.das_long_control)
    self.assertEqual(self.send_for(sends, 0x209), expected)
    self.assertFalse(self.cc._follow_unlimit_active)

  def test_catch_up_releases_and_smoothly_restores_accel_cap(self):
    self.configure(TeslaFsdLongChill=True, TeslaCatchUp=True)
    stock = make_cs(v_ego=40.0 / 3.6, stock_accel=1.5)
    _, sends = self.cc.update(make_cc(long_active=True), make_cc_sp(True, 20.0), stock, 0)

    expected = self.cc.tesla_can.create_longitudinal_209_bridge(stock.das_long_control)
    self.assertEqual(self.send_for(sends, 0x209), expected)
    self.assertTrue(self.cc._follow_unlimit_active)

    stock.das_long_control["DAS_longControlCounter"] += 1
    _, sends = self.cc.update(make_cc(long_active=True), make_cc_sp(False), stock, 0)
    self.assertFalse(self.cc._follow_unlimit_active)
    self.assertLess(self.cc._accel_max_slew, CarControllerParams.ACCEL_MAX)
    self.assertLessEqual(self.accel_209(sends), CarControllerParams.ACCEL_MAX)

  def test_kick_ass_adds_012_without_exceeding_planned_accel(self):
    self.configure(TeslaFsdLongChill=True, TeslaKickAss=True)
    stock = make_cs(v_ego=80.0 / 3.6, v_cruise=100.0, stock_accel=0.0)
    _, sends = self.cc.update(make_cc(accel=1.0, long_active=True), make_cc_sp(False), stock, 0)

    self.assertAlmostEqual(self.accel_209(sends), 0.12, delta=0.02)

    with patch("opendbc.car.tesla.carcontroller.Params", None):
      self.cc = CarController(self.dbc_names, self.CP, self.CP_SP)
    self.configure(TeslaFsdLongChill=True, TeslaKickAss=True)
    stock = make_cs(v_ego=80.0 / 3.6, v_cruise=100.0, stock_accel=0.0)
    _, sends = self.cc.update(make_cc(accel=0.08, long_active=True), make_cc_sp(False), stock, 0)
    self.assertLessEqual(self.accel_209(sends), 0.08)

  def test_kick_ass_blocks_with_lead_or_turn_signal(self):
    self.configure(TeslaFsdLongChill=True, TeslaKickAss=True)
    stock = make_cs(v_ego=80.0 / 3.6, v_cruise=100.0, stock_accel=0.0)
    _, sends = self.cc.update(make_cc(accel=1.0, long_active=True), make_cc_sp(True), stock, 0)
    self.assertAlmostEqual(self.accel_209(sends), 0.0, delta=0.02)

    stock.das_long_control["DAS_longControlCounter"] += 1
    stock.out.leftBlinker = True
    _, sends = self.cc.update(make_cc(accel=1.0, long_active=True), make_cc_sp(False), stock, 0)
    self.assertAlmostEqual(self.accel_209(sends), 0.0, delta=0.02)

  def test_alpha_dynamic_curve_caps_low_speed_acceleration(self):
    self.configure(AlphaLongitudinalEnabled=True)
    cs = make_cs(v_ego=0.0)
    _, sends = self.cc.update(make_cc(accel=2.4, long_active=True), SimpleNamespace(), cs, 0)

    addr, dat, bus = self.send_for(sends, 0x2B9)
    parser = CANParser(self.dbc_names[Bus.party], [("DAS_control", 0)], CANBUS.party)
    parser.update((1, [(addr, dat, bus)]))
    accel = parser.vl["DAS_control"]["DAS_accelMax"]
    self.assertAlmostEqual(accel, self.cc.fsd_long_chill_accel_start, delta=0.05)
    self.assertLess(accel, CarControllerParams.ACCEL_MAX)

  def test_aeb_blocks_all_longitudinal_replacement(self):
    self.configure(TeslaFsdLongChill=True)
    cs = make_cs(stock_aeb=True)
    _, sends = self.cc.update(make_cc(), SimpleNamespace(), cs, 0)
    self.assertEqual(self.long_addresses(sends), [])


if __name__ == "__main__":
  unittest.main()
