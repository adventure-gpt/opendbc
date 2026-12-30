#!/usr/bin/env python3
import itertools
import random
import unittest

from opendbc.car.hyundai.values import CarControllerParams, HyundaiSafetyFlags
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
import opendbc.safety.tests.hyundai_common as hyundai_common
from opendbc.safety.tests.hyundai_common import Buttons


class TestHyundaiSafety(hyundai_common.HyundaiButtonBase, common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):
  DBC = "hyundai_can_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hyundai

  TX_MSGS = [[0x340, 0], [0x4F1, 0], [0x485, 0]]
  STANDSTILL_THRESHOLD = 12  # 0.375 kph
  RELAY_MALFUNCTION_ADDRS = {0: (0x340, 0x485)}  # LKAS11
  FWD_BLACKLISTED_ADDRS = {2: [0x340, 0x485]}

  MAX_RATE_UP = 3
  MAX_RATE_DOWN = 7
  MAX_TORQUE_LOOKUP = [0], [384]
  MAX_RT_DELTA = 112
  DRIVER_TORQUE_ALLOWANCE = 50
  DRIVER_TORQUE_FACTOR = 2

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 89
  MAX_INVALID_STEERING_FRAMES = 2

  def _button_msg(self, buttons, main_button=0, bus=0):
    values = {"CF_Clu_CruiseSwState": buttons, "CF_Clu_CruiseSwMain": main_button}
    return self.packer.make_can_msg_safety("CLU11", bus, values)

  def _user_gas_msg(self, gas):
    values = {"CF_Ems_AclAct": gas}
    return self.packer.make_can_msg_safety("EMS16", 0, values)

  def _user_brake_msg(self, brake):
    values = {"DriverOverride": 2 if brake else random.choice((0, 1, 3))}
    return self.packer.make_can_msg_safety("TCS13", 0, values)

  def _speed_msg(self, speed):
    # safety doesn't scale, so undo the scaling. It only reads two wheels
    values = {"WHL_SPD_%s" % s: speed * 0.03125 for s in ("FL", "RR")}
    return self.packer.make_can_msg_safety("WHL_SPD11", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"ACCMode": enable}
    return self.packer.make_can_msg_safety("SCC12", self.SCC_BUS, values)

  def _torque_driver_msg(self, torque):
    values = {"CR_Mdps_StrColTq": torque}
    return self.packer.make_can_msg_safety("MDPS12", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"CR_Lkas_StrToqReq": torque, "CF_Lkas_ActToi": steer_req}
    return self.packer.make_can_msg_safety("LKAS11", 0, values)

  def test_other_gas_msgs_ignored(self):
    # E_EMS11 shares the gas RX slot, but is only parsed with the EV or hybrid gas flags
    if not (self.SAFETY_PARAM & (HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.HYBRID_GAS)):
      self.assertTrue(self._rx(self.packer.make_can_msg_safety("E_EMS11", 0, {"Accel_Pedal_Pos": 1, "CR_Vcu_AccPedDep_Pos": 1})))
      self.assertFalse(self.safety.get_gas_pressed_prev())
    if self.SAFETY_PARAM & (HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.HYBRID_GAS | HyundaiSafetyFlags.FCEV_GAS):
      self.assertTrue(self._rx(self.packer.make_can_msg_safety("EMS16", 0, {"CF_Ems_AclAct": 1})))
      self.assertFalse(self.safety.get_gas_pressed_prev())


class TestHyundaiSafetyAltLimits(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.ALT_LIMITS

  MAX_RATE_UP = 2
  MAX_RATE_DOWN = 3
  MAX_TORQUE_LOOKUP = [0], [270]

class TestHyundaiSafetyAltLimits2(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.ALT_LIMITS_2

  MAX_RATE_UP = 2
  MAX_RATE_DOWN = 3
  MAX_TORQUE_LOOKUP = [0], [170]

class TestHyundaiSafetyCameraSCC(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.CAMERA_SCC

  BUTTONS_TX_BUS = 2  # tx on 2, rx on 0
  SCC_BUS = 2  # rx on 2

class TestHyundaiSafetyFCEV(TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.FCEV_GAS

  def _user_gas_msg(self, gas):
    values = {"ACCELERATOR_PEDAL": gas}
    return self.packer.make_can_msg_safety("FCEV_ACCELERATOR", 0, values)


class TestHyundaiLegacySafety(TestHyundaiSafety):
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiLegacy

class TestHyundaiLegacySafetyEV(TestHyundaiSafety):
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiLegacy
  SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS

  def _user_gas_msg(self, gas):
    values = {"Accel_Pedal_Pos": gas}
    return self.packer.make_can_msg_safety("E_EMS11", 0, values)


class TestHyundaiLegacySafetyHEV(TestHyundaiSafety):
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiLegacy
  SAFETY_PARAM = HyundaiSafetyFlags.HYBRID_GAS

  def _user_gas_msg(self, gas):
    values = {"CR_Vcu_AccPedDep_Pos": gas}
    return self.packer.make_can_msg_safety("E_EMS11", 0, values)


class TestHyundaiLongitudinalSafety(hyundai_common.HyundaiLongitudinalBase, TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.LONG

  TX_MSGS = [[0x340, 0], [0x4F1, 0], [0x485, 0], [0x420, 0], [0x421, 0], [0x50A, 0], [0x389, 0], [0x4A2, 0], [0x38D, 0], [0x483, 0], [0x7D0, 0]]

  FWD_BLACKLISTED_ADDRS = {2: [0x340, 0x485, 0x421, 0x420, 0x50A, 0x389]}

  RELAY_MALFUNCTION_ADDRS = {0: (0x340, 0x485, 0x421, 0x420, 0x50A, 0x389)}  # LKAS11, LFAHDA_MFC, SCC12, SCC11, SCC13, SCC14

  DISABLED_ECU_UDS_MSG = (0x7D0, 0)

  def test_button_sends(self):
    # buttons aren't restricted with openpilot longitudinal
    for btn in range(8):
      self.assertTrue(self._tx(self._button_msg(btn)))

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, aeb_stop_req=False, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
      "AEB_CmdAct": int(aeb_req),
      "AEB_StopReq": int(aeb_stop_req),
      "CR_VSM_DecCmd": aeb_decel,
    }
    return self.packer.make_can_msg_safety("SCC12", self.SCC_BUS, values)

  def _fca11_msg(self, idx=0, vsm_aeb_req=False, fca_aeb_req=False, aeb_decel=0):
    values = {
      "CR_FCA_Alive": idx % 0xF,
      "FCA_Status": 2,
      "CR_VSM_DecCmd": aeb_decel,
      "CF_VSM_DecCmdAct": int(vsm_aeb_req),
      "FCA_CmdAct": int(fca_aeb_req),
    }
    return self.packer.make_can_msg_safety("FCA11", 0, values)

  def test_no_aeb_fca11(self):
    self.assertTrue(self._tx(self._fca11_msg()))
    self.assertFalse(self._tx(self._fca11_msg(vsm_aeb_req=True)))
    self.assertFalse(self._tx(self._fca11_msg(fca_aeb_req=True)))
    self.assertFalse(self._tx(self._fca11_msg(aeb_decel=1.0)))

  def test_no_aeb_scc12(self):
    self.assertTrue(self._tx(self._accel_msg(0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_req=True)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_decel=1.0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_stop_req=True)))

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))


class TestHyundaiLongitudinalSafetyStrongBraking(TestHyundaiLongitudinalSafety):
  """WhiskersPilot: a lower limit for braking, and nothing else changes"""
  SAFETY_PARAM = HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.STRONG_BRAKING
  MIN_ACCEL = CarControllerParams.ACCEL_MIN_STRONG

  def test_strong_braking_limit(self):
    for strong in (False, True):
      self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, HyundaiSafetyFlags.LONG | (HyundaiSafetyFlags.STRONG_BRAKING if strong else 0))
      self.safety.init_tests()
      for controls_allowed in (False, True):
        self.safety.set_controls_allowed(controls_allowed)
        for accel in (-3.5, -3.51, -6.0, -6.01, -10.0):
          should_tx = controls_allowed and accel >= (-6.0 if strong else -3.5)
          self.assertEqual(should_tx, self._tx(self._accel_msg(accel)), (strong, controls_allowed, accel))
          # each of the two accel signals is held to it
          self.assertEqual(should_tx, self._tx(self._accel_msg(accel, accel_value=0)))
          self.assertEqual(should_tx, self._tx(self._accel_msg(0, accel_value=accel)))

  def test_driver_gas_stops_strong_braking(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(-6.0)))
    self._rx(self._user_gas_msg(1))
    self.assertFalse(self._tx(self._accel_msg(-6.0)))
    self.assertTrue(self._tx(self._accel_msg(0)))

  def test_needs_longitudinal(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, HyundaiSafetyFlags.STRONG_BRAKING | HyundaiSafetyFlags.RADAR_INTERCEPTOR)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    for accel in (-6.0, -3.5, 0):
      self.assertFalse(self._tx(self._accel_msg(accel)))


class TestHyundaiSafetyLowSpeedTorque(TestHyundaiSafety, common.VehicleSpeedSafetyTest):
  """WhiskersPilot: up to 409 below 33.5 mph, the usual 384 from 40 mph on, and nothing else changes"""
  SAFETY_PARAM = HyundaiSafetyFlags.LOW_SPEED_TORQUE
  STANDSTILL_THRESHOLD = 12 / 32 / 3.6  # m/s here

  MAX_TORQUE_LOOKUP = CarControllerParams.STEER_MAX_LOW_SPEED
  DYNAMIC_MAX_TORQUE = True

  def _speed_msg(self, speed):
    return self.packer.make_can_msg_safety("WHL_SPD11", 0, {"WHL_SPD_%s" % s: speed * 3.6 for s in ("FL", "RR")})

  def test_limits(self):
    self.safety.set_controls_allowed(True)
    for speed, limit in ((0, 409), (10, 409), (15, 409), (16, 409), (17.5, 397), (19, 385), (25, 385), (40, 385)):  # with the usual tolerance: 1 m/s and 1 unit
      self._reset_speed_measurement(speed)
      for torque in (limit, -limit, limit + 1, -limit - 1):
        self._set_prev_torque(torque)
        self.assertEqual(abs(torque) <= limit, self._tx(self._torque_cmd_msg(torque)), (speed, torque))

  def test_one_fast_sample_is_not_enough(self):
    # the slowest of the last samples counts, so the limit goes down only when all of them are faster, and up with the first slower one
    self.safety.set_controls_allowed(True)
    self._reset_speed_measurement(25)
    self._set_prev_torque(409)
    self.assertFalse(self._tx(self._torque_cmd_msg(409)))
    self._rx(self._speed_msg(10))
    self._set_prev_torque(409)
    self.assertTrue(self._tx(self._torque_cmd_msg(409)))

  def test_not_with_the_lower_limits(self):
    for flag, limit in ((HyundaiSafetyFlags.ALT_LIMITS, 270), (HyundaiSafetyFlags.ALT_LIMITS_2, 170), (0, 409)):
      self.safety.set_safety_hooks(self.SAFETY_MODEL, HyundaiSafetyFlags.LOW_SPEED_TORQUE | flag)
      self.safety.init_tests()
      self.safety.set_controls_allowed(True)
      self._reset_speed_measurement(5)
      for torque in (limit, limit + 1):
        self._set_prev_torque(torque)
        self.assertEqual(torque == limit, self._tx(self._torque_cmd_msg(torque)), (flag, torque))


class TestHyundaiSafetySteeringLotTest(TestHyundaiSafetyLowSpeedTorque):
  """WhiskersPilot: up to 512 below 20 mph, the usual 384 from 30 mph on, for one session on an empty lot, and nothing else changes"""
  SAFETY_PARAM = HyundaiSafetyFlags.STEERING_LOT_TEST

  MAX_TORQUE_LOOKUP = CarControllerParams.STEER_MAX_LOT_TEST

  def test_limits(self):
    self.safety.set_controls_allowed(True)
    for speed, limit in ((0, 512), (5, 512), (8.8, 512), (11.15, 449), (13.5, 385), (25, 385), (40, 385)):  # 11.15 m/s is halfway
      self._reset_speed_measurement(speed)
      for torque in (limit, -limit, limit + 1, -limit - 1):
        self._set_prev_torque(torque)
        self.assertEqual(abs(torque) <= limit, self._tx(self._torque_cmd_msg(torque)), (speed, torque))

  def test_not_with_the_lower_limits(self):
    flag = HyundaiSafetyFlags.STEERING_LOT_TEST
    for param, limit in ((flag, 512), (flag | HyundaiSafetyFlags.LOW_SPEED_TORQUE, 512), (flag | HyundaiSafetyFlags.ALT_LIMITS, 270),
                         (flag | HyundaiSafetyFlags.ALT_LIMITS_2, 170), (0, 384), (HyundaiSafetyFlags.LOW_SPEED_TORQUE, 409),
                         (HyundaiSafetyFlags.LOW_SPEED_TORQUE_RATE, 384), (32768, 384), (0xFFFF & ~flag & ~HyundaiSafetyFlags.ALT_LIMITS &
                          ~HyundaiSafetyFlags.ALT_LIMITS_2, 409)):  # no other bit allows it
      self.safety.set_safety_hooks(self.SAFETY_MODEL, param)
      self.safety.init_tests()
      self.safety.set_controls_allowed(True)
      self._reset_speed_measurement(5)
      for torque in (limit, limit + 1):
        self._set_prev_torque(torque)
        self.assertEqual(torque == limit, self._tx(self._torque_cmd_msg(torque)), (param, torque))


class TestHyundaiSafetyLowSpeedTorqueRate(TestHyundaiSafety):
  """WhiskersPilot: up to 4 more per message instead of 3 below 16 m/s, and nothing else changes"""
  SAFETY_PARAM = HyundaiSafetyFlags.LOW_SPEED_TORQUE_RATE

  MAX_RATE_UP = CarControllerParams.STEER_DELTA_UP_LOW_SPEED
  MAX_RT_DELTA = 150

  def _set_speed(self, speed, samples=common.MAX_SAMPLE_VALS):
    for _ in range(samples):
      self._rx(self.packer.make_can_msg_safety("WHL_SPD11", 0, {"WHL_SPD_%s" % s: speed * 3.6 for s in ("FL", "RR")}))

  def _rises(self, step) -> bool:
    self._set_prev_torque(100)
    return self._tx(self._torque_cmd_msg(100 + step))

  def test_rate_by_speed(self):
    self.safety.set_controls_allowed(True)
    for speed, rate in ((0, 4), (10, 4), (15.9, 4), (16.1, 3), (30, 3), (15, 4)):
      self._set_speed(speed)
      for step in (rate, rate + 1):
        self.assertEqual(step == rate, self._rises(step), (speed, step))

  def test_all_samples_have_to_be_fast(self):
    self.safety.set_controls_allowed(True)
    self._set_speed(25)
    self.assertFalse(self._rises(4))
    self._set_speed(10, samples=1)
    self.assertTrue(self._rises(4))

  def test_check_over_time_by_speed(self):
    for speed, limit in ((5, 150), (25, 112)):
      self._set_speed(speed)
      for torque in (limit, limit + 1):
        self.safety.init_tests()
        self._set_speed(speed)
        self.safety.set_controls_allowed(True)
        self.safety.set_desired_torque_last(torque)
        self.safety.set_rt_torque_last(0)
        self.assertEqual(torque == limit, self._tx(self._torque_cmd_msg(torque)), (speed, torque))

  def test_usual_without_the_flag_or_with_lower_limits(self):
    for flag, rate in ((0, 3), (HyundaiSafetyFlags.LOW_SPEED_TORQUE, 3), (HyundaiSafetyFlags.LOW_SPEED_TORQUE_RATE | HyundaiSafetyFlags.ALT_LIMITS, 2),
                       (HyundaiSafetyFlags.LOW_SPEED_TORQUE_RATE | HyundaiSafetyFlags.ALT_LIMITS_2, 2)):
      self.safety.set_safety_hooks(self.SAFETY_MODEL, flag)
      self.safety.init_tests()
      self.safety.set_controls_allowed(True)
      self._set_speed(5)
      for step in (rate, rate + 1):
        self.assertEqual(step == rate, self._rises(step), (flag, step))


class TestHyundaiLongitudinalSafetyLowSpeedTorque(TestHyundaiLongitudinalSafety):
  """WhiskersPilot: as on the 2020 Sonata, next to openpilot longitudinal and stronger braking"""
  SAFETY_PARAM = HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.STRONG_BRAKING | HyundaiSafetyFlags.LOW_SPEED_TORQUE
  MIN_ACCEL = CarControllerParams.ACCEL_MIN_STRONG
  STANDSTILL_THRESHOLD = TestHyundaiSafetyLowSpeedTorque.STANDSTILL_THRESHOLD
  MAX_TORQUE_LOOKUP = CarControllerParams.STEER_MAX_LOW_SPEED
  DYNAMIC_MAX_TORQUE = True
  _speed_msg = TestHyundaiSafetyLowSpeedTorque._speed_msg


class TestHyundaiLongitudinalSafetyLowSpeedTorqueRate(TestHyundaiLongitudinalSafety):
  """WhiskersPilot: the same with WhiskersPilot's own gas and brake"""
  SAFETY_PARAM = HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.LOW_SPEED_TORQUE_RATE

  MAX_RATE_UP = CarControllerParams.STEER_DELTA_UP_LOW_SPEED
  MAX_RT_DELTA = 150


class TestHyundaiLongitudinalSafetySteeringLotTest(TestHyundaiLongitudinalSafety):
  """WhiskersPilot: as the lot test runs, with every other setting of the 2020 Sonata"""
  SAFETY_PARAM = HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.STRONG_BRAKING | HyundaiSafetyFlags.LOW_SPEED_TORQUE | \
                 HyundaiSafetyFlags.LOW_SPEED_TORQUE_RATE | HyundaiSafetyFlags.STEERING_LOT_TEST

  MIN_ACCEL = CarControllerParams.ACCEL_MIN_STRONG
  STANDSTILL_THRESHOLD = TestHyundaiSafetyLowSpeedTorque.STANDSTILL_THRESHOLD
  MAX_TORQUE_LOOKUP = CarControllerParams.STEER_MAX_LOT_TEST
  DYNAMIC_MAX_TORQUE = True
  MAX_RATE_UP = CarControllerParams.STEER_DELTA_UP_LOW_SPEED
  MAX_RT_DELTA = 150
  _speed_msg = TestHyundaiSafetyLowSpeedTorque._speed_msg


class TestHyundaiSafetySetSpeedButtons(TestHyundaiSafety):
  """WhiskersPilot: the car's own cruise, and openpilot may also press "set speed down" while it is engaged"""
  SAFETY_PARAM = HyundaiSafetyFlags.SET_SPEED_BUTTONS

  def test_button_sends(self):
    for controls_allowed, cruise in itertools.product((False, True), repeat=2):
      self._rx(self._pcm_status_msg(cruise))
      self.safety.set_controls_allowed(controls_allowed)
      self.assertEqual(controls_allowed, self._tx(self._button_msg(Buttons.RESUME)))
      self.assertEqual(controls_allowed and cruise, self._tx(self._button_msg(Buttons.SET)), (controls_allowed, cruise))
      self.assertEqual(cruise, self._tx(self._button_msg(Buttons.CANCEL)))
      self.assertFalse(self._tx(self._button_msg(Buttons.NONE)))
      self.assertFalse(self._tx(self._button_msg(Buttons.SET, main_button=1)))
      for button in (0, 3, 5, 6, 7):
        self.assertFalse(self._tx(self._button_msg(button)))

  def test_off_without_the_flag(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 0)
    self.safety.init_tests()
    self._rx(self._pcm_status_msg(True))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._button_msg(Buttons.SET)))

  def test_needs_stock_longitudinal(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, HyundaiSafetyFlags.SET_SPEED_BUTTONS | HyundaiSafetyFlags.LONG)
    self.safety.init_tests()
    self.assertFalse(self.safety.safety_a.setup.hyundai_set_speed_buttons)


class TestHyundaiLongitudinalSafetyRadarInterceptor(TestHyundaiLongitudinalSafety):
  """WhiskersPilot: the radar keeps running and does AEB. openpilot can send neither AEB messages nor anything to the radar"""
  SAFETY_PARAM = HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.RADAR_INTERCEPTOR

  TX_MSGS = [[0x340, 0], [0x4F1, 0], [0x485, 0], [0x420, 0], [0x421, 0], [0x50A, 0], [0x389, 0]]

  def test_no_aeb_fca11(self):
    for msg in (self._fca11_msg(), self._fca11_msg(vsm_aeb_req=True), self._fca11_msg(fca_aeb_req=True), self._fca11_msg(aeb_decel=1.0)):
      self.assertFalse(self._tx(msg))

  def test_radar_aeb_passes_while_openpilot_drives(self):
    self.safety.set_controls_allowed(True)
    self._rx(self._fca11_msg(vsm_aeb_req=True, fca_aeb_req=True, aeb_decel=0.9))
    self.assertFalse(self.safety.get_relay_malfunction())
    self.assertTrue(self._tx(self._accel_msg(-1.0)))

  def test_radar_scc_stops_openpilot(self):
    # when the interceptor lets the radar's SCC messages through, only one of the two may go on
    self.safety.set_controls_allowed(True)
    self._rx(self._accel_msg(-1.0))
    self.assertTrue(self.safety.get_relay_malfunction())
    self.assertFalse(self._tx(self._accel_msg(-1.0)))

  def test_tester_present_allowed(self, ecu_disable: bool = True):
    super().test_tester_present_allowed(ecu_disable=False)


class TestHyundaiLongitudinalSafetyCameraSCC(hyundai_common.HyundaiLongitudinalBase, TestHyundaiSafety):
  SAFETY_PARAM = HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CAMERA_SCC

  TX_MSGS = [[0x340, 0], [0x4F1, 2], [0x485, 0], [0x420, 0], [0x421, 0], [0x50A, 0], [0x389, 0], [0x4A2, 0]]

  FWD_BLACKLISTED_ADDRS = {2: [0x340, 0x485, 0x420, 0x421, 0x50A, 0x389]}
  RELAY_MALFUNCTION_ADDRS = {0: (0x340, 0x485, 0x421, 0x420, 0x50A, 0x389)}  # LKAS11, LFAHDA_MFC, SCC12, SCC11, SCC13, SCC14

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, aeb_stop_req=False, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
      "AEB_CmdAct": int(aeb_req),
      "AEB_StopReq": int(aeb_stop_req),
      "CR_VSM_DecCmd": aeb_decel,
    }
    return self.packer.make_can_msg_safety("SCC12", self.SCC_BUS, values)

  def test_no_aeb_scc12(self):
    self.assertTrue(self._tx(self._accel_msg(0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_req=True)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_decel=1.0)))
    self.assertFalse(self._tx(self._accel_msg(0, aeb_stop_req=True)))

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))

  def test_tester_present_allowed(self):
    pass


class TestHyundaiSafetyFCEVLong(TestHyundaiLongitudinalSafety, TestHyundaiSafetyFCEV):
  SAFETY_PARAM = HyundaiSafetyFlags.FCEV_GAS | HyundaiSafetyFlags.LONG


if __name__ == "__main__":
  unittest.main()
