#!/usr/bin/env python3
import itertools
import math
import random
import unittest

from opendbc.car.hyundai.values import SPAS_CAPS, CarControllerParams, HyundaiSafetyFlags
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
import opendbc.safety.tests.hyundai_common as hyundai_common
from opendbc.safety.tests.libsafety import libsafety_py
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


class TestHyundaiLongitudinalSafetySteerAfterBraking(TestHyundaiLongitudinalSafety):
  """WhiskersPilot: the brake ends the speed control, steering comes back once the brake is let go"""
  SAFETY_PARAM = HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.STEER_AFTER_BRAKING

  def _engage(self):
    self._rx(self._user_brake_msg(False))
    self._rx(self._button_msg(Buttons.SET))
    self._rx(self._button_msg(Buttons.NONE))
    self.assertTrue(self.safety.get_controls_allowed())

  def _brake(self, pressed: bool, moving: bool = True):
    self._rx(self._speed_msg(100 if moving else 0))
    self._rx(self._user_brake_msg(pressed))

  def _steers(self) -> bool:
    self.safety.set_desired_torque_last(0)
    self.safety.set_rt_torque_last(0)
    return self._tx(self._torque_cmd_msg(self.MAX_RATE_UP))

  def test_brake_ends_the_speed_control_only(self):
    for moving in (False, True):
      self.safety.init_tests()
      self._engage()
      self._brake(True, moving)
      self.assertFalse(self.safety.get_controls_allowed())
      self.assertFalse(self._steers(), "steering pauses while braking")
      self.assertFalse(self._tx(self._accel_msg(-1.0)))
      for _ in range(5):
        self._brake(True, moving)
      self._brake(False, moving)
      self.assertFalse(self.safety.get_controls_allowed())
      self.assertFalse(self._tx(self._accel_msg(-1.0)), "the speed control stays off")
      self.assertFalse(self._tx(self._accel_msg(1.0)))
      self.assertTrue(self._steers(), "steering is back")

  def test_set_resumes_the_speed_control(self):
    self._engage()
    self._brake(True)
    self._brake(False)
    self._engage()
    self.assertTrue(self._tx(self._accel_msg(1.0)))
    self.assertFalse(self.safety.safety_a.state.lateral_only)

  def test_set_while_standing_on_the_brake(self):
    # as without the option: Set at a stop with the foot on the brake, and the speed control may start when it is let go
    self._engage()
    self._brake(True, moving=False)
    self._rx(self._button_msg(Buttons.SET))
    self._rx(self._button_msg(Buttons.NONE))
    self._brake(True, moving=False)
    self.assertTrue(self.safety.get_controls_allowed())
    self._brake(False, moving=False)
    self.assertTrue(self.safety.get_controls_allowed())
    # but not if the car rolls with the brake on
    self._brake(True, moving=False)
    self._rx(self._button_msg(Buttons.SET))
    self._rx(self._button_msg(Buttons.NONE))
    self._brake(True, moving=True)
    self._brake(False)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self._steers())

  def test_torque_limits_while_only_steering(self):
    self._engage()
    self._brake(True)
    self._brake(False)
    self.safety.set_desired_torque_last(0)
    self.safety.set_rt_torque_last(0)
    self.assertFalse(self._tx(self._torque_cmd_msg(self.MAX_RATE_UP + 1)))
    max_torque = self.MAX_TORQUE_LOOKUP[1][0]
    self._set_prev_torque(max_torque)
    self.assertFalse(self._tx(self._torque_cmd_msg(max_torque + 1)))

  def test_brake_without_engagement_allows_nothing(self):
    self._brake(True)
    self._brake(False)
    self.assertFalse(self._steers())

  def test_main_button_while_engaged(self):
    # as without the option: the main button only matters once it is steering only
    self._engage()
    self._rx(self._button_msg(Buttons.NONE, main_button=1))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_ended_by_cancel_and_main(self):
    for button in ({"buttons": Buttons.CANCEL}, {"buttons": Buttons.NONE, "main_button": 1}):
      for while_braking in (False, True):
        self.safety.init_tests()
        self._engage()
        self._brake(True)
        if not while_braking:
          self._brake(False)
        self._rx(self._button_msg(**button))
        self._brake(while_braking)
        self._brake(False)
        self.assertFalse(self._steers(), (button, while_braking))

  def test_ended_by_heartbeat(self):
    self._engage()
    self._brake(True)
    self._brake(False)
    self.safety.safety_heartbeat(True)
    for _ in range(10):
      self.safety.safety_heartbeat_check()
    self.assertTrue(self._steers())
    self.safety.safety_heartbeat(False)
    for _ in range(3):
      self.safety.safety_heartbeat_check()
    self.assertFalse(self._steers())

  def test_ended_by_lost_messages(self):
    self._engage()
    self._brake(True)
    self._brake(False)
    self.safety.set_timer(int(5e6))
    self.safety.safety_tick()
    self.assertFalse(self._steers())

  def test_new_safety_mode_forgets_it(self):
    self._engage()
    self._brake(True)
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, self.SAFETY_PARAM)
    self.safety.init_tests()
    self._brake(False)
    self.assertFalse(self._steers())

  def test_off_without_the_flag_and_with_the_cars_cruise(self):
    for param in (HyundaiSafetyFlags.LONG, HyundaiSafetyFlags.STEER_AFTER_BRAKING):
      self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, param)
      self.safety.init_tests()
      self.assertFalse(self.safety.safety_a.state.lateral_after_braking_option, param)
      self.safety.set_controls_allowed(True)
      self._brake(True)
      self._brake(False)
      self.assertFalse(self._steers())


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


class TestHyundaiLongitudinalSafetySpasTest(TestHyundaiLongitudinalSafety):
  """WhiskersPilot, test version only: SPAS11 on a parked car with a foot on the brake"""
  # the bits the 2020 Sonata uses
  SAFETY_PARAM = HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.SPAS_TEST
  TX_MSGS = TestHyundaiLongitudinalSafety.TX_MSGS + [[0x390, 0], [0x366, 0], [0x386, 0]]

  def _spas(self, state=2, angle=-6.0, bus=0):
    raw = round(angle * 10) & 0xffff
    return libsafety_py.make_CANPacket(0x390, bus, bytes([state, raw & 0xff, raw >> 8, 0x10, 0, 0, 0]))

  def _raw(self, addr, dat):
    return self._rx(libsafety_py.make_CANPacket(addr, 0, dat))

  def _wheel(self, angle, times=6):
    raw = round(angle * 10) & 0xffff
    for _ in range(times):
      self._raw(0x2B0, bytes([raw & 0xff, raw >> 8, 0, 7, 0, 0]))

  def _gear(self, gear):
    self._raw(0x367, bytes([0, 0, 0, 0, 0x80 | gear, 0, 0, 0]))

  def _eps(self, state):
    self._raw(0x381, bytes([(state & 1) << 7, 0x30 | (state >> 1), 0x40, 0, 0, 0, 0, 5]))

  def _park(self, eps=1):
    self._gear(0)
    self._wheel(-6.0)
    self._eps(eps)
    self._rx(self._speed_msg(0))
    self._rx(self._user_brake_msg(True))
    self.safety.set_controls_allowed(False)

  def test_spas_parked(self):
    self.assertFalse(self._tx(self._spas(5)))  # nothing received yet
    self._park(5)
    self.assertTrue(self._tx(self._spas(5)))
    for bus in (1, 2):
      self.assertFalse(self._tx(self._spas(5, bus=bus)))

  def test_spas_with_recorded_messages(self):
    self._rx(self._speed_msg(0))
    self._rx(self._user_brake_msg(True))
    self._raw(0x367, bytes.fromhex("0000000080000000"))  # Sonata, 2026-12-30, in Park, the wheel at -6.0
    self._raw(0x381, bytes([0x80, 0x32, 0x40, 0, 0, 0, 0, 5]))
    self.assertFalse(self._tx(self._spas(5)))
    for dat in ("c4ff00072d40", "c4ff00071e2d", "c4ff00070ffd") * 2:
      self._raw(0x2B0, bytes.fromhex(dat))
    self.assertTrue(self._tx(self._spas(5)))
    self.assertFalse(self._tx(self._spas(5, angle=0.0)))

  def test_spas_needs_all_of_it(self):
    def moving():
      for _ in range(6):
        self._rx(self._speed_msg(self.STANDSTILL_THRESHOLD + 1))
    for breaks in (lambda: self._gear(5), lambda: self._gear(7), moving, lambda: self._rx(self._user_brake_msg(False)),
                   lambda: self._hand(201), lambda: self._hand(-201)):
      self._hand(0)
      self._park(5)
      self.assertTrue(self._tx(self._spas(5)))
      breaks()
      self.assertFalse(self._tx(self._spas(5)))

  def test_spas_lateral_only(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, self.SAFETY_PARAM | HyundaiSafetyFlags.STEER_AFTER_BRAKING)
    self.safety.init_tests()
    self._park(5)
    self._rx(self._user_brake_msg(False))
    self._rx(self._button_msg(Buttons.SET))
    self._rx(self._button_msg(Buttons.NONE))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.safety_a.state.lateral_only)
    self.assertFalse(self._tx(self._spas(5)))

  def test_spas_stale_messages(self):
    for refresh in (lambda: self._gear(0), lambda: self._wheel(-6.0)):  # only one of the two goes on
      self._park(5)
      self.safety.set_timer(0)
      self._park(5)
      self.safety.set_timer(150000)
      self.assertTrue(self._tx(self._spas(5)))
      self.safety.set_timer(250000)
      refresh()
      self.assertFalse(self._tx(self._spas(5)))
      self.safety.set_timer(0)

  def test_spas_car_messages_missing(self):
    self._park(5)
    self.safety.set_timer(3000000)
    self.safety.safety_tick()
    self._gear(0)
    self._wheel(-6.0)
    self.assertFalse(self._tx(self._spas(5)))
    self.safety.set_timer(0)

  def _drive(self, speed, eps=5, angle=0.0):
    """speed: m/s, controls allowed"""
    self._gear(5)
    self._wheel(angle)
    self._eps(eps)
    for _ in range(6):
      self._mps(speed)
      self._rx(self._torque_driver_msg(0))
    self._rx(self._user_brake_msg(False))
    self.safety.set_controls_allowed(True)

  def _mps(self, speed):
    self._rx(self.packer.make_can_msg_safety("WHL_SPD11", 0, {f"WHL_SPD_{s}": speed * 3.6 for s in ("FL", "RR")}))

  def _later(self, us=1000000):
    self.now = getattr(self, "now", 0) + us
    self.safety.set_timer(self.now)

  def _caps(self, cap):
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, self.SAFETY_PARAM | SPAS_CAPS[cap])
    self.safety.init_tests()

  def test_spas_parked_angle(self):
    for wheel in (-400.0, -6.0, 0.0, 90.0):
      for error in (-300.0, -10.0, -2.6, -2.5, 0.0, 2.5, 2.6, 10.0, 300.0):
        self.safety.init_tests()
        self._later()
        self._park(5)
        self._wheel(wheel)
        self.assertEqual(abs(error) <= 2.5, self._tx(self._spas(5, wheel + error)), (wheel, error))
    self.safety.init_tests()
    self._later()
    self._park(5)
    self._wheel(0.0)
    for i in range(181):
      self._wheel(max(0.0, 2.5 * i - 5))
      self.assertTrue(self._tx(self._spas(5, 2.5 * i)), i)
    self.assertFalse(self._tx(self._spas(5, 450.1)))

  def test_spas_cancel_always(self):
    for change in (lambda: None, lambda: self.safety.set_controls_allowed(False), lambda: self._rx(self._user_brake_msg(True)), lambda: self._later(5000000),
                   lambda: self._hand(1000), lambda: self._eps(8)):
      for speed in (0, 5, 40):
        self._later()
        self._drive(speed)
        change()
        for angle in (-500.0, 0.0, 300.0):
          self.assertTrue(self._tx(self._spas(7, angle)))

  def _hand(self, torque, times=6):
    for _ in range(times):
      self._rx(self._torque_driver_msg(torque))

  def test_spas_driving(self):
    self._caps(90)
    for speed in (1.0, 5.0, 12.0, 20.0, 30.0):
      for state in (3, 4, 5):
        self._later()
        self._drive(speed)
        self.assertTrue(self._tx(self._spas(state, 0.0)), (speed, state))
        self.safety.set_controls_allowed(False)
        self.assertFalse(self._tx(self._spas(state, 0.0)), (speed, state))
      for eps in range(16):
        self._later()
        self._drive(speed, eps)
        self.assertEqual(eps in (2, 3, 4, 5), self._tx(self._spas(5, 0.0)), eps)
        self.assertEqual(eps in (2, 3, 4, 5, 7), self._tx(self._spas(3, 0.0)), eps)
      for state in (6, *range(8, 16)):
        self._later()
        self._drive(speed)
        self.assertFalse(self._tx(self._spas(state, 0.0)))

  def test_spas_ready_again_after_a_cancel(self):
    self._caps(90)
    for state in range(16):
      self._later()
      self._drive(10.0, 7)
      self.assertEqual(state in (0, 1, 2, 3, 7), self._tx(self._spas(state, 0.0)), state)

  def test_rx_reads_only_signal_bits(self):
    # 0x366 is remembered whole on purpose: a false one has to be a copy of it, but for the speed
    every = self._rx_check_builders
    self._rx_check_builders = lambda: [check for check in every() if check[1].addr != 0x366]
    super().test_rx_reads_only_signal_bits()

  REAL = bytes.fromhex("11a60c110e0001")  # Sonata, 2026-12-31, engine on in Park
  FALSE = bytes.fromhex("11a60c110e2001")

  def _false(self, wheels=False, dat=None, bus=0):
    dat = dat or (bytes([0, 4, 0, 4, 0, 4, 0, 4]) if wheels else self.FALSE)
    return self._tx(libsafety_py.make_CANPacket(0x386 if wheels else 0x366, bus, dat))

  def _stands(self):
    self._park()
    self._raw(0x366, self.REAL)
    self._rx(self._speed_msg(0))

  def test_false_speed(self):
    for wheels in (False, True):
      self.safety.init_tests()
      self._later()
      self.assertFalse(self._false(wheels))  # nothing received yet
      self._stands()
      self.assertTrue(self._false(wheels))
      for bus in (1, 2):
        self.assertFalse(self._false(wheels, bus=bus))
    for dat in ("11a60c110e2101", "11a60c110e1f01", "11a60c110e0001", "12a60c110e2001", "11a70c110e2001", "11a60c120e2001", "11a60c110f2001", "11a60c110e2000"):
      self.assertFalse(self._false(dat=bytes.fromhex(dat)), dat)
    for i in range(0, 8, 2):
      dat = bytearray([0, 4] * 4)
      dat[i] = 1
      self.assertFalse(self._false(True, bytes(dat)))

  def _state(self, name, value):
    for side in (self.safety.safety_a.state, self.safety.safety_b.state):
      setattr(side, name, value)

  def test_false_speed_never_invented(self):
    self._later(100)
    self._stands()
    for dat in (bytes([0, 0, 0, 0, 0, 32, 0]), bytes([0, 0, 0, 0, 0, 32, 1])):
      self.assertFalse(self._false(dat=dat))
    for n in range(4):  # as if all four had been forgotten
      self._raw(0x366, bytes(7))
      self.assertFalse(self._false(dat=bytes([0, 0, 0, 0, 0, 32, 0])), n)

  def test_false_wheels_need_real_ones(self):
    for us in (1, 100):
      self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, self.SAFETY_PARAM)  # forgets the wheels, too
      self.safety.init_tests()
      self.safety.set_timer(us)
      self._gear(0)
      self._rx(self._user_brake_msg(True))
      self.assertFalse(self._false(True), us)
      self._rx(self._speed_msg(0))
      self.assertTrue(self._false(True), us)

  def test_false_wheels_every_bit(self):
    self._later()
    self._stands()
    for i in range(8):
      for bit in range(8):
        dat = bytearray([0, 4] * 4)
        dat[i] ^= 1 << bit
        self.assertEqual(i % 2 == 1 and bit > 5, self._false(True, bytes(dat)), (i, bit))  # the counter and the checksum are free

  def test_false_speed_needs_the_car(self):
    for rolls in (False, True):
      for name in ("lateral_only", "safety_rx_checks_invalid"):
        self.safety.init_tests()
        self._later()
        (self._rolls if rolls else self._stands)()
        dat = self.LOW if rolls else self.FALSE
        self.assertTrue(self._false(dat=dat))
        self._state(name, True)
        self.assertFalse(self._false(dat=dat), (rolls, name))
        self._state(name, False)
        self.assertTrue(self._false(dat=dat))
      self._later(200000)  # the lever's message is missing, the others are there
      self._raw(0x366, self.REAL)
      self.assertFalse(self._false(dat=dat))

  def test_false_speed_copies_one_of_the_last_four(self):
    self._later()
    self._stands()
    for n in range(1, 5):
      self._raw(0x366, bytes([n, 0, 0, 0, 0, 0, 1]))
      self.assertEqual(n < 4, self._false())

  def test_false_speed_only_right_after_the_real_one(self):
    for wheels, most in ((False, 8000), (True, 17000)):
      for us in (0, most - 1, most, 10000 if not wheels else 20000, 150000):
        self._later()
        self._stands()
        self._later(us)
        self.assertEqual(us < most, self._false(wheels), (wheels, us))

  def test_false_speed_only_parked(self):
    def moving():
      for _ in range(6):
        self._rx(self._speed_msg(self.STANDSTILL_THRESHOLD + 1))
    changes = [lambda g=g: self._gear(g) for g in range(1, 16)]
    changes += [moving, lambda: self._rx(self._user_brake_msg(False)), lambda: self.safety.set_controls_allowed(True)]
    for wheels in (False, True):
      for i, change in enumerate(changes):
        self.safety.init_tests()
        self._later()
        self._stands()
        self.assertTrue(self._false(wheels))
        change()
        self.assertFalse(self._false(wheels), i)

  def test_false_speed_for_two_seconds_per_start(self):
    for wheels, most in ((False, 200), (True, 100)):
      self.safety.init_tests()
      self._later()
      n = 0
      for _ in range(500):
        self._later(20000)
        self._stands()
        n += self._false(wheels)
      self.assertEqual(n, most)

  LOW = bytes.fromhex("11a60c110e0001")

  def _rolls(self, speed=4.5):
    self._drive(speed)
    self._raw(0x366, bytes.fromhex("11a60c110e1001"))

  def test_low_speed_while_rolling(self):
    changes = [lambda g=g: self._gear(g) for g in range(16) if g != 5]
    changes += [lambda: self._rx(self._user_brake_msg(True)), lambda: self.safety.set_controls_allowed(False), lambda: self._later(8000)]
    for change in changes:
      self.safety.init_tests()
      self._later()
      self._rolls()
      self.assertTrue(self._false(dat=self.LOW))
      change()
      self.assertFalse(self._false(dat=self.LOW))
    for speed, allowed in ((0.0, False), (1.9, False), (2.1, True), (4.5, True), (6.2, True), (6.4, False), (15.0, False), (30.0, False)):
      self._later()
      self._rolls(speed)
      self.assertEqual(allowed, self._false(dat=self.LOW), speed)

  def test_low_speed_brake_with_controls_allowed(self):
    self._later()
    self._rolls()
    self._rx(self._user_brake_msg(True))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._false(dat=self.LOW))
    self._rx(self._user_brake_msg(False))
    self.assertTrue(self._false(dat=self.LOW))

  def test_low_speed_by_cap(self):
    param = self.safety.get_current_safety_param()
    for cap, allowed in ((16, (4.5,)), (128, (12.2, 13.4, 14.8)), (16 | 128, ())):
      self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, param & ~(16 | 128) | cap)
      self.safety.init_tests()
      for speed in (0.0, 1.9, 4.5, 6.5, 11.8, 12.2, 13.4, 14.8, 15.2, 20.0, 30.0):
        self._later()
        self._rolls(speed)
        self.assertEqual(speed in allowed, self._false(dat=self.LOW), (cap, speed))
        self.safety.set_controls_allowed(False)
        self.assertFalse(self._false(dat=self.LOW))

  def test_low_speed_only_that_and_only_there(self):
    self._later()
    self._rolls()
    for kph in range(256):
      self.assertEqual(kph == 0, self._false(dat=bytes([*self.LOW[:5], kph, 1])), kph)
    for kph in (0, 2, 32):
      self.assertFalse(self._false(True, bytes([0, 0]) * 4 if kph == 0 else bytes([kph * 32 & 0xFF, kph * 32 >> 8]) * 4))  # never the wheels
    self._later()
    self._stands()
    self.assertFalse(self._false(dat=self.LOW))
    self.assertTrue(self._false())

  def test_low_speed_two_seconds_per_start(self):
    self._later()
    n = 0
    for _ in range(400):
      self._later(20000)
      self._rolls()
      n += self._false(dat=self.LOW)
    self.assertEqual(n, 200)

  def test_no_false_speed_in_the_usual_angle_steering(self):
    param = self.safety.get_current_safety_param()
    for bits, allowed in ((0, True), (16, True), (128, True), (16 | 128, False)):  # both: no cap, as in every drive
      self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, param & ~(16 | 128) | bits)
      self.safety.init_tests()
      self._later()
      self._stands()
      for wheels in (False, True):
        self.assertEqual(allowed, self._false(wheels), (bits, wheels))

  def test_false_speed_without_the_test(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, HyundaiSafetyFlags.LONG)
    self.safety.init_tests()
    self._later()
    self._stands()
    self.assertFalse(self._false() or self._false(True))
    self._rolls()
    self.assertFalse(self._false(dat=self.LOW))

  def test_spas_only_in_drive(self):
    self._caps(90)
    for gear in range(16):
      self._later()
      self._drive(3.0)
      self._gear(gear)
      self.assertEqual(gear == 5, self._tx(self._spas(5, 0.0)), gear)

  def test_spas_never_far_from_the_wheel(self):
    for sign in (-1, 1):
      self.safety.init_tests()
      self._later()
      self._park(5)
      self._wheel(0.0)
      reached = 0.0
      while self._tx(self._spas(5, sign * (reached + 1.0))):
        reached += 1.0
      self.assertEqual(reached, 30.0)

  def test_spas_starts_from_the_wheel_after_idle_messages(self):
    self._caps(90)
    self._later()
    self._drive(25.0, angle=8.0)
    self.assertTrue(self._tx(self._spas(5, 8.0)))
    self._later()
    for _ in range(3):
      self._later(20000)
      self._drive(25.0, 2, angle=-8.0)
      self.assertTrue(self._tx(self._spas(0, -8.0)))
    self.assertTrue(self._tx(self._spas(3, -8.0)))

  def test_spas_not_together_with_torque(self):
    for state in (0, 3, 4, 5, 7):
      self._caps(90)
      self._later()
      self._drive(5.0)
      self.assertTrue(self._tx(self._spas(5, 0.0)))
      self.assertTrue(self._tx(self._spas(state, 0.0)))
      self.assertTrue(self._tx(self._torque_cmd_msg(0, 0)))
      self.assertEqual(state in (0, 7), self._tx(self._torque_cmd_msg(1, 1)), state)
      self._later(250000)
      self._drive(5.0)
      self.assertTrue(self._tx(self._torque_cmd_msg(1, 1)))

  def test_spas_no_torque_without_the_request_bit(self):
    self._caps(90)
    self._later()
    self._drive(5.0)
    self.assertTrue(self._tx(self._spas(5, 0.0)))
    for torque in (-1, 1):
      self.assertFalse(self._tx(self._torque_cmd_msg(torque, 0)))

  def test_spas_torque_right_after_the_last_angle(self):
    self._caps(90)
    for wait, allowed in ((199999, False), (200000, True)):
      self._later()
      self._drive(5.0)
      self.assertTrue(self._tx(self._spas(5, 0.0)))
      self._later(wait)
      self._drive(5.0)
      self.assertEqual(allowed, self._tx(self._torque_cmd_msg(1, 1)), wait)

  def test_spas_speed_cap_is_not_the_ev_bit(self):
    for cap, limit in ((12, 5.8), (25, 12.1), (45, 21.0), (90, None)):
      self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, self.SAFETY_PARAM | HyundaiSafetyFlags.EV_GAS | SPAS_CAPS[cap])
      self.safety.init_tests()
      for speed in (5.7, 5.9, 12.0, 12.2, 20.9, 21.1, 35.0):
        self._later()
        self._drive(speed)
        self.assertEqual(limit is None or speed < limit, self._tx(self._spas(5, 0.0)), (cap, speed))

  def test_spas_not_in_park_with_controls_allowed(self):
    self._park(5)
    self.assertTrue(self._tx(self._spas(5)))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._spas(5)))

  def test_spas_idle_needs_the_wheels_angle(self):
    for state in (0, 1, 2):
      self._later()
      self._park(5)
      for error, allowed in ((-10.1, False), (-10.0, True), (0.0, True), (10.0, True), (10.1, False)):
        self.assertEqual(allowed, self._tx(self._spas(state, -6.0 + error)), (state, error))
      self._later()  # nothing heard for a second
      self.assertFalse(self._tx(self._spas(state, -6.0)), state)

  def test_spas_hand(self):
    self._caps(90)
    for speed in (0.0, 1.0, 20.0):
      for torque, times, allowed in ((200, 6, True), (201, 6, False), (-201, 6, False), (400, 5, True), (400, 6, False), (-400, 6, False)):
        self._later()
        self._drive(speed)
        self._hand(torque, times)
        self.assertEqual(allowed, self._tx(self._spas(5, 0.0)), (speed, torque, times))

  def test_spas_speed_cap(self):
    for cap, limit in ((12, 5.8), (25, 12.1), (45, 21.0), (90, None)):
      self._caps(cap)
      for speed in (0.0, 5.0, 5.7, 5.9, 12.0, 12.2, 20.9, 21.1, 35.0):
        self._later()
        self._drive(speed)
        self.assertEqual(limit is None or speed < limit, self._tx(self._spas(5, 0.0)), (cap, speed))

  def test_spas_angle_limits_by_speed(self):
    # sideways acceleration: the angle that 3.6 m/s^2 takes, at 1 m/s less than the car has, and no more
    self._caps(90)
    for speed in (5.0, 10.0, 15.0, 20.0, 30.0):
      v = max(speed - 1, 1)
      most = min(450.0, math.degrees(3.5886 / v ** 2 * 15.2605 * 2.84 * (1 + 0.0009086 * v ** 2)))
      for sign in (-1, 1):
        self._later()
        self._drive(speed)
        reached = angle = 0.0
        for _ in range(5000):
          self._later(20000)
          self._drive(speed, angle=sign * reached)
          if self._tx(self._spas(5, sign * (reached + 0.1))):
            reached = round(reached + 0.1, 1)
          else:
            break
        angle = reached
        self.assertLess(abs(angle - most), 0.5, (speed, sign, angle, most))

  def test_spas_steps_by_speed(self):
    # sideways jerk: no jump of the angle, less the faster the car is
    self._caps(90)
    for speed, most in ((1.0, 2.5), (5.0, 2.5), (12.0, 1.6), (20.0, 0.8), (30.0, 0.5)):
      for sign in (-1, 1):
        self._later()
        self._drive(speed)
        self.assertTrue(self._tx(self._spas(5, 0.0)))
        self._later(20000)
        self._drive(speed)
        self.assertFalse(self._tx(self._spas(5, sign * (most + 0.2))), speed)

  def test_spas_never_moving_backwards_in_time(self):
    # after a gap it starts at the wheel again
    self._caps(90)
    self._later()
    self._drive(2.0)
    for i in range(8):
      self._later(20000)
      self._drive(2.0)
      self.assertTrue(self._tx(self._spas(5, 2.0 * i)), i)
    self._later(300000)
    self._drive(2.0)
    self.assertFalse(self._tx(self._spas(5, 16.0)))
    self.assertTrue(self._tx(self._spas(5, 0.0)))

  def test_spas_steering_states_only_when_the_eps_is_ready(self):
    for eps in range(16):
      self._park(eps)
      for state in range(16):
        allowed = state in (0, 1, 2, 7) or (state in (3, 4, 5) and eps in (2, 3, 4, 5)) or (state == 3 and eps == 7)
        self.assertEqual(allowed, self._tx(self._spas(state)), (eps, state))

  def test_spas_only_with_the_option(self):
    long = HyundaiSafetyFlags.LONG
    test = HyundaiSafetyFlags.SPAS_TEST
    for param in (0, long, test, long | test | HyundaiSafetyFlags.CAMERA_SCC, long | test | HyundaiSafetyFlags.RADAR_INTERCEPTOR, 44036):
      self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, param)
      self.safety.init_tests()
      self._park(2)
      for state in range(16):
        self.assertFalse(self._tx(self._spas(state)), param)
    # what the car really gets in the test
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 44036 | test)
    self.safety.init_tests()
    self._park()
    self.assertTrue(self._tx(self._spas()))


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
