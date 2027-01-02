#!/usr/bin/env python3
import itertools
import math
import random
import unittest

from opendbc.car.hyundai.values import SPAS_CAPS, CarControllerParams, HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE, DLC_TO_LEN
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
  TX_MSGS = TestHyundaiLongitudinalSafety.TX_MSGS + [[0x390, 0], [0x366, 0]]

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

  def test_spas_never_in_its_test_mode(self):
    self._caps(90)
    for state in (0, 3, 5, 7):
      for bits in range(16):
        self._later()
        self._drive(5.0, 5)
        self.assertEqual(bits == 0, self._tx(self._spas(state | bits << 4, 0.0)), (state, bits))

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
      for state in (6, *range(8, 16)):
        self._later()
        self._drive(speed)
        self.assertFalse(self._tx(self._spas(state, 0.0)))

  def _steps(self, speed, step, wheel=0.0, n=4):
    """Whether each of n messages, 20 ms apart and each so much further, is let through. The wheel keeps up with them"""
    self._later()
    self._drive(speed, angle=wheel)
    seen = [self._tx(self._spas(5, wheel))]
    for i in range(1, n + 1):
      self._later(20000)
      self._drive(speed, angle=wheel + step * (i - 1) - 10 * (1 if step > 0 else -1))  # as far behind as on the car, so that only the last message counts
      seen.append(self._tx(self._spas(5, round(wheel + step * i, 1))))
    return seen

  def test_spas_quick_only_at_low_speed(self):
    self._caps(45)
    for sign in (-1, 1):
      for speed, most in ((0.5, 4.1), (1.0, 4.1), (3.0, 4.1), (5.0, 4.1), (6.7, 4.1), (7.1, 4.1), (7.3, 2.5), (8.0, 2.5), (8.9, 2.5)):
        self.assertTrue(all(self._steps(speed, sign * most)), (speed, most))
        self.assertEqual([True, False], self._steps(speed, sign * (most + 0.1), n=1), (speed, most))
    # above that the limit for sideways jerk is the lower one
    for speed in (12.0, 15.0, 20.0):
      self.assertEqual([True, False], self._steps(speed, 2.5, n=1), speed)

  def test_spas_quick_by_the_fastest_sample(self):
    self._caps(45)
    for fast, allowed in ((7.0, True), (7.4, False)):
      self._later()
      self._drive(5.0)
      self.assertTrue(self._tx(self._spas(5, 0.0)))
      self._later(20000)
      self._drive(5.0)
      self._mps(fast)
      for _ in range(3):
        self._mps(5.0)
      self._wheel(0.0)
      self.assertEqual(allowed, self._tx(self._spas(5, 4.1)), fast)

  def test_spas_quick_never_from_the_start_nor_parked(self):
    self._caps(45)
    for error, allowed in ((2.5, True), (2.6, False), (4.1, False)):  # the first angle is the wheel's
      self._later()
      self._drive(3.0)
      self.assertEqual(allowed, self._tx(self._spas(5, error)), error)
    for error, allowed in ((2.5, True), (2.6, False), (4.1, False)):
      self._later()
      self._park(5)
      self._wheel(-10.0)
      self.assertTrue(self._tx(self._spas(5, -10.0)))
      self._later(20000)
      self._park(5)
      self._wheel(-10.0 - 5.0)
      self.assertEqual(allowed, self._tx(self._spas(5, -10.0 + error)), error)

  def test_spas_whole_range_only_at_low_speed(self):
    # 3.6 m/s^2 sideways at 1 m/s less than the speed, as before: what keeps large angles away from higher speeds
    self._caps(45)
    for speed, most in ((3.0, 450.0), (5.0, 450.0), (8.0, 190.0), (10.0, 118.0), (13.4, 67.0), (17.9, 39.0)):
      for sign in (-1, 1):
        for angle, allowed in ((0.9 * most, True), (1.1 * most, False)):
          self._later()
          self._drive(speed, angle=sign * round(angle, 1))
          self.assertEqual(allowed, self._tx(self._spas(5, sign * round(angle, 1))), (speed, angle))

  def test_spas_ready_again_after_a_cancel(self):
    self._caps(90)
    for state in range(16):
      self._later()
      self._drive(10.0, 7)
      self.assertEqual(state in (0, 1, 2, 3, 7), self._tx(self._spas(state, 0.0)), state)

  ROLLS = bytes.fromhex("11a60c110e4801")  # Sonata, 2026-12-31, with a speed
  FALSE = bytes.fromhex("11a60c110e0001")

  def _false(self, dat=None, bus=0):
    return self._tx(libsafety_py.make_CANPacket(0x366, bus, dat or self.FALSE))

  def _true(self, dat=None):
    """A real message that panda doesn't answer by itself: for the rules of the first false one, which is openpilot's"""
    self._state("hyundai_false_speed_goes_on", False)
    self._raw(0x366, dat or self.ROLLS)

  def _rolls(self, speed=5.0):
    self._drive(speed)
    self._true()

  def _state(self, name, value):
    for side in (self.safety.safety_a.state, self.safety.safety_b.state):
      setattr(side, name, value)

  def test_rx_reads_only_signal_bits(self):
    # 0x366 is remembered whole on purpose: a false one has to be a copy of it, but for the speed
    every = self._rx_check_builders
    self._rx_check_builders = lambda: [check for check in every() if check[1].addr != 0x366]
    super().test_rx_reads_only_signal_bits()

  def test_false_speed_up_to_the_cap(self):
    for cap, limit in ((12, 5.8), (25, 12.1), (45, 21.0), (90, None)):  # 45 on every drive
      self._caps(cap)
      for speed in (0.2, 1.0, 3.0, 5.7, 5.9, 12.0, 12.2, 20.9, 21.1, 30.0, 40.0):
        self._later()
        self.assertFalse(self._false())
        self._later()
        self._rolls(speed)
        for bus in (1, 2):
          self.assertFalse(self._false(bus=bus))
        self.assertEqual(limit is None or speed < limit, self._false(), (cap, speed))

  def test_false_speed_needs_all_of_it(self):
    self._caps(90)

    def stands():
      for _ in range(6):
        self._mps(0)
    changes = [lambda g=g: self._gear(g) for g in range(16) if g != 5]
    changes += [stands, lambda: self._rx(self._user_brake_msg(True)), lambda: self.safety.set_controls_allowed(False)]
    changes += [lambda name=name: self._state(name, True) for name in ("lateral_only", "safety_rx_checks_invalid")]
    changes += [lambda: (self._rx(self._user_brake_msg(True)), self.safety.set_controls_allowed(True))]
    for i, change in enumerate(changes):
      self.safety.init_tests()
      self._state("lateral_only", False)
      self._state("safety_rx_checks_invalid", False)
      self._later()
      self._rolls()
      self.assertTrue(self._false())
      self._true()
      change()
      self.assertFalse(self._false(), i)

  def test_false_speed_needs_the_lever(self):
    for us, allowed in ((199999, True), (200000, False)):
      self.safety.init_tests()
      self._later()
      self._rolls()
      self._later(us)
      self._true()
      self.assertEqual(allowed, self._false())

  def test_false_speed_is_a_copy(self):
    self._later()
    for i in range(7):
      for bit in range(8):
        dat = bytearray(self.FALSE)
        dat[i] ^= 1 << bit
        if (i, bit) == (5, 0):                     # 1 km/h is the other one that it may say
          continue
        self._rolls()
        self.assertFalse(self._false(bytes(dat)), (i, bit))
    self.assertTrue(self._false())
    for n in range(1, 6):  # one of the last four
      self._true(bytes([n, 0, 0, 0, 0, 72, 1]))
      self.assertEqual(n < 4, self._false(), n)

  def test_false_speed_never_invented(self):
    self._later(100)
    self._drive(5.0)
    for dat in (bytes(7), bytes([0, 0, 0, 0, 0, 0, 1])):
      self.assertFalse(self._false(dat))
    for n in range(5):
      self._true(bytes(7))
      self.assertFalse(self._false(bytes(7)), n)

  def test_false_speed_once_right_after_the_real_one(self):
    for us in (0, 7999, 8000, 10000, 150000):
      self._later()
      self._rolls()
      self._later(us)
      self.assertEqual(us < 8000, self._false(), us)
      self.assertFalse(self._false())

  def test_false_speed_only_for_steering_by_angle(self):
    # 0.5 s for the handshake, then only while SPAS11 that asks for steering is let through
    self._caps(90)
    for angle_from, angle_to in ((1000, 1000), (0, 60), (30, 100)):
      self._later()
      for i in range(200):
        self._later(10000)
        self._rolls()
        if angle_from <= i < angle_to and i % 2 == 0:  # 50 Hz
          self.assertTrue(self._tx(self._spas(5, 0.0)))
        begins, steers = i < 50, angle_from <= i < angle_to + 18
        self.assertEqual(begins or steers, self._false(), (angle_from, i))
    self._later(50000)           # no pause: still not
    self._rolls()
    self.assertFalse(self._false())
    self._later(50001)
    self._rolls()
    self.assertTrue(self._false())

  def test_false_speed_not_for_ready_or_cancel(self):
    self._caps(90)
    for state in (0, 7):
      self._later()
      for i in range(100):
        self._later(10000)
        self._rolls()
        if i == 60:
          self.assertTrue(self._tx(self._spas(3, 0.0)))
        elif i == 65:
          self.assertTrue(self._tx(self._spas(state, 0.0)))
        self.assertEqual(i < 50 or 60 <= i < 65, self._false(), i)

  def _own(self):
    """What panda has sent by itself since the last look: [(address, bus, data)]"""
    msg = libsafety_py.make_CANPacket(0, 0, bytes(8))
    n = self.safety.take_own_sent(msg)
    self.assertLess(n, 1000)
    if n:
      self.assertEqual((msg[0].checksum, msg[0].returned, msg[0].rejected), (0xA5, 0, 0))
    return [(msg[0].addr, msg[0].bus, bytes(msg[0].data[0:DLC_TO_LEN[msg[0].data_len_code]]))] * n

  def _real(self, dat=None, kph=0):
    """A real message, and whether panda answered it"""
    self._raw(0x366, dat or self.ROLLS)
    own = self._own()
    if own:
      want = bytearray(dat or self.ROLLS)
      want[5] = kph
      self.assertEqual(own, [(0x366, 0, bytes(want))])
    return bool(own)

  def _goes_on(self, speed=5.0):
    """Panda sends them itself, and SPAS11 steers"""
    self.safety.init_tests()
    for name in ("lateral_only", "safety_rx_checks_invalid"):
      self._state(name, False)
    self._later()
    self._drive(speed)
    self.assertFalse(self._real())
    self.assertTrue(self._false())
    self._later(10000)
    self.assertTrue(self._tx(self._spas(5, 0.0)))
    self.assertTrue(self._real())

  def test_panda_answers_by_itself(self):
    self._caps(90)
    self._goes_on()
    for i in range(300):
      self._later(10000)
      self._drive(5.0)
      if i % 2 == 0:
        self.assertTrue(self._tx(self._spas(5, 0.0)))
      self.assertTrue(self._real(bytes([i % 255 + 1, i % 7, 0, 0, 1, 72, 3])), i)
      self.assertFalse(self._false(bytes([i % 255 + 1, i % 7, 0, 0, 1, 0, 3])))  # one is enough
    for address, bus in ((0x366, 1), (0x366, 2), (0x386, 0), (0x367, 0)):
      self._rx(libsafety_py.make_CANPacket(address, bus, self.ROLLS))
      self.assertEqual(self._own(), [], (address, bus))
    self.assertFalse(self._real(bytes([0, 0, 0, 0, 1, 72, 3])))

  def _says(self, state):
    self._rx(libsafety_py.make_CANPacket(0x381, 0, bytes([(state & 1) << 7, state >> 1, 0, 0, 0, 0, 0, 0])))

  def test_one_instead_of_zero(self):
    self._caps(90)
    for first in range(256):
      self._later()
      self._rolls()
      self.assertEqual(first <= 1, self._false(self.FALSE[:5] + bytes([first]) + self.FALSE[6:]), first)
    for first, one in ((1, 1), (0, 0), (1, 1)):      # the last first one counts
      self._later()
      self._rolls()
      self._own()
      self.assertTrue(self._false(self.FALSE[:5] + bytes([first]) + self.FALSE[6:]))
      for state in (1, 2, 3, 4, 5, 5, 6, 7, 8, 5, 15, 0):
        self._later(10000)
        self._drive(5.0)
        self.assertTrue(self._tx(self._spas(5, 0.0)))
        self._says(state)
        self.assertTrue(self._real(kph=one if state == 5 else 0), (first, state))

  def test_one_ends_like_zero(self):
    self._caps(90)
    for end in (lambda: self._tx(self._spas(7, 0.0)), lambda: self._rx(self._user_brake_msg(True)), lambda: self.safety.set_controls_allowed(False)):
      self.safety.init_tests()
      for name in ("lateral_only", "safety_rx_checks_invalid"):
        self._state(name, False)
      self._later()
      self._rolls()
      self._own()
      self.assertTrue(self._false(self.FALSE[:5] + b"\1" + self.FALSE[6:]))
      self._later(10000)
      self.assertTrue(self._tx(self._spas(5, 0.0)))
      self._says(5)
      self.assertTrue(self._real(kph=1))
      end()
      self.assertFalse(self._real())

  def _gaps(self, flags, n, first=1, state=5, angle=0.0, speed=13.0, slowest=None, one_angle=None):
    """Of n real messages, those that panda left unanswered"""
    self.safety.init_tests()
    self.safety.set_alternative_experience(flags)
    for name in ("lateral_only", "safety_rx_checks_invalid"):
      self._state(name, False)
    self._state("hyundai_real_speed_count", 0)
    self._later()
    self._rolls(speed)
    self._own()
    self.assertTrue(self._false(self.FALSE[:5] + bytes([first]) + self.FALSE[6:]))
    gaps = []
    for i in range(1, n + 1):
      self._later(10000)
      self._drive(speed, angle=angle)
      if slowest is not None:
        self._mps(slowest)
      if i % 2:
        self.assertTrue(self._tx(self._spas(5, angle)), i)
      if one_angle is not None:
        self._wheel(one_angle, times=1)
      self._says(state)
      if not self._real(kph=first if state == 5 else 0):
        gaps.append(i)
        self.assertFalse(self._false(), i)           # openpilot can't fill it, with neither of the two
        self.assertFalse(self._false(self.FALSE[:5] + b"\1" + self.FALSE[6:]), i)
    return gaps

  def test_every_9th_real(self):
    self._caps(90)
    ninth, nineteenth = ALTERNATIVE_EXPERIENCE.HYUNDAI_EVERY_9TH_SPEED_REAL, ALTERNATIVE_EXPERIENCE.HYUNDAI_EVERY_19TH_SPEED_REAL
    try:
      for flags in (0, 0xFFFF ^ ninth ^ nineteenth):  # never unless asked
        self.assertEqual(self._gaps(flags, 100), [], flags)
      for flags, n in ((ninth, 9), (nineteenth, 19), (ninth | nineteenth, 9), (ninth | 16, 9)):
        self.assertEqual(self._gaps(flags, 100), list(range(n, 101, n)), flags)
        self.assertEqual(self._gaps(flags, 100, first=0), [], flags)       # the usual angle steering, with 0
        for state in (*range(5), 6, 7, 8, 13, 15):
          self.assertEqual(self._gaps(flags, 40, state=state), [], (flags, state))
      for angle, gap in ((-10.1, False), (-10.0, True), (10.0, True), (10.1, False)):
        self.assertEqual(self._gaps(ninth, 20, angle=angle), [9, 18] if gap else [], angle)
      for speed, gap in ((11.0, False), (11.1, False), (11.25, True), (11.4, True)):
        self.assertEqual(self._gaps(ninth, 20, speed=speed), [9, 18] if gap else [], speed)
      self.assertEqual(self._gaps(ninth, 20, speed=13.0, slowest=11.0), [])  # the slowest of the last ones counts
      for one_angle, gap in ((-10.1, False), (-10.0, True), (10.0, True), (10.1, False)):  # and the widest
        self.assertEqual(self._gaps(ninth, 20, one_angle=one_angle), [9, 18] if gap else [], one_angle)
    finally:
      self.safety.set_alternative_experience(0)

  def test_real_speed_count_begins_anew(self):
    self._caps(90)
    try:
      for change in ({"state": 4}, {"angle": 10.5}, {"angle": -10.5}, {"speed": 11.0}):
        self._gaps(ALTERNATIVE_EXPERIENCE.HYUNDAI_EVERY_9TH_SPEED_REAL, 5)
        seen = []
        for i in range(30):
          now = {"state": 5, "angle": 0.0, "speed": 13.0, **(change if i == 2 else {})}
          self._later(10000)
          self._drive(now["speed"], angle=now["angle"])
          if i % 2:
            self.assertTrue(self._tx(self._spas(5, now["angle"])), (change, i))
          self._says(now["state"])
          if not self._real(kph=int(now["state"] == 5)):
            seen.append(i)
        self.assertEqual(seen, [11, 20, 29], change)
    finally:
      self.safety.set_alternative_experience(0)

  def test_ends_during_gaps_as_ever(self):
    self._caps(90)
    try:
      for end in (lambda: self._tx(self._spas(7, 0.0)), lambda: self._rx(self._user_brake_msg(True)), lambda: self.safety.set_controls_allowed(False)):
        for n in (8, 9, 10):                         # just before a gap, at it, and after it
          self._gaps(ALTERNATIVE_EXPERIENCE.HYUNDAI_EVERY_9TH_SPEED_REAL, n)
          end()
          for _ in range(3):
            self.assertFalse(self._real())
      for us, goes_on in ((50000, True), (50001, False)):  # a pause, counted from the message that wasn't answered
        self._gaps(ALTERNATIVE_EXPERIENCE.HYUNDAI_EVERY_9TH_SPEED_REAL, 9)
        self._later(us)
        self._drive(13.0)
        self.assertTrue(self._tx(self._spas(5, 0.0)))
        self._says(5)
        self.assertEqual(goes_on, self._real(kph=1), us)
    finally:
      self.safety.set_alternative_experience(0)

  def test_panda_never_begins_by_itself(self):
    self._caps(90)
    self._later()
    for i in range(100):
      self._later(10000)
      self._drive(5.0)
      if i % 2 == 0:
        self.assertTrue(self._tx(self._spas(5, 0.0)))
      self.assertFalse(self._real())

  def test_panda_stops_after_a_pause_of_the_real_ones(self):
    self._caps(90)
    for us, goes_on in ((50000, True), (50001, False)):
      self._goes_on()
      self._later(us)
      self._drive(5.0)
      self.assertTrue(self._tx(self._spas(5, 0.0)))
      self.assertEqual(goes_on, self._real(), us)

  def test_panda_stops_with_everything_that_ends_it(self):
    def stands():
      for _ in range(6):
        self._mps(0)
    changes = [lambda g=g: self._gear(g) for g in range(16) if g != 5]
    changes += [stands, lambda: self._rx(self._user_brake_msg(True)), lambda: self.safety.set_controls_allowed(False)]
    changes += [lambda: (self._rx(self._user_brake_msg(True)), self.safety.set_controls_allowed(True))]
    changes += [lambda name=name: self._state(name, True) for name in ("lateral_only", "safety_rx_checks_invalid")]
    changes += [lambda: self._tx(self._spas(7, 0.0)), lambda: self._rx(self._button_msg(Buttons.CANCEL))]
    self._caps(90)
    for i, change in enumerate(changes):
      self._goes_on()
      change()
      self.assertFalse(self._real(), i)
      # nor by itself once all is well again
      for name in ("lateral_only", "safety_rx_checks_invalid"):
        self._state(name, False)
      self._drive(5.0)
      self.assertTrue(self._tx(self._spas(3, 0.0)))
      self.assertFalse(self._real(), i)

  def test_panda_stops_at_the_cap(self):
    for cap, limit in ((12, 5.8), (25, 12.1), (45, 21.0)):
      self._caps(cap)
      self._goes_on(limit - 0.2)
      self._drive(limit + 0.2)
      self.assertFalse(self._real(), cap)

  def test_panda_stops_when_openpilot_is_gone(self):
    self._caps(90)
    self._goes_on()
    self._later(500000)                                  # the time for the handshake is over
    self._drive(5.0)
    self.assertFalse(self._real())
    self._goes_on()
    for i in range(1, 100):
      self._later(10000)
      self._drive(5.0)
      if i <= 60 and i % 2 == 0:
        self.assertTrue(self._tx(self._spas(5, 0.0)))
      self.assertEqual(i < 80, self._real(), i)

  def test_panda_stops_if_no_steering_follows(self):
    self._caps(90)
    self._later()
    self._rolls()
    self.assertTrue(self._false())
    self._own()
    for i in range(1, 100):
      self._later(10000)
      self._drive(5.0)
      self.assertEqual(i < 50, self._real(), i)

  def test_panda_sends_nothing_after_a_relay_malfunction(self):
    # the radar is heard again. openpilot notices a moment later, and goes on asking until then
    self._caps(90)
    self._goes_on()
    self._rx(self._accel_msg(0))
    self.assertTrue(self.safety.get_relay_malfunction())
    for i in range(50):
      self._later(10000)
      self._drive(5.0)
      if i % 2 == 0:
        self.assertFalse(self._tx(self._spas(5, 0.0)))
      self.assertFalse(self._real(), i)
      self.assertFalse(self._false(), i)

  def test_panda_sends_nothing_if_its_two_copies_differ(self):
    self._caps(90)
    for side in (self.safety.safety_a, self.safety.safety_b):
      self._goes_on()
      side.state.hyundai_false_speed_goes_on = False
      self.assertFalse(self._real())
      self.assertTrue(self.safety.safety_redundancy_fault)
      self.safety.safety_redundancy_fault = False

  # where torque may begin after the power steering has left the angle by itself: 85 % of what holds the wheel where it was, at 2.96 m/s^2 for 384, up to 300

  @staticmethod
  def _may_begin(speed, angle):
    curvature = math.radians(angle) / 15.2605 / 2.84 / (1 + 0.0009086035572501771 * speed ** 2)
    return max(-300, min(300, int(0.85 * 384 / 2.96 * curvature * speed ** 2)))

  def _leaves(self, speed=11.0, angle=60.0, to=7, asked=5, eps=5, ago=10000, cancel=True):
    """It steers by angle, the power steering goes from eps to another state by itself, and openpilot answers with a 7"""
    self._caps(90)
    self._later()
    self._drive(speed, eps, angle)
    self.assertTrue(self._tx(self._spas(asked, angle)))
    self._later(ago)
    self._eps(to)
    if cancel:
      self.assertTrue(self._tx(self._spas(7, angle)))

  def _begins(self, torque):
    return self._tx(self._torque_cmd_msg(torque))

  def test_torque_begins_at_a_limited_value(self):
    for speed, at in ((3.0, 30.0), (3.0, 200.0), (2.5, 450.0), (3.75, 450.0), (4.375, 370.0), (5.0, 60.0), (5.0, 200.0), (8.0, 20.0), (8.0, 100.0), (11.0, 60.0), (15.0, 30.0), (20.0, 15.0)):
      for angle in (-at, at):
        most = self._may_begin(speed, angle)
        sign = 1 if angle > 0 else -1
        self.assertGreater(most * sign, 3)
        for torque, allowed in ((most, True), (most - 20 * sign, True), (most + 2 * sign, False), (most + 20 * sign, False), (-4 * sign, False), (-most, False),
                                (384 * sign, False)):
          if abs(torque) > 3:
            self._leaves(speed, angle)
            self.assertEqual(allowed and torque * sign > 0, self._begins(torque), (speed, angle, torque, most))

  def test_torque_begins_by_the_wheel_not_by_the_angle_asked_for(self):
    # below 7.2 m/s the angle may run ahead in steps of 4.1 degrees. What counts is where the wheel was
    for sign in (-1, 1):
      most = self._may_begin(5.0, 100.0)
      for torque, allowed in ((most, True), (most + 4, False)):
        self._caps(90)
        self._later()
        self._drive(5.0, 5, sign * 100.0)
        for i in range(8):
          self.assertTrue(self._tx(self._spas(5, sign * (100.0 + 4.1 * i))), i)
        self._eps(7)
        self.assertTrue(self._tx(self._spas(7, sign * 100.0)))
        self.assertEqual(allowed, self._begins(sign * torque), torque)

  def test_torque_never_begins_above_300(self):
    for angle in (40.0, -40.0):
      for torque in (300, 301, 384):
        self._leaves(15.0, angle)
        self.assertEqual(torque == 300, self._begins(math.copysign(torque, angle)), torque)

  def test_torque_rises_as_slowly_as_ever_after_it_began(self):
    for sign in (-1, 1):
      self._leaves(11.0, sign * 60.0)
      self.assertTrue(self._begins(sign * 200))
      for i in range(1, 30):                             # 112 in 250 ms
        self._later(5000)
        self.assertTrue(self._begins(sign * (200 + 3 * i)), i)
      self._leaves(11.0, sign * 60.0)
      self.assertTrue(self._begins(sign * 200))
      self.assertFalse(self._begins(sign * 204))         # it is the first message only, and a refused one means 0 again
      self.assertFalse(self._begins(sign * 200))
      self.assertTrue(self._begins(sign * 3))
      self._leaves(11.0, sign * 60.0)
      self.assertTrue(self._begins(sign * 200))
      self._later(1000)
      for i in range(1, 60):                             # in one go it goes no further than 112
        self.assertEqual(i <= 37, self._begins(sign * (200 + 3 * i)), i)
        if i > 37:
          break

  def test_torque_begins_once(self):
    self._leaves()
    self.assertTrue(self._begins(100))
    self.assertTrue(self._begins(0))
    self.assertFalse(self._begins(100))
    for first in (3, 384, -3):                           # whether that one was let through or not
      self._leaves()
      self._begins(first)
      self._begins(0)
      self.assertFalse(self._begins(100), first)
    self._leaves()                                       # nothing asked for yet
    self.assertTrue(self._tx(self._torque_cmd_msg(0, 0)))
    self.assertTrue(self._begins(100))

  def test_torque_does_not_rise_unseen_behind_the_angle(self):
    self._caps(90)
    self._later()
    self._drive(11.0)
    for i in range(1, 30):
      self._later(20000)
      self._drive(11.0)
      self.assertTrue(self._tx(self._spas(5, 0.0)))
      self.assertFalse(self._begins(3 * i))
    self.assertTrue(self._tx(self._spas(7, 0.0)))
    self.assertFalse(self._begins(90))
    self.assertTrue(self._begins(3))
    self._later()                                        # nor by the time it counts from: 112 in 250 ms, from the last refused one on
    self._drive(11.0)
    self.assertTrue(self._tx(self._spas(5, 0.0)))
    self._set_prev_torque(200)
    self.assertFalse(self._begins(200))
    self.assertTrue(self._tx(self._spas(7, 0.0)))
    self.assertEqual([self._begins(3 * i) for i in range(1, 39)], [True] * 37 + [False])

  def test_torque_begins_only_behind_the_cancel(self):
    self._leaves(cancel=False)
    self.assertFalse(self._begins(100))
    self.assertTrue(self._tx(self._spas(7, 60.0)))
    self.assertFalse(self._begins(100))

  def test_torque_begins_only_when_the_power_steering_left_by_itself(self):
    for to in range(16):
      for eps in range(2, 6):
        self._leaves(to=to, eps=eps)
        self.assertEqual(eps == 5 and to != 5, self._begins(100), (eps, to))
    for asked in (3, 4, 5):
      self._leaves(asked=asked)
      self.assertEqual(asked == 5, self._begins(100), asked)
    self._leaves(to=5)                                   # openpilot's own 7 comes first
    self._eps(7)
    self.assertFalse(self._begins(100))
    self._leaves()                                       # back at 5 meanwhile
    self._eps(5)
    self.assertFalse(self._begins(100))
    self._eps(7)
    self.assertFalse(self._begins(100))
    self._leaves()                                       # the first time counts
    self._eps(6)
    self.assertTrue(self._begins(100))
    for ago, allowed in ((99999, True), (100000, False)):  # since the last angle
      self._leaves(ago=ago)
      self.assertEqual(allowed, self._begins(100), ago)

  def test_torque_begins_in_time(self):
    for us, allowed in ((0, True), (199999, True), (200000, False), (1000000, False)):
      self._leaves()
      self._later(us)
      self._gear(5)
      self._wheel(60.0)
      self.assertEqual(allowed, self._begins(100), us)

  def test_torque_begins_with_nothing_against_it(self):
    def old(name):
      self._state(name, self.now - 200000)
    changes = [lambda g=g: self._gear(g) for g in range(16) if g != 5]
    changes += [lambda: self._rx(self._user_brake_msg(True)), lambda: self.safety.set_controls_allowed(False)]
    changes += [lambda: (self._rx(self._user_brake_msg(True)), self.safety.set_controls_allowed(True))]
    changes += [lambda name=name: self._state(name, True) for name in ("lateral_only", "safety_rx_checks_invalid")]
    changes += [lambda name=name: old(name) for name in ("hyundai_park_ts", "hyundai_angle_ts")]
    changes += [lambda: self._hand(151), lambda: self._hand(-151)]
    for i, change in enumerate(changes):
      for sign in (-1, 1):
        self._leaves(angle=sign * 60.0)
        change()
        self.assertFalse(self._begins(sign * 20), i)
    for fine in (lambda: self._hand(150), lambda: self._hand(-150), lambda: self._hand(1000, 5), lambda: self._hand(-1000, 5),
                 lambda: self._state("hyundai_park_ts", self.now - 199999), lambda: self._state("hyundai_angle_ts", self.now - 199999)):
      for sign in (-1, 1):
        self._leaves(angle=sign * 60.0)
        fine()
        self.assertTrue(self._begins(sign * 20))

  def test_torque_begins_within_the_drivers_limits(self):
    # the hand against it counts here as always: 384 - 2 * (140 - 50) = 204
    for sign in (-1, 1):
      for torque in (204, 205):
        self._leaves(15.0, sign * 40.0)
        self._hand(-sign * 140)
        self.assertEqual(torque == 204, self._begins(sign * torque), torque)

  def test_torque_begins_by_the_wheel_as_it_was(self):
    most = self._may_begin(11.0, 60.0)
    for now, allowed in ((60.0, True), (30.0, True), (0.1, True), (0.0, False), (-0.1, False), (-60.0, False)):
      for sign in (-1, 1):
        self._leaves(angle=sign * 60.0)
        self._wheel(sign * now)
        self.assertEqual(allowed, self._begins(sign * most), now)
    for sign in (-1, 1):                                 # turned further since then, and one sample that is less, or on the other side
      self._leaves(angle=sign * 60.0)
      self._wheel(sign * 120.0)
      self.assertFalse(self._begins(sign * (most + 4)))
      for odd in (30.0, 0.0, -30.0):
        self._leaves(angle=sign * 60.0)
        self._eps(5)
        self._wheel(sign * odd, 1)
        self.assertTrue(self._tx(self._spas(7, sign * 60.0)))
        self._wheel(sign * 60.0, 5)
        self._state("hyundai_spas_asked", 5)
        self._eps(7)
        self.assertEqual(odd > 0, self._begins(sign * self._may_begin(11.0, 30.0)), odd)
        self.assertFalse(self._begins(sign * most))

  def test_torque_begins_by_the_slowest_speed(self):
    self._leaves(11.0)
    self._mps(5.0)
    self.assertFalse(self._begins(self._may_begin(11.0, 60.0)))
    self._leaves(11.0)
    self._mps(5.0)
    self.assertTrue(self._begins(self._may_begin(5.0, 60.0)))

  def test_no_torque_begins_while_the_parked_wheel_is_straightened(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.SPAS_TEST | HyundaiSafetyFlags.SPAS_STRAIGHTEN)
    self.safety.init_tests()
    for controls in (False, True):
      self._leaves(cancel=False)
      self._gear(0)
      self.safety.set_controls_allowed(controls)
      self.assertTrue(self._tx(self._spas(7, 60.0)))
      self.assertFalse(self._begins(100))

  def test_torque_begins_at_0_without_the_option(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, HyundaiSafetyFlags.LONG)
    self.safety.init_tests()
    self._later()
    self._drive(11.0, angle=60.0)
    self.assertFalse(self._tx(self._spas(5, 60.0)))
    self._eps(7)
    self.assertFalse(self._begins(100))

  def test_false_speed_only_with_the_option(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, HyundaiSafetyFlags.LONG)
    self.safety.init_tests()
    self._later()
    self._rolls()
    self.assertFalse(self._false())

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
    for speed, most in ((1.0, 4.1), (5.0, 4.1), (7.4, 2.5), (12.0, 1.6), (20.0, 0.8), (30.0, 0.5)):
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


class TestHyundaiLongitudinalSafetySpasStraighten(TestHyundaiLongitudinalSafetySpasTest):
  """WhiskersPilot: the parked car straightens its wheel without a foot on the brake. Everything else is as without the option"""
  SAFETY_PARAM = TestHyundaiLongitudinalSafetySpasTest.SAFETY_PARAM | HyundaiSafetyFlags.SPAS_STRAIGHTEN

  def _engine(self, rpm=750.0):
    self._raw(0x366, bytes([0x11]) + round(rpm * 4).to_bytes(2, "little") + bytes([0x0E, 0, 0, 1]))

  def _parked(self, angle=-6.0, eps=5, rpm=750.0):
    """without a foot on the brake"""
    self._park(eps)
    self._wheel(angle)
    self._hand(0)
    self._rx(self._user_brake_msg(False))
    self._engine(rpm)

  def _without_the_option(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, self.SAFETY_PARAM & ~HyundaiSafetyFlags.SPAS_STRAIGHTEN)
    self.safety.init_tests()

  def test_straighten_needs_no_brake(self):
    for eps, states in ((2, (3, 4, 5)), (5, (3, 4, 5)), (7, (3,))):
      for state in (3, 4, 5):
        self._parked(eps=eps)
        self.assertEqual(state in states, self._tx(self._spas(state)), (eps, state))
    self._without_the_option()
    self._parked()
    self.assertFalse(self._tx(self._spas(5)))
    self._rx(self._user_brake_msg(True))
    self.assertTrue(self._tx(self._spas(5)))

  def test_straighten_needs_all_of_it(self):
    def moving():
      for _ in range(6):
        self._rx(self._speed_msg(self.STANDSTILL_THRESHOLD + 1))
    breaks = [moving, lambda: self._hand(201), lambda: self._hand(-201), lambda: self._engine(0), lambda: self._eps(1), lambda: self._eps(6),
              lambda: self.safety.set_controls_allowed(True)]
    breaks += [lambda gear=gear: self._gear(gear) for gear in range(1, 16)]
    for i, change in enumerate(breaks):
      self._parked()
      self.assertTrue(self._tx(self._spas(5)), i)
      change()
      self.assertFalse(self._tx(self._spas(5)), i)

  def test_straighten_is_its_own_bit(self):
    """no other bit turns it on, and no other bit is needed for it"""
    needed = HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.SPAS_TEST
    for bit in (0, 1, 2, 16, 64, 128, 256, 512, 1024, 2048, 8192, 32768):  # 8 and 16384 exclude angle steering
      for option in (0, HyundaiSafetyFlags.SPAS_STRAIGHTEN):
        self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, needed | bit | option)
        self.safety.init_tests()
        self._parked()
        self.assertEqual(bool(option), self._tx(self._spas(5)), (bit, option))

  def test_straighten_lateral_only(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, self.SAFETY_PARAM | HyundaiSafetyFlags.STEER_AFTER_BRAKING)
    self.safety.init_tests()
    self._parked()
    self.assertTrue(self._tx(self._spas(5)))
    self._rx(self._button_msg(Buttons.SET))
    self._rx(self._button_msg(Buttons.NONE))
    self._rx(self._user_brake_msg(True))
    self._rx(self._user_brake_msg(False))
    self.assertTrue(self.safety.safety_a.state.lateral_only)
    self.assertFalse(self._tx(self._spas(5)))

  def test_straighten_engine(self):
    for rpm, allowed in ((0.0, False), (400.0, False), (400.25, True), (750.0, True), (6500.0, True), (16383.75, True)):
      self._parked(rpm=rpm)
      self.assertEqual(allowed, self._tx(self._spas(5)), rpm)
    # the other bytes of that message don't count
    self._parked()
    self._raw(0x366, bytes([0xFF, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF]))
    self.assertFalse(self._tx(self._spas(5)))

  def test_straighten_engine_heard_just_now(self):
    for late, allowed in ((199999, True), (200000, False)):
      self._later()
      self._parked()
      self._later(late)
      self._gear(0)
      self._wheel(-6.0)
      self.assertEqual(allowed, self._tx(self._spas(5)), late)

  def test_straighten_only_toward_the_middle(self):
    for sign in (-1, 1):
      for wheel, asked, allowed in ((300.0, 300.0, True), (300.0, 300.1, False), (300.0, 297.5, True), (300.0, 297.4, False), (300.0, 302.5, False),
                                    (45.0, 45.0, True), (45.0, 45.1, False), (44.0, 45.0, True), (43.0, 45.1, False), (0.0, 2.5, True), (0.0, 2.6, False),
                                    (450.0, 450.0, True), (452.0, 450.0, True), (452.0, 452.0, False)):
        self._later()
        self._parked(sign * wheel)
        self.assertEqual(allowed, self._tx(self._spas(5, sign * asked)), (sign, wheel, asked))
      # a foot on the brake allows both ways, as without the option
      self._later()
      self._parked(sign * 300.0)
      self._rx(self._user_brake_msg(True))
      self.assertTrue(self._tx(self._spas(5, sign * 302.5)))

  def test_straighten_from_far_to_the_other_side(self):
    for sign in (-1, 1):
      self._later()
      angle = 420.0
      while angle > -45.0:
        self._later(20000)
        self._parked(sign * angle)
        angle = round(max(angle - 2.5, -45.0), 1)
        self.assertTrue(self._tx(self._spas(5, sign * angle)), (sign, angle))
      self._later(20000)
      self._parked(sign * angle)
      self.assertFalse(self._tx(self._spas(5, sign * (angle - 0.1))))

  def test_straighten_sends_no_false_speed(self):
    self._parked()
    self.assertTrue(self._tx(self._spas(5)))
    self.assertFalse(self._false())

  def test_straighten_only_with_angle_steering(self):
    for param in (HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.SPAS_STRAIGHTEN, HyundaiSafetyFlags.SPAS_TEST | HyundaiSafetyFlags.SPAS_STRAIGHTEN):
      self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, param)
      self.safety.init_tests()
      self._parked()
      self.assertFalse(self._tx(self._spas(5)), param)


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
