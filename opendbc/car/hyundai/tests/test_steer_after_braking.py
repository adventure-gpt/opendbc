"""WhiskersPilot: what the car hears after the driver's brake with "steer after braking": that the cruise control is off, and steering all the same."""
import unittest

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags, HyundaiSafetyFlags, allow_steer_after_braking, steers_after_braking


def sonata(option: bool = True, long: bool = True):
  CP = CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA)
  CP.openpilotLongitudinalControl = long
  if option:
    allow_steer_after_braking(CP)
  return CP


class Drive:
  def __init__(self, CP):
    self.CI = CarInterface(CP)
    self.CI.update([])  # so that it has the camera's last message
    self.controller = CarController(DBC[CP.carFingerprint], CP)
    self.parser = CANParser(DBC[CP.carFingerprint][Bus.pt], [("SCC12", 0), ("SCC14", 0), ("SCC11", 0), ("LKAS11", 0)], 0)
    self.t = 0

  def step(self, brake=False, gas=False, long_active=True, enabled=True):
    """The car's cruise mode in SCC12 and SCC14, the set speed it shows and the torque"""
    self.CI.CS.out = structs.CarState(brakePressed=brake, gasPressed=gas, vEgo=15., vEgoRaw=15.)
    CC = structs.CarControl(enabled=enabled, latActive=enabled and not brake, longActive=long_active)
    CC.actuators.torque = 0.2
    CC.hudControl.setSpeed = 20.
    CC.cruiseControl.override = enabled and not long_active
    for _ in range(2):  # SCC goes out with every other step
      self.t += 10_000_000
      _, sends = self.controller.update(CC.as_reader(), self.CI.CS, self.t)
      self.parser.update([(self.t, sends)])
    vl = self.parser.vl
    return int(vl["SCC12"]["ACCMode"]), int(vl["SCC14"]["ACCMode"]), int(vl["SCC11"]["VSetDis"]), int(vl["LKAS11"]["CR_Lkas_StrToqReq"])


class TestSteerAfterBraking(unittest.TestCase):
  def test_flag(self):
    self.assertTrue(steers_after_braking(sonata()))
    self.assertFalse(steers_after_braking(sonata(option=False)))
    self.assertFalse(steers_after_braking(sonata(long=False)))
    self.assertFalse(sonata(long=False).safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.STEER_AFTER_BRAKING)
    CP = sonata(option=False)
    CP.flags |= HyundaiFlags.CANFD.value
    self.assertFalse(allow_steer_after_braking(CP))

  def test_the_car_hears_that_the_cruise_is_off(self):
    drive = Drive(sonata())
    self.assertEqual(drive.step()[:2], (1, 1))
    for brake in (True, True, False, False):
      scc12, scc14, shown, torque = drive.step(brake=brake, long_active=False)
      self.assertEqual((scc12, scc14, shown), (0, 4, 0))
      self.assertEqual(torque > 0, not brake)
    self.assertEqual(drive.step(gas=True, long_active=False)[:2], (0, 4), "the gas while only steering doesn't bring the cruise back")
    self.assertEqual(drive.step()[:2], (1, 1), "Set or Resume does")

  def test_the_option_comes_after_the_controller(self):
    # as in card. The car was told 2 through every braking then, and opened the throttle against the driver's brake
    CP = sonata(option=False)
    drive = Drive(CP)
    allow_steer_after_braking(CP)
    drive.step()
    for brake in (True, True, False):
      self.assertEqual(drive.step(brake=brake, long_active=False)[:2], (0, 4))

  def test_a_short_tap_of_the_brake(self):
    # openpilot's answer to the pedal comes when the foot is off again
    for tap in (1, 2, 3):
      for late in (0, 1, 3):
        drive = Drive(sonata())
        drive.step()
        for _ in range(tap):
          drive.step(brake=True)
        for _ in range(late):
          self.assertEqual(drive.step()[:2], (1, 1))
        for _ in range(30):
          self.assertEqual(drive.step(long_active=False)[:2], (0, 4), (tap, late))
        self.assertEqual(drive.step()[:2], (1, 1))

  def test_the_gas_is_as_it_was(self):
    drive = Drive(sonata())
    drive.step()
    self.assertEqual(drive.step(gas=True, long_active=False)[:2], (2, 2))

  def test_without_the_option(self):
    drive = Drive(sonata(option=False))
    drive.step()
    self.assertEqual(drive.step(brake=True, long_active=False)[:2], (0, 4))
    self.assertEqual(drive.step(enabled=False, long_active=False)[:2], (0, 4))


if __name__ == "__main__":
  unittest.main()
