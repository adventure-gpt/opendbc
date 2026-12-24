"""WhiskersPilot: the set-speed presses of the opt-in safety flag, through panda's own checks."""
import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, Buttons, HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py

SPEED = 20.0  # m/s the cruise is set to


def controller(flag: int) -> CarController:
  CP = CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA)
  CP.safetyConfigs[-1].safetyParam |= int(flag)
  CC = CarController({Bus.pt: "hyundai_can_generated"}, CP)
  CC.frame = 1000
  return CC


def state(enabled=True, gas=False, brake=False, events=()):
  out = structs.CarState()
  out.cruiseState.enabled, out.cruiseState.speed = enabled, SPEED
  out.gasPressed, out.brakePressed = gas, brake
  out.buttonEvents = list(events)
  clu11 = {s: 0 for s in ("CF_Clu_CruiseSwState", "CF_Clu_CruiseSwMain", "CF_Clu_SldMainSW", "CF_Clu_ParityBit1", "CF_Clu_VanzDecimal",
                          "CF_Clu_Vanz", "CF_Clu_SPEED_UNIT", "CF_Clu_DetentOut", "CF_Clu_RheostatLevel", "CF_Clu_CluInfo",
                          "CF_Clu_AmpInfo", "CF_Clu_AliveCnt1")}
  return SimpleNamespace(out=out, clu11=clu11, is_metric=False)


class TestSetSpeedPresses(unittest.TestCase):
  def buttons(self, msgs) -> set[int]:
    return {m[1][0] & 0x7 for m in msgs}

  def test_down_and_up(self):
    for target, button in ((SPEED - 5, Buttons.SET_DECEL), (SPEED + 5, Buttons.RES_ACCEL)):
      self.assertEqual(self.buttons(controller(HyundaiSafetyFlags.SET_SPEED_BUTTONS).set_speed_presses(target, state())), {button})

  def test_quiet(self):
    for target, kwargs in ((0.0, {}), (SPEED, {}), (10.0, {"enabled": False}), (10.0, {"gas": True}), (10.0, {"brake": True})):
      self.assertEqual(controller(HyundaiSafetyFlags.SET_SPEED_BUTTONS).set_speed_presses(target, state(**kwargs)), [], (target, kwargs))
    self.assertEqual(controller(0).set_speed_presses(10.0, state()), [])
    pressed = [structs.CarState.ButtonEvent(type="decelCruise", pressed=True)]
    self.assertEqual(controller(HyundaiSafetyFlags.SET_SPEED_BUTTONS).set_speed_presses(10.0, state(events=pressed)), [])

  def test_one_press_at_a_time(self):
    CC = controller(HyundaiSafetyFlags.SET_SPEED_BUTTONS)
    self.assertTrue(CC.set_speed_presses(10.0, state()))
    CC.frame += 10
    self.assertFalse(CC.set_speed_presses(10.0, state()))
    CC.frame += 50
    self.assertTrue(CC.set_speed_presses(10.0, state()))

  def test_panda_allows_it_only_with_the_flag(self):
    CC = controller(HyundaiSafetyFlags.SET_SPEED_BUTTONS)
    msgs = CC.set_speed_presses(10.0, state())
    packer = CANPacker("hyundai_can_generated")
    safety = libsafety_py.libsafety
    for flag, allowed in ((0, False), (HyundaiSafetyFlags.SET_SPEED_BUTTONS, True)):
      safety.set_safety_hooks(CarParams.SafetyModel.hyundai, flag)
      safety.init_tests()
      safety.set_controls_allowed(True)
      address, data, bus = packer.make_can_msg("SCC12", 0, {"ACCMode": 1})
      safety.safety_rx_hook(libsafety_py.make_CANPacket(address, bus, data))
      address, data, bus = msgs[0]
      self.assertEqual(safety.safety_tx_hook(libsafety_py.make_CANPacket(address, bus, data)), allowed)


if __name__ == "__main__":
  unittest.main()
