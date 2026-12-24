"""WhiskersPilot: the real distance on the car's display (hud_control.realLeadData). Without it the frames are what upstream sends."""
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.hyundai.hyundaican import create_acc_commands
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py

DBC = "hyundai_can_generated"


def sonata() -> CarParams:
  return CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA)


def frames(hud, accel=0.0, stopping=False, enabled=True):
  return create_acc_commands(CANPacker(DBC), enabled, accel, 3.0, 5, hud, 60.0, stopping, False, True, sonata())


def hud_control(**kwargs):
  hud = structs.CarControl.HUDControl()
  hud.leadVisible = True
  hud.leadDistanceBars = 2
  for key, value in kwargs.items():
    setattr(hud, key, value)
  return hud


def read(msgs, name: str, signals: tuple[str, ...]) -> list[float]:
  parser = CANParser(DBC, [(name, 0)], 0)
  parser.update([(1, msgs)])
  return [parser.vl[name][s] for s in signals]


class TestDashDistance(unittest.TestCase):
  def test_off_is_byte_identical(self):
    """Exactly what was sent before the setting existed, whatever else hudControl carries"""
    for visible in (False, True):
      for accel, stopping in ((0.0, False), (-3.0, False), (-0.5, True)):
        msgs = frames(hud_control(leadVisible=visible), accel, stopping)
        packer = CANPacker(DBC)
        old11 = packer.make_can_msg("SCC11", 0, {"MainMode_ACC": 1, "TauGapSet": 2, "VSetDis": 60.0, "AliveCounterACC": 5, "ObjValid": 1,
                                                  "ACC_ObjStatus": 1, "ACC_ObjLatPos": 0, "ACC_ObjRelSpd": 0, "ACC_ObjDist": 1})
        self.assertEqual(msgs[0], old11)
        self.assertEqual(msgs, frames(hud_control(leadVisible=visible, leadDistance=42.0, leadRelSpeed=-3.0), accel, stopping))
        self.assertEqual(read(msgs, "SCC14", ("ObjGap",)), [2 if visible else 0])

  def test_real_lead(self):
    msgs = frames(hud_control(realLeadData=True, leadDistance=27.4, leadRelSpeed=-3.0))
    valid, status, dist, rel = read(msgs, "SCC11", ("ObjValid", "ACC_ObjStatus", "ACC_ObjDist", "ACC_ObjRelSpd"))
    self.assertEqual((valid, status), (1, 1))
    self.assertAlmostEqual(dist, 27.4, delta=0.1)
    self.assertAlmostEqual(rel, -3.0, delta=0.1)
    self.assertEqual(read(msgs, "SCC14", ("ObjGap",)), [4])

  def test_gap_steps(self):
    for distance, gap in ((5.0, 2), (19.9, 2), (20.1, 3), (25.1, 4), (30.1, 5), (150.0, 5)):
      self.assertEqual(read(frames(hud_control(realLeadData=True, leadDistance=distance)), "SCC14", ("ObjGap",)), [gap], distance)

  def test_nothing_ahead(self):
    msgs = frames(hud_control(leadVisible=False, realLeadData=True))
    self.assertEqual(read(msgs, "SCC11", ("ObjValid", "ACC_ObjStatus", "ACC_ObjRelSpd")), [0, 0, 0])
    self.assertAlmostEqual(read(msgs, "SCC11", ("ACC_ObjDist",))[0], 204.6, delta=0.1)
    self.assertEqual(read(msgs, "SCC14", ("ObjGap",)), [0])

  def test_braking_and_stopping_keep_the_close_object(self):
    hud = hud_control(realLeadData=True, leadDistance=40.0, leadRelSpeed=-8.0)
    for accel, stopping in ((-1.0, False), (-3.5, False), (0.0, True)):
      self.assertEqual(frames(hud, accel, stopping), frames(hud_control(), accel, stopping), (accel, stopping))

  def test_out_of_range(self):
    for distance, rel in ((1e9, 1e9), (-5.0, -1e9), (float("inf"), 0.0)):
      read(frames(hud_control(realLeadData=True, leadDistance=distance, leadRelSpeed=rel)), "SCC11", ("ACC_ObjDist",))

  def test_panda_lets_it_through(self):
    safety = libsafety_py.libsafety
    safety.set_safety_hooks(CarParams.SafetyModel.hyundai, HyundaiSafetyFlags.LONG)
    safety.init_tests()
    for hud in (hud_control(realLeadData=True, leadDistance=80.0, leadRelSpeed=5.0), hud_control(realLeadData=True)):
      for address, data, bus in frames(hud):
        if address in (0x420, 0x389):
          self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(address, bus, data)), hex(address))


if __name__ == "__main__":
  unittest.main()
