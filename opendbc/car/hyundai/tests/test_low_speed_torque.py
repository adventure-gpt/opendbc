"""WhiskersPilot: more steering torque at low speed, from the car controller through panda's own checks."""
import unittest
from types import SimpleNamespace

from opendbc.car import Bus, structs
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, CarControllerParams, HyundaiSafetyFlags, allow_low_speed_torque, allow_low_speed_torque_rate, \
                                       allow_steering_lot_test, steer_delta_up, steer_max, steering_lot_test
from opendbc.car.interfaces import get_torque_params
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py


def car(model=CAR.HYUNDAI_SONATA, allow=True) -> CarParams:
  CP = CarInterface.get_non_essential_params(model)
  if allow:
    allow_low_speed_torque(CP)
  return CP


class TestLowSpeedTorque(unittest.TestCase):
  def test_only_this_car(self):
    self.assertTrue(allow_low_speed_torque(car(allow=False)))
    for model in (CAR.HYUNDAI_SONATA_LF, CAR.HYUNDAI_SONATA_HYBRID, CAR.KIA_EV6, CAR.HYUNDAI_ELANTRA_2021):
      CP = car(model, allow=False)
      before = CP.safetyConfigs[-1].safetyParam
      self.assertFalse(allow_low_speed_torque(CP))
      self.assertEqual(CP.safetyConfigs[-1].safetyParam, before)

  def test_steer_max(self):
    for v, most in ((0.0, 409), (15.0, 409), (16.5, 396), (18.0, 384), (40.0, 384)):
      self.assertEqual(steer_max(car(), 384, v), most)
      self.assertEqual(steer_max(car(allow=False), 384, v), 384)
    self.assertEqual(steer_max(car(), 270, 0.0), 270)  # a car with another limit keeps it

  def drive(self, CP: CarParams, speeds: list[float], torque: float) -> list[int]:
    """The torque that is sent, every message past panda."""
    CC = CarController({Bus.pt: "hyundai_can_generated"}, CP)
    safety = libsafety_py.libsafety
    safety.set_safety_hooks(CarParams.SafetyModel.hyundai, CP.safetyConfigs[-1].safetyParam)
    safety.init_tests()
    safety.set_controls_allowed(True)
    out = structs.CarState()
    CS = SimpleNamespace(out=out, lkas11={}, clu11={}, is_metric=False)
    CC.create_can_msgs = lambda apply_steer_req, apply_torque, *_: [CC.packer.make_can_msg("LKAS11", 0, {"CR_Lkas_StrToqReq": apply_torque,
                                                                                                             "CF_Lkas_ActToi": apply_steer_req})]
    sent = []
    for frame, v in enumerate(speeds):
      out.vEgoRaw = out.vEgo = v
      safety.set_timer(frame * 10000)
      address, data, bus = CC.packer.make_can_msg("WHL_SPD11", 0, {"WHL_SPD_%s" % s: v * 3.6 for s in ("FL", "FR", "RL", "RR")})
      safety.safety_rx_hook(libsafety_py.make_CANPacket(address, bus, data))
      control = structs.CarControl(enabled=True, latActive=True, actuators=structs.CarControl.Actuators(torque=torque))
      actuators, msgs = CC.update(control.as_reader() if hasattr(control, "as_reader") else control, CS, 0)
      self.assertTrue(all(safety.safety_tx_hook(libsafety_py.make_CANPacket(a, b, d)) for a, d, b in msgs), (frame, v, actuators.torqueOutputCan))
      sent.append(int(actuators.torqueOutputCan))
    return sent

  def test_panda_agrees_at_every_speed(self):
    speeds = [10.0] * 200 + [10.0 + i * 0.03 for i in range(400)] + [22.0 - i * 0.05 for i in range(400)]  # speeding up with 3 m/s^2, braking with 5
    most = CarControllerParams.STEER_MAX_LOW_SPEED[1][0] / 384
    for sign in (1, -1):
      sent = self.drive(car(), speeds, sign * most)
      self.assertEqual(sent[199], sign * 409)
      self.assertEqual(sent[599], sign * 384)
      self.assertEqual(sent[-1], sign * 409)
      self.assertEqual(max(map(abs, self.drive(car(allow=False), speeds, sign * most))), 384)

  def test_an_ordinary_request_is_the_same(self):
    speeds = [12.0] * 300
    self.assertEqual(self.drive(car(), speeds, 0.6), self.drive(car(allow=False), speeds, 0.6))

  def test_the_flag_is_what_panda_reads(self):
    self.assertTrue(car().safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.LOW_SPEED_TORQUE)


class TestLowSpeedTorqueRate(unittest.TestCase):
  drive = TestLowSpeedTorque.drive

  def car(self, more_torque=False):
    CP = car(allow=more_torque)
    self.assertTrue(allow_low_speed_torque_rate(CP))
    return CP

  def test_only_this_car(self):
    for model in (CAR.HYUNDAI_SONATA_LF, CAR.HYUNDAI_SONATA_HYBRID, CAR.KIA_EV6):
      self.assertFalse(allow_low_speed_torque_rate(car(model, allow=False)))
    for v, rate in ((0., 4), (14.9, 4), (15., 3), (30., 3)):
      self.assertEqual(steer_delta_up(self.car(), 3, v), rate)
      self.assertEqual(steer_delta_up(car(), 3, v), 3)

  def test_full_torque_sooner(self):
    usual, faster = self.drive(car(allow=False), [8.] * 150, 1.), self.drive(self.car(), [8.] * 150, 1.)
    self.assertEqual((usual.index(384), faster.index(384)), (127, 95))
    self.assertEqual(self.drive(car(allow=False), [20.] * 150, 1.), self.drive(self.car(), [20.] * 150, 1.))  # the same at speed

  def test_panda_agrees_at_every_speed(self):
    # hard steps from side to side, past 15 and 16 m/s in both directions
    speeds = [12. + i * 0.03 for i in range(250)] + [19.5 - i * 0.06 for i in range(250)]
    for more_torque in (False, True):
      for torque in (1., -1.):
        self.drive(self.car(more_torque), speeds, torque)

  def test_within_the_jerk_limit_of_every_car(self):
    # what test_lateral_limits.py asks of the usual rates, without its tolerance
    most_accel = get_torque_params()[CAR.HYUNDAI_SONATA]["MAX_LAT_ACCEL_MEASURED"]
    self.assertLess(CarControllerParams.STEER_DELTA_UP_LOW_SPEED / 384 * 100 * most_accel, 2.5)


class TestSteeringLotTest(unittest.TestCase):
  drive = TestLowSpeedTorque.drive

  def test_only_this_car(self):
    for model in (CAR.HYUNDAI_SONATA_LF, CAR.HYUNDAI_SONATA_HYBRID, CAR.KIA_EV6):
      CP = car(model, allow=False)
      self.assertFalse(allow_steering_lot_test(CP) or steering_lot_test(CP))
    self.assertFalse(steering_lot_test(car()))

  def test_panda_agrees_with_every_step_at_every_speed(self):
    speeds = [2.7] * 200 + [2.7 + i * 0.03 for i in range(450)] + [16.2 - i * 0.05 for i in range(280)]
    for rate in (False, True):
      for step in (409, 432, 456, 480, 512):
        for sign in (1, -1):
          CP = car()
          self.assertTrue(allow_steering_lot_test(CP) and steering_lot_test(CP))
          if rate:
            allow_low_speed_torque_rate(CP)
          sent = self.drive(CP, speeds, sign * step / 384)
          self.assertEqual((sent[199], sent[649], sent[-1]), (sign * step, sign * 384, sign * step))


if __name__ == "__main__":
  unittest.main()
