"""WhiskersPilot: the lead of the radar's own cruise as a radar point (radar_lead.py)."""
import unittest

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai.interface import RADAR_INTERCEPTOR_ADDR, CarInterface
from opendbc.car.hyundai.radar_interface import RADAR_START_ADDR
from opendbc.car.hyundai.radar_lead import FIRST_TRACK_ID
from opendbc.car.hyundai.values import CAR, HyundaiFlags, has_radar_lead, radar_moved_to_camera_side, use_camera_objects, use_radar_lead

# from a public drive (ddd9fcf7aff9973d, a 2020 Sonata with its own cruise control): the radar's SCC11
SCC11 = bytes.fromhex("b01449c8c8116802")
AHEAD = 22.8, 0.0, -3.5  # what it says: m, m, m/s


def sonata(wiring: str = "gateway", points: bool = False, long: bool = True, model=CAR.HYUNDAI_SONATA):
  fingerprint = gen_empty_fingerprint()
  fingerprint[0][0x38D] = 8  # FCA11
  if wiring == "gateway":
    fingerprint[0][RADAR_INTERCEPTOR_ADDR] = 8
  if points:
    fingerprint[1][RADAR_START_ADDR] = 8
  CP = CarInterface.get_params(model, fingerprint, [], long, False, False)
  if wiring == "camera":
    assert radar_moved_to_camera_side(CP)
  return CP


class Car:
  """Feeds a RadarInterface at card's 100 Hz, with a radar message every other time"""

  def __init__(self, wiring: str = "gateway", camera: bool = False):
    self.CP = sonata(wiring)
    assert use_radar_lead(self.CP)
    if camera:
      assert use_camera_objects(self.CP)
    self.RI = CarInterface.RadarInterface(self.CP)
    self.packer = CANPacker("hyundai_can_generated")
    self.message, self.bus = ("ESCC", 0) if wiring == "gateway" else ("SCC11", 2)
    self.t = 0

  def raw(self, *frames: bytes | None):
    """Points after these messages"""
    address = 0x2AB if self.message == "ESCC" else 0x420
    points = None
    for dat in frames:
      for i in range(2):
        self.t += 10_000_000
        ret = self.RI.update([(self.t, [(address, dat, self.bus)] if dat is not None and i == 0 else [])])
        if ret is not None:
          self.errors, points = ret.errors, list(ret.points)
    return points

  def lead(self, d: float, side: float = 0.0, v: float = 0.0, valid: int = 1, status: int = 1) -> bytes:
    return self.packer.make_can_msg(self.message, self.bus, {"ObjValid": valid, "ACC_ObjStatus": status, "ACC_ObjDist": d, "ACC_ObjLatPos": -side,
                                                             "ACC_ObjRelSpd": v})[1]


class TestRadarLead(unittest.TestCase):
  def test_only_where_the_radar_stays_on(self):
    for CP, applies in ((sonata("gateway"), True), (sonata("camera"), True), (sonata("stock"), False), (sonata("gateway", points=True), False),
                        (sonata("gateway", long=False), False)):
      flags = CP.flags
      self.assertEqual(use_radar_lead(CP), applies)
      self.assertEqual(CP.flags, flags | HyundaiFlags.RADAR_LEAD if applies else flags)
      self.assertEqual(has_radar_lead(CP), applies)

    # without the setting nothing changes
    for wiring in ("gateway", "camera", "stock"):
      self.assertIsNone(CarInterface.RadarInterface(sonata(wiring)).lead)

  def test_never_applies_to_other_cars(self):
    for model in CAR:
      CP = sonata("stock", model=model)
      self.assertFalse(use_radar_lead(CP), model)

  def test_layout_is_the_radars(self):
    """0x2AB carries bytes 3 to 6 of SCC11 as they are"""
    escc = bytes(2) + bytes([SCC11[2] & 1 | (SCC11[2] >> 6) << 1]) + SCC11[3:7] + bytes(1)
    for wiring, dat in (("gateway", escc), ("camera", SCC11)):
      [point] = Car(wiring).raw(*[dat] * 5)
      for value, expected in zip((point.dRel, point.yRel, point.vRel), AHEAD, strict=True):
        self.assertAlmostEqual(value, expected, places=3, msg=wiring)

  def test_side_is_left_positive(self):
    car = Car()
    [point] = car.raw(*[car.lead(30., side=1.5)] * 5)
    self.assertAlmostEqual(point.yRel, 1.5)

  def test_follows_one_car_with_one_id(self):
    for wiring in ("gateway", "camera"):
      car = Car(wiring)
      ids = {p.trackId for i in range(100) for p in car.raw(car.lead(60. - i * 0.3, v=-15.)) or []}
      self.assertEqual(ids, {FIRST_TRACK_ID})
      # another car is another track
      [point] = car.raw(*[car.lead(12., v=-1.)] * 5)
      self.assertEqual(point.trackId, FIRST_TRACK_ID + 1)

  def test_a_garbled_message_changes_nothing(self):
    car = Car()
    [before] = car.raw(*[car.lead(50., v=-3.)] * 5)
    for garbled in (car.lead(3., v=-40.), bytes(8), b"\xff" * 8, bytes.fromhex("0102030405060708")):
      points = car.raw(garbled, car.lead(50., v=-3.), car.lead(50., v=-3.), car.lead(50., v=-3.))
      self.assertEqual([(p.trackId, p.dRel, p.vRel) for p in points], [(before.trackId, before.dRel, before.vRel)])

  def test_no_lead(self):
    car = Car()
    self.assertEqual(car.raw(*[bytes(8)] * 20), [])  # what the gateway sends without one
    self.assertEqual(len(car.raw(*[car.lead(50.)] * 5)), 1)
    for frames in ([car.lead(0., valid=0, status=0)] * 20, [None] * 20, [car.lead(50., status=0)] * 20):
      car.raw(*[car.lead(50.)] * 5)
      self.assertEqual(car.raw(*frames), [])
      self.assertFalse(car.errors.canError)  # openpilot's camera carries on alone

  def test_next_to_the_cars_camera(self):
    """The radar's version of a car replaces the camera's, other cars stay"""
    car = Car(camera=True)
    objects, wheels = CANPacker("hyundai_camera_objects_generated"), {f"WHL_SPD_{w}": 72.0 for w in ("FL", "FR", "RL", "RR")}
    seen = [{"OBJECT_ID": 5, "LONG_DIST": 43., "ABS_SPEED": 18.}, {"OBJECT_ID": 9, "LONG_DIST": 25., "ABS_SPEED": 22., "LAT_DIST": 3.5}]
    points = None
    for i in range(60):
      msgs = [car.packer.make_can_msg("WHL_SPD11", 0, wheels)]
      if i % 2 == 0:
        msgs.append((0x2AB, car.lead(45., v=-1.5), 0))
      if i % 3 == 0:
        msgs += [objects.make_can_msg(f"CAMERA_OBJECT_{n}", 1, {"ABS_SPEED": -100.0, "LAT_DIST": 0.0} | (seen[n] if n < 2 else {})) for n in range(10)]
      ret = car.RI.update([((i + 1) * 10_000_000, msgs)])
      points = points if ret is None else ret.points
    self.assertEqual([round(p.dRel) for p in points], [45, 25])
    self.assertEqual(len({p.trackId for p in points}), 2)


if __name__ == "__main__":
  unittest.main()
