"""WhiskersPilot: the object list of the Sonata's own camera (camera_objects.py)."""
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car.hyundai.camera_objects import FIRST_ADDR, PLACES
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_interface import RADAR_START_ADDR
from opendbc.car.hyundai.values import CAR, has_camera_objects, use_camera_objects
from opendbc.car import gen_empty_fingerprint

# One moment of a public drive (ddd9fcf7aff9973d, a 2020 Sonata with its own cruise control): the list, the wheel speeds and the radar's SCC11
LIST = ("0e3a7fdb9269f224", "02a283d197f9f47a", "56328f3b91b9f37c", "2f8a847b9a4df352", "0000000000000000", "00000000000c0000", "0000000000080000",
        "0000000000040000", "0000000000000000", "00000000000c0000")
WHL_SPD11, SCC11 = "4c49494944894389", "b01449c8c8116802"
CYCLE = 30_000_000  # ns


def sonata(points: bool = False, model=CAR.HYUNDAI_SONATA):
  fingerprint = gen_empty_fingerprint()
  if points:
    fingerprint[1][RADAR_START_ADDR] = 8
  return CarInterface.get_params(model, fingerprint, [], True, False, False)


class Car:
  """Feeds a RadarInterface at card's 100 Hz"""

  def __init__(self, on: bool = True):
    self.CP = sonata()
    if on:
      assert use_camera_objects(self.CP)
    self.RI = CarInterface.RadarInterface(self.CP)
    self.packer = CANPacker("hyundai_camera_objects_generated")
    self.wheels = CANPacker("hyundai_can_generated")
    self.t = 0

  def frames(self, objects, v: float):
    speeds = {f"WHL_SPD_{wheel}": v * 3.6 for wheel in ("FL", "FR", "RL", "RR")}
    out = [self.wheels.make_can_msg("WHL_SPD11", 0, speeds)]
    if objects is not None:
      objects = [*objects, *([None] * (PLACES - len(objects)))]
      out += [self.packer.make_can_msg(f"CAMERA_OBJECT_{i}", 1, {"ABS_SPEED": -100} if o is None else
                                       {"OBJECT_ID": o[0], "LONG_DIST": o[1], "LAT_DIST": o[2], "ABS_SPEED": o[3]}) for i, o in enumerate(objects)]
    return out

  def run(self, msgs, cycles: int = 1):
    """The last RadarData after so many lists of 30 ms"""
    last = None
    for i in range(3 * cycles):
      self.t += CYCLE // 3
      if (data := self.RI.update([(self.t, msgs if i % 3 == 0 else [])])) is not None:
        last = data
    return last

  def see(self, *objects, v: float = 20.0, cycles: int = 4):
    return self.run(self.frames(objects, v), cycles)


class TestCameraObjects(unittest.TestCase):
  def test_recorded_list(self):
    car = Car()
    msgs = [(0x386, bytes.fromhex(WHL_SPD11), 0), *((FIRST_ADDR + 3 * i, bytes.fromhex(dat), 1) for i, dat in enumerate(LIST))]
    points = car.run(msgs, 2).points
    self.assertEqual([(round(p.dRel, 1), round(p.yRel, 2)) for p in points], [(22.7, 0.15), (4.2, -3.05), (137.9, -12.15), (76.0, -3.55)])

    radar = CANParser("hyundai_can_generated", [("SCC11", 50)], 0)
    radar.update([(1, [(0x420, bytes.fromhex(SCC11), 0)])])
    lead = radar.vl["SCC11"]
    self.assertAlmostEqual(points[0].dRel, lead["ACC_ObjDist"], delta=0.5)
    self.assertAlmostEqual(points[0].vRel, lead["ACC_ObjRelSpd"], delta=0.5)

  def test_signs(self):
    """Left is positive, as in upstream's radar points, and so is a car that drives away"""
    ahead, left = Car().see((1, 30.0, 0.0, 15.0), (2, 50.0, 3.6, 25.0)).points
    self.assertAlmostEqual(ahead.vRel, -5.0, delta=0.1)
    self.assertAlmostEqual(left.vRel, 5.0, delta=0.1)
    self.assertAlmostEqual(left.yRel, 3.6, delta=0.05)

  def test_off(self):
    """Without the setting everything is as upstream does it: empty data at 20 Hz"""
    for on in (False, True):
      car = Car(on)
      msgs = car.frames([(1, 30.0, 0.0, 15.0)], 20.0)
      data = [car.RI.update([(i * CYCLE // 3, msgs)]) for i in range(1, 101)]
      self.assertEqual(sum(d is not None for d in data), 20)
      self.assertEqual({len(d.points) for d in data[10:] if d is not None}, {int(on)})
      self.assertFalse(any(d.errors.canError for d in data if d is not None))

  def test_track_ids(self):
    car = Car()
    first = car.see((7, 30.0, 0.0, 15.0)).points[0].trackId
    self.assertEqual(car.see((9, 60.0, 0.0, 15.0), (7, 29.5, 0.0, 15.0)).points[1].trackId, first, "it only moved to another place in the list")
    ids = {first}
    for change, objects in (("another car took over the number", [(7, 80.0, 0.0, 15.0)]), ("so did one with another speed", [(7, 80.0, 0.0, 25.0)]),
                            ("another number", [(8, 80.0, 0.0, 25.0)])):
      track = car.see(*objects).points[0].trackId
      self.assertNotIn(track, ids, change)
      ids.add(track)
    self.assertEqual(len(car.see().points), 0)
    self.assertNotIn(car.see((8, 80.0, 0.0, 25.0)).points[0].trackId, ids, "it was gone in between")

  def test_missing_messages(self):
    """The list stops, or the wheel speeds do: no points, and no error that would end the drive"""
    lead = (1, 30.0, 0.0, 15.0)
    for stops, msgs in (("list", Car().frames(None, 20.0)), ("both", [])):
      car = Car()
      self.assertEqual(len(car.see(lead).points), 1)
      data = car.run(msgs, 15)
      self.assertEqual((len(data.points), data.errors.canError), (0, False), stops)
      self.assertEqual(len(car.see(lead).points), 1, "and back again")
    car = Car()
    self.assertEqual(len(car.run(car.frames([lead], 20.0)[1:], 10).points), 0, "without the wheel speeds")

  def test_nonsense(self):
    self.assertEqual(len(Car().see((1, 30.0, 0.0, 104.0), (0, 40.0, 0.0, 10.0)).points), 0)

  def test_only_where_it_was_checked(self):
    """Other models use these addresses for something else, and a radar that reports objects itself is better"""
    self.assertTrue(use_camera_objects(sonata()))
    for CP in (sonata(points=True), sonata(model=CAR.HYUNDAI_SONATA_HYBRID), sonata(model=CAR.KIA_NIRO_PHEV), sonata(model=CAR.HYUNDAI_IONIQ_5)):
      flags = int(CP.flags)
      self.assertFalse(use_camera_objects(CP))
      self.assertEqual(CP.flags, flags)
      self.assertFalse(has_camera_objects(CP))


if __name__ == "__main__":
  unittest.main()
