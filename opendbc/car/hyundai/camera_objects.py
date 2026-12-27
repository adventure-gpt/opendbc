"""WhiskersPilot: the cars that the 2020 Sonata's own front camera sees.

The car's bus 1 carries a list of up to ten objects, 33 times a second. It is most likely the factory camera's report to the front radar: it keeps
coming while the radar is silenced for openpilot longitudinal, it tells cars from people, and its distances drift like a camera's. It was on all 40
Sonatas in public logs, also on those whose radar doesn't report objects of its own (RADAR_TRACK_*).

Against the lead of the radar's own cruise control in those logs, its speed is within about 0.7 m/s in 8 of 10 cases and 0.3 s behind. Its distance
is within 1 m up to 60 m, and about 5% short at 100 m. It rarely has a standing car from further away than 60 m.

Other models send the same addresses with another layout, so only use it where it was checked: see use_camera_objects() in values.py.
Prior art: the layout was published as "radar tracks" by TheGoldenV in sunnypilot/opendbc#541. This is a new implementation, checked against public logs.
"""
from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.values import DBC

PLACES = 10
FIRST_ADDR = 0x238
LAST_ADDR = FIRST_ADDR + 3 * (PLACES - 1)  # sent last, so that a list is complete with it
MAX_AGE = 0.25e9     # ns
OTHER_CAR = 5.0, 4.0  # m and m/s in 30 ms. The camera reuses its numbers, and now and then thinks again about an object
MAX_SPEED = 70.0     # m/s


class CameraObjects:
  def __init__(self, CP: structs.CarParams):
    self.objects = CANParser("hyundai_camera_objects_generated", [(FIRST_ADDR + 3 * i, 33) for i in range(PLACES)], 1)
    self.car = CANParser(DBC[CP.carFingerprint][Bus.pt], [("WHL_SPD11", 50)], 0)
    self.speed_factor = CV.KPH_TO_MS * CP.wheelSpeedFactor / 4
    self.points: dict[int, structs.RadarData.RadarPoint] = {}  # by the camera's number for the object
    self.next_track_id = 0
    self.now = self.updated_at = 0

  def update(self, can_strings) -> None:
    self.car.update(can_strings)
    updated = self.objects.update(can_strings)
    if can_strings:
      self.now = can_strings[-1][0]
    if LAST_ADDR in updated:
      self._read_list()

  def _fresh(self, parser: CANParser, message: str | int, signal: str) -> bool:
    at = parser.ts_nanos[message][signal]
    return at > 0 and self.now - at < MAX_AGE

  def _read_list(self) -> None:
    points: dict[int, structs.RadarData.RadarPoint] = {}
    if self._fresh(self.car, "WHL_SPD11", "WHL_SPD_FL"):
      v_ego = sum(self.car.vl["WHL_SPD11"][f"WHL_SPD_{wheel}"] for wheel in ("FL", "FR", "RL", "RR")) * self.speed_factor
      for addr in range(FIRST_ADDR, LAST_ADDR + 1, 3):
        msg = self.objects.vl[addr]
        number = int(msg["OBJECT_ID"])
        if number == 0 or abs(msg["ABS_SPEED"]) > MAX_SPEED or not self._fresh(self.objects, addr, "OBJECT_ID"):
          continue
        point = structs.RadarData.RadarPoint()
        point.dRel, point.yRel, point.vRel = msg["LONG_DIST"], msg["LAT_DIST"], msg["ABS_SPEED"] - v_ego
        before = self.points.get(number)
        if before is not None and abs(point.dRel - before.dRel) < OTHER_CAR[0] and abs(point.vRel - before.vRel) < OTHER_CAR[1]:
          point.trackId = before.trackId
        else:
          point.trackId = self.next_track_id
          self.next_track_id += 1
        points[number] = point
    self.points, self.updated_at = points, self.now

  def current(self) -> list[structs.RadarData.RadarPoint]:
    """Nothing when the list stops coming. That is no error: openpilot's own camera carries on alone, as without this."""
    return list(self.points.values()) if self.now - self.updated_at < MAX_AGE else []
