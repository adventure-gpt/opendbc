"""WhiskersPilot: the car that the front radar's own cruise control would follow.

Only for a car whose radar stays on next to openpilot longitudinal (KEEP_RADAR). openpilot then sends SCC11 to the car itself, and the radar's SCC11,
with its lead, is held back. It still arrives here:
  * behind a gateway, inside 0x2AB. sunnypilot's ESCC started that: bytes 3 to 6 are those of the radar's SCC11, and ObjValid and ObjStatus sit next to
    them. WhiskersPilot's gateway does the same.
  * with the radar on the camera side of the harness, as SCC11 on bus 2.

It is one object, picked by the radar, with its speed measured directly. On the one public Sonata with ESCC and radar points it was the radar's own point
to within 1 m in 9 of 10 cases, and 0.1 m/s. Its side is positive to the right, unlike a RadarPoint's.

ESCC is known to garble a 0x2AB now and then, so a lead has to look the same twice before it counts.
"""
from __future__ import annotations  # RadarPoint is no class that "| None" works on

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai.values import DBC, HyundaiFlags

FIRST_TRACK_ID = 1_000_000  # clear of the camera's
MAX_AGE = 0.2e9             # ns
STEP = 2.0, 2.0             # m and m/s between two messages, 20 ms
OTHER_CAR = 5.0, 4.0        # m and m/s since the last good one


class RadarLead:
  def __init__(self, CP: structs.CarParams):
    self.message, bus = ("SCC11", 2) if CP.flags & HyundaiFlags.CAMERA_SCC else ("ESCC", 0)
    self.parser = CANParser(DBC[CP.carFingerprint][Bus.pt], [(self.message, 50)], bus)
    self.address = self.parser.dbc.name_to_msg[self.message].address
    self.last: tuple[float, float, float] | None = None  # as in the last message, distance, side and speed
    self.point: structs.RadarData.RadarPoint | None = None
    self.next_track_id = FIRST_TRACK_ID
    self.now = self.updated_at = 0

  def update(self, can_strings) -> None:
    if can_strings:
      self.now = can_strings[-1][0]
    if self.address in self.parser.update(can_strings):
      seen = self.parser.vl_all[self.message]
      signals = ("ObjValid", "ACC_ObjStatus", "ACC_ObjDist", "ACC_ObjLatPos", "ACC_ObjRelSpd")
      for valid, status, d_rel, side, v_rel in zip(*(seen[s] for s in signals), strict=True):
        self._read((d_rel, -side, v_rel) if valid and status and 0.5 < d_rel < 200.0 and abs(v_rel) < 70.0 else None)

  def _read(self, lead: tuple[float, float, float] | None) -> None:
    before, self.last = self.last, lead
    if lead is None or before is None or abs(lead[0] - before[0]) > STEP[0] or abs(lead[2] - before[2]) > STEP[1]:
      return  # what counted before still does until it is too old
    point = structs.RadarData.RadarPoint()
    point.dRel, point.yRel, point.vRel = lead
    if (known := self.current()) is not None and abs(known.dRel - point.dRel) < OTHER_CAR[0] and abs(known.vRel - point.vRel) < OTHER_CAR[1]:
      point.trackId = known.trackId
    else:
      point.trackId = self.next_track_id
      self.next_track_id += 1
    self.point, self.updated_at = point, self.now

  def current(self) -> structs.RadarData.RadarPoint | None:
    return self.point if self.now - self.updated_at < MAX_AGE else None


def with_radar_lead(points: list[structs.RadarData.RadarPoint], lead: structs.RadarData.RadarPoint | None) -> list[structs.RadarData.RadarPoint]:
  """The camera's objects and the radar's lead, without the camera's version of the same car: the radar measures better"""
  if lead is None:
    return points
  return [lead] + [p for p in points if abs(p.dRel - lead.dRel) > max(3.0, 0.1 * lead.dRel) or abs(p.vRel - lead.vRel) > 3.0 or abs(p.yRel - lead.yRel) > 2.0]
