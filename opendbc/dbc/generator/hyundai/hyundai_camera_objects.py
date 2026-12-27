#!/usr/bin/env python3
"""WhiskersPilot: the list of cars and people that the 2020 Sonata's own front camera sends on bus 1, see car/hyundai/camera_objects.py.

Every one of the ten places also has two more messages, 0x239 and 0x23A + 3n, with the object's age and heading. Nothing here needs them.
"""

FIRST_ADDR = 0x238
PLACES = 10


def generate():
  parts = ['VERSION ""\n\nNS_ :\n\nBS_:\n\nBU_: XXX\n']
  for i in range(PLACES):
    parts.append(f"""
BO_ {FIRST_ADDR + 3 * i} CAMERA_OBJECT_{i}: 8 XXX
 SG_ LONG_DIST : 7|12@0+ (0.1,0) [0|409.5] "m" XXX
 SG_ CLASS : 10|3@0+ (1,0) [0|7] "" XXX
 SG_ LAT_DIST : 23|12@0+ (-0.05,102.4) [-102.35|102.4] "m" XXX
 SG_ ABS_SPEED : 39|12@0+ (0.05,-100) [-100|104.75] "m/s" XXX
 SG_ COUNTER : 43|2@0+ (1,0) [0|3] "" XXX
 SG_ LAT_SPEED : 41|10@0+ (-0.05,25) [-26.15|25] "m/s" XXX
 SG_ OBJECT_ID : 62|6@0+ (1,0) [0|63] "" XXX
""")
  return {"hyundai_camera_objects.dbc": "".join(parts)}
