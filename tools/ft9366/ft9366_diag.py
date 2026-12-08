#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-2.1-or-later
"""
FT9366 hardware check: prints empty-sensor frame statistics and the
finger-detect level (0x80b8) with and without a finger. Saves NO images.

Healthy sensor: background mean about 2400-2600, finger level above 0x0200
without a finger and below 0x0124 with one. All-zero frames with the level
stuck near 0x00a0 mean the sensor lost its cold-start init (try --init).

    sudo systemctl stop fprintd
    sudo python3 ft9366_diag.py           # wake only
    sudo python3 ft9366_diag.py --init    # full Windows cold-start init first
"""
import json, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ft9366_collect import Sensor, CMD_READ_ID, RAW_LEN

HERE = os.path.dirname(os.path.abspath(__file__))
seq = json.load(open(os.path.join(HERE, "ft9366_seq.json")))


def stats(raw):
    v = [int.from_bytes(raw[i:i + 2], "big") for i in range(0, RAW_LEN, 2)]
    nz = sum(1 for x in v if x)
    return f"mean {sum(v) / len(v):7.1f}  min {min(v):5d}  max {max(v):5d}  nonzero {nz}/{len(v)}"


s = Sensor(seq)
try:
    if "--init" in sys.argv:
        s.run("init")
        print("cold-start init sent")
    s.run("wake")
    print("chip id:", s.xfer(CMD_READ_ID, 2).hex())
    print("\n1) Do NOT touch the sensor")
    time.sleep(1.0)
    for k in range(5):
        print(f"   frame {k + 1}: {stats(s.read_image())}")
    print("   finger-detect level (no finger): "
          + ", ".join(f"0x{s.finger_level():04x}" for _ in range(3)))

    # no frame here: read_image() does not follow the driver's capture path,
    # so a frame read with a finger on the sensor is not meaningful
    print("\n2) Put your finger on the sensor and KEEP it there (5 s)...")
    time.sleep(5)
    print("   finger-detect level (finger): "
          + ", ".join(f"0x{s.finger_level():04x}" for _ in range(3)))
    print("\nLift your finger. Done.")
finally:
    s.close()
