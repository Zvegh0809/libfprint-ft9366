#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-2.1-or-later
"""
Offline test of the FT9366 command tables (no sensor needed):

1. every table in libfprint/drivers/ft9366/ft9366_seq.h matches
   ft9366_seq.json (bytes, reply length, delay, op, slot);
2. replaying the "init" sequence with ft9366_collect.Sensor.run() against the
   register values the sensor returned in the usbmon recording of the
   Windows driver sends exactly the bytes Windows sent (the dependent writes
   included), then 0x980c = 0x0600;
3. a dependent write without a read right before it, and a restore without
   a save, are refused.

    python3 tools/ft9366/test_seq_ops.py

The vectors below are register values and command bytes only (no image
data), from the recording of 2026-12-08.
"""
import json, os, re, sys, types

HERE = os.path.dirname(os.path.abspath(__file__))
SEQ_H = os.path.join(HERE, "..", "..", "libfprint", "drivers", "ft9366", "ft9366_seq.h")
sys.path.insert(0, HERE)

# ft9366_collect imports pyusb at module level; this test never touches USB
try:
    import usb.core, usb.util  # noqa: F401
except ImportError:
    usb = types.ModuleType("usb")
    usb.core = types.ModuleType("usb.core")
    usb.util = types.ModuleType("usb.util")
    sys.modules.update({"usb": usb, "usb.core": usb.core, "usb.util": usb.util})
import ft9366_collect  # noqa: E402

REPLIES = [
    "04000004", "04000004", "9362", "01", "9362", "04000004",
    "f0", "14", "00", "50", "50", "09bb",
    "0987", "0491", "0000", "0000", "0000", "0020",
    "04bb", "0483", "0208", "0000", "0000", "0444",
    "1ee1", "1ede", "4040", "0f0c", "0007", "0060",
]

EXPECTED = [
    "4c000000", "50000000", "4c5a0100",
    "44800000", "04fb9a8b0001", "09f6c601",
    "08f7c60000", "04fb9a8b0001", "05fa9a840001ffff",
    "4c5a0100", "09f6f103", "09f6f4c0",
    "09f6f4c1", "09f6f4c0", "09f6f4c0",
    "08f7f30000", "09f6f113", "09f6f4c0",
    "09f6f4c1", "09f6f4c0", "09f6f4c0",
    "08f7f30000", "08f79b0000", "05fa9a840001ffff",
    "5aa500", "08f7800000", "a55a00",
    "5aa500", "08f7800000", "a55a00",
    "05fa98010001fcb6", "05fa980000014ffe", "05fa9804000127ca",
    "04fb98060001", "05fa9806000104bb", "04fb980a0001",
    "05fa980a00010483", "04fb980b0001", "05fa980b00010208",
    "05fa9807000118e1", "05fa988700010002", "04fb98050001",
    "05fa980500010000", "04fb98110001", "05fa9811000101fe",
    "04fb9a830001", "05fa9a8300010020", "04fb9a830001",
    "05fa9a8300010060", "09f68ef4", "09f69000",
    "09f69107", "09f692d0", "09f69001",
    "05fa98010001fc9b", "05fa980c00010000", "05fa988100010f0c",
    "05fa9800000107fe", "05fa9804000127c8", "05fa980700011671",
    "05fa980800010801", "05fa988700010005", "04fb98060001",
    "05fa9806000109bb", "04fb980a0001", "05fa980a00010987",
    "04fb980b0001", "05fa980b00010491", "04fb98050001",
    "05fa980500010000", "05fa980d00010384", "04fb98880001",
    "05fa988800010000", "09f69a5a", "04fb80c00001",
    "05fa80c000010444", "04fb80c10001", "05fa80c100011ee1",
    "04fb80c20001", "05fa80c200011ede", "09f69a00",
    "04fb98800001", "05fa988000012d32", "04fb98810001",
    "05fa988100010f8e", "04fb98840001", "05fa988400010003",
    "05fa9a8a000100ff", "04fb9a830001", "05fa9a8300010068",
    "05fa980c00010600",
]

OPS = {"WRITEBACK": "writeback", "SET_BITS": "set", "CLEAR_BITS": "clear",
       "SAVE": "save", "RESTORE": "restore"}


def c_tables():
    text = open(SEQ_H).read()
    tables = {}
    for m in re.finditer(r"static const Ft9366Cmd ft9366_seq_(\w+)\[\] = \{(.*?)\n\};",
                         text, re.S):
        rows = []
        for r in re.finditer(r"\{\s*(\d+),\s*\{([^}]*)\},\s*(\d+),\s*(\d+)"
                             r"(?:,\s*FT9366_OP_(\w+)(?:,\s*(\d+))?)?\s*\}", m.group(2)):
            n, data, inlen, delay, op, slot = r.groups()
            b = bytes(int(x, 16) for x in data.split(","))
            assert len(b) == int(n), f"{m.group(1)}: length field {n} != {len(b)} bytes"
            name = OPS[op] if op else ""
            if op in ("SAVE", "RESTORE"):
                name += f":{slot}"
            rows.append([b.hex(), int(inlen), int(delay), name])
        tables[m.group(1)] = rows
    return tables


def test_tables_match():
    seq = json.load(open(os.path.join(HERE, "ft9366_seq.json")))
    c = c_tables()
    names = sorted(k for k in seq if k != "source")
    assert sorted(c) == names, f"tables differ: C {sorted(c)}, JSON {names}"
    for name in names:
        js = [[e[0], e[1], round(e[3] * 1000), e[4] if len(e) > 4 else ""]
              for e in seq[name]]
        assert c[name] == js, f"{name}: ft9366_seq.h and ft9366_seq.json differ"


class FakeSensor(ft9366_collect.Sensor):
    def __init__(self, seq, replies):
        self.seq, self.saved, self.sent = seq, {}, []
        self.replies = [bytes.fromhex(r) for r in replies]

    def xfer(self, out, inlen=0):
        self.sent.append(out.hex())
        return self.replies.pop(0) if inlen else b""


def test_init_replays_windows():
    seq = json.load(open(os.path.join(HERE, "ft9366_seq.json")))
    s = FakeSensor(seq, REPLIES)
    s.run("init")
    assert not s.replies, "init read fewer registers than recorded"
    for i, (got, want) in enumerate(zip(s.sent, EXPECTED)):
        assert got == want, f"init command {i}: sent {got}, Windows sent {want}"
    assert len(s.sent) == len(EXPECTED)


def test_refusals():
    for bad, msg in ((["05fa98050001000", 0, "", 0, "writeback"], "preceding read"),
                     (["05fa98060001000", 0, "", 0, "restore:0"], "save:0")):
        bad[0] += "0"
        s = FakeSensor({"t": [["4c000000", 0, "", 0], bad]}, [])
        try:
            s.run("t")
        except RuntimeError as e:
            assert msg in str(e), e
        else:
            raise AssertionError(f"'{bad[4]}' was not refused")


if __name__ == "__main__":
    for t in (test_tables_match, test_init_replays_windows, test_refusals):
        t()
        print("ok", t.__name__)
