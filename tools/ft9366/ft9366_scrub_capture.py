#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-2.1-or-later
"""
Replace the finger frames of an FT9366 umockdev recording with a generated
stripe pattern, so that no fingerprint is published. The background frames
and the protocol stay real.

    python3 tools/ft9366/ft9366_scrub_capture.py tests/ft9366/capture.pcapng

Fail-closed: the first five valid frames must be the calibration background
(all alike); EVERY valid frame after them is replaced, and if any of those
looks like an empty sensor (a light touch cannot be told apart from it), the
tool stops without writing anything. All-zero frames (the sensor's "finger
resting" answer) are not images and stay.

The file is rewritten in place (same size, only image payloads change), and
the capture.png next to it, which create-driver-test.py made from the real
image, is deleted. Regenerate it from the scrubbed recording with the
command printed at the end.
"""
import math, os, struct, sys

W, H = 64, 80
RAW_LEN = W * H * 2
X0, Y0 = 2, 3                  # crop, see ft9366_image.h
BG_FRAMES = 5                  # calibration frames, see ft9366.c
BG_TOL = 60                    # RMS counts: frames closer than this look alike
BG_VALID_MIN = 1000
# stripes: ridge spacing ~8.7 px, 37 degrees, depth 350 +- 200 counts
PERIOD, ANGLE, DEPTH, AMPL = 8.7, math.radians(37), 350.0, 200.0


def image_payloads(data):
    """Yield the offset of every completed bulk-IN image transfer."""
    if data[8:12] != b"\x4d\x3c\x2b\x1a":
        sys.exit("not a little-endian pcapng file")
    i = 0
    linktype = {}
    nif = 0
    while i + 12 <= len(data):
        btype, blen = struct.unpack_from("<II", data, i)
        if blen < 12:
            sys.exit("malformed pcapng block")
        body = i + 8
        if btype == 1:                                   # interface
            linktype[nif] = struct.unpack_from("<H", data, body)[0]
            nif += 1
        elif btype == 6:                                 # enhanced packet
            iface, _th, _tl, cap, _orig = struct.unpack_from("<IIIII", data, body)
            pkt = body + 20
            if linktype.get(iface) == 220 and cap >= 64:  # usbmon, mmapped
                typ, xfer, ep = struct.unpack_from("<cBB", data, pkt + 8)
                dlen = struct.unpack_from("<I", data, pkt + 36)[0]
                if typ == b"C" and xfer == 3 and ep == 0x82 and dlen == RAW_LEN:
                    if cap < 64 + RAW_LEN:
                        sys.exit("image payload truncated in the capture")
                    yield pkt + 64
        i += blen


def frame(data, off):
    return struct.unpack_from(">%dH" % (W * H), data, off)


def rms(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)) / len(a))


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    path = sys.argv[1]
    data = bytearray(open(path, "rb").read())
    offs = list(image_payloads(data))
    frames = [frame(data, o) for o in offs]
    valid = [k for k, f in enumerate(frames) if sum(f) / len(f) >= BG_VALID_MIN]

    if len(valid) < BG_FRAMES + 1:
        sys.exit(f"expected {BG_FRAMES} background frames and at least one finger "
                 f"frame, found {len(valid)} valid frame(s). Nothing written.")
    bg, finger = valid[:BG_FRAMES], valid[BG_FRAMES:]
    ref = frames[bg[0]]
    if any(rms(frames[k], ref) > BG_TOL for k in bg[1:]):
        sys.exit("the first frames are not all background: the sensor was touched "
                 "during calibration. Record again, touching the sensor only about "
                 "2 s after the prompt. Nothing written.")
    near = [k for k in finger if rms(frames[k], ref) <= BG_TOL]
    if near:
        sys.exit(f"frame(s) {near} after calibration look like an empty sensor; a "
                 "light touch cannot be told apart from it. Record again, pressing "
                 "the fingertip firmly. Nothing written.")

    avg = [sum(frames[k][j] for k in bg) / len(bg) for j in range(W * H)]
    c, s = math.cos(ANGLE), math.sin(ANGLE)
    out = []
    for y in range(H):
        for x in range(W):
            v = avg[y * W + x]
            if X0 <= x < W - X0 and y >= Y0:
                v -= DEPTH + AMPL * math.cos(2 * math.pi * (x * c + y * s) / PERIOD)
            out.append(min(4095, max(0, round(v))))
    stripes = struct.pack(">%dH" % (W * H), *out)
    for k in finger:
        data[offs[k]:offs[k] + RAW_LEN] = stripes

    open(path, "wb").write(data)
    print(f"{len(frames)} frames: {len(bg)} background, {len(finger)} finger "
          f"frame(s) replaced, {len(frames) - len(valid)} empty")

    tdir = os.path.dirname(path)
    png = os.path.join(tdir, "capture.png")
    if os.path.exists(png):
        os.remove(png)
        print(f"deleted {png} (made from the real image)")

    dev = os.path.join(tdir, "device")
    if os.path.exists(dev):
        syspath = "/sys" + open(dev).readline().strip()[3:]
        print("\nNow regenerate the reference image from the scrubbed recording\n"
              "(FP_DEVICE_EMULATION=1 as in meson test: no template key is needed):\n"
              f"  FP_DEVICE_EMULATION=1 meson devenv -C build -w . umockdev-run "
              f"-d {dev} -p {syspath}={path} -- python3 tests/capture.py {png}\n"
              "(use your build directory for 'build')")


if __name__ == "__main__":
    main()
