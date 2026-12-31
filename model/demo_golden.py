#!/usr/bin/env python3
"""Doi chieu demo loc anh voi golden model numpy (doc lap voi demo.c).

Doc anh vao tu sw_test/demo/demo.hex, tinh bo loc bang conv_golden.conv_ref (bit-exact),
so voi bo nho hien thi va (neu co) khung hinh chup o chan VGA do sim/tb_vga_demo.v ghi ra.
    python3 model/demo_golden.py build/demo
"""
import glob
import os
import re
import sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import conv_golden as g  # noqa: E402

SX = np.array([[-1, 0, 1], [-2, 0, 2], [-1, 0, 1]])
C1 = np.array([[0, 0, 0], [0, 1, 0], [0, 0, 0]])
BLUR = ([(0, 0, np.outer([1, 2, 1], [1, 2, 1]))], 0, 4, False)
# moi lop: ([(kenh vao, kenh ra, kernel)], bias, shift, relu)
FILTERS = [
    [([(0, 0, SX), (0, 1, -SX), (0, 2, SX.T), (0, 3, -SX.T)], 0, 3, True),
     ([(c, 0, 3 * C1) for c in range(4)], -128, 0, False)],
    [([(0, 0, SX)], 0, 2, False)],
    [([(0, 0, SX.T)], 0, 2, False)],
    [([(0, 0, 9 * C1 - 1)], -128, 0, False)],
    [([(0, 0, np.array([[0, -1, 0], [-1, 5, -1], [0, -1, 0]]))], 0, 0, False)],
    [BLUR] * 3,
    [([(0, 0, np.array([[-1, -1, 0], [-1, 1, 1], [0, 1, 1]]))], 0, 0, False)],
    [([(0, 0, -C1)], -1, 0, False)],
]


def apply(img, layers):
    """img: uint8 [64, 64] -> uint8 [64, 64] (vien den) nhu tren man hinh."""
    X = np.zeros((64, 64, 16), dtype=np.int8)
    X[:, :, 0] = img.astype(int) - 128
    for conns, bias, shift, relu in layers:
        W = np.zeros((9, 16, 16), dtype=np.int8)
        for i, o, k in conns:
            W[:, i, o] = k.reshape(-1)
        nout = 1 + max(o for _, o, _ in conns)
        b = np.where(np.arange(16) < nout, bias, 0)
        X = g.conv_ref(X, W, b, [1] * 16, [shift] * 16, False, relu)
    m = (64 - X.shape[0]) // 2
    out = np.zeros((64, 64), dtype=np.uint8)
    out[m:64 - m, m:64 - m] = X[:, :, 0].astype(int) + 128
    return out


def readhex(p):
    return [int(x, 16) for x in re.sub(r"//.*|@\S+", "", open(p).read()).split()]


def main():
    d = sys.argv[1] if len(sys.argv) > 1 else "build/demo"
    mem = b"".join(w.to_bytes(4, "little") for w in readhex("sw_test/demo/demo.hex"))
    files, bad, nv = sorted(glob.glob(os.path.join(d, "fb_*.hex"))), 0, 0
    for p in files:
        im, fi = map(int, re.findall(r"fb_(\d)_(\d)", p)[0])
        img = np.frombuffer(mem[0x4000 + 4096 * im:0x5000 + 4096 * im], np.uint8).reshape(64, 64) ^ 0x80
        exp = apply(img, FILTERS[fi])
        fb = np.array(readhex(p), dtype=np.uint8).reshape(2, 64, 64)
        e = int((fb[0] != img).sum() + (fb[1] != exp).sum())
        v = p.replace("fb_", "vga_").replace(".hex", ".ppm")
        if os.path.exists(v):
            nv += 1
            s = np.array(open(v).read().split()[4:], dtype=int).reshape(480, 640, 3)
            for x0, ref in ((32, img), (352, exp)):
                e += int((s[60:316, x0:x0 + 256] != np.kron(ref, np.ones((4, 4), int))[:, :, None]).sum())
        if e:
            print("  LECH anh %d loc %d: %d" % (im, fi, e))
            bad += 1
    print("== demo_golden: %d to hop khop golden model, %d lech (%d khung VGA) ==" % (len(files) - bad, bad, nv))
    sys.exit(1 if bad or not files else 0)


if __name__ == "__main__":
    main()
