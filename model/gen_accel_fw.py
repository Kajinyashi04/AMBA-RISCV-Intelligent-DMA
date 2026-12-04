#!/usr/bin/env python3
"""Sinh sw_test/accel/conv_data.h cho firmware do cau hinh A / B / C.

SMALL: anh 3x3 khong padding (1 diem ra) cho ca 3 cau hinh; CPU tu tinh qua cham de chay anh lon
BIG  : anh 32x32x16 padding same + ReLU, bai toan chuan cua tai lieu (chi B va C)
Moi ca gom stream vao dung dinh dang accelerator va stream ra mong doi tu golden model.
"""
import os
import sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import conv_golden as g  # noqa: E402


def emit(f, name, words):
    f.write("static const uint32_t %s[%d] __attribute__((aligned(4))) = {\n" % (name, len(words)))
    for i in range(0, len(words), 8):
        f.write("    " + ", ".join("0x%08x" % int(w) for w in words[i:i + 8]) + ",\n")
    f.write("};\n")


def case(f, tag, H, W, pad, relu, seed):
    rng = np.random.default_rng(seed)
    X, Wt, bias, M, S = g.random_case(rng, H, W)
    O = g.conv_ref(X, Wt, bias, M, S, pad, relu)
    sin, sout = g.pack_stream(X, Wt, bias, M, S), g.pack_out(O)
    f.write("#define %s_H %d\n#define %s_W %d\n#define %s_PAD %d\n#define %s_RELU %d\n"
            % (tag, H, tag, W, tag, pad, tag, relu))
    f.write("#define %s_NIN %d\n#define %s_NOUT %d\n" % (tag, len(sin), tag, len(sout)))
    emit(f, tag + "_IN", sin)
    emit(f, tag + "_EXP", sout)
    f.write("\n")


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "sw_test/accel/conv_data.h"
    with open(out, "w") as f:
        f.write("/* Sinh tu dong boi model/gen_accel_fw.py - khong sua tay */\n#include <stdint.h>\n\n")
        case(f, "SMALL", 3, 3, 0, 1, 101)   # 1 diem ra, 2304 MAC: du nho de A chay trong mo phong
        case(f, "BIG", 32, 32, 1, 1, 102)
    print("wrote", out)


if __name__ == "__main__":
    main()
