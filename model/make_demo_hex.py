#!/usr/bin/env python3
"""Ghep firmware demo (sw_test/demo/demo_fw.hex) voi 1..4 anh thanh sw_test/demo/demo.hex
(file ma fpga/soc_demo.qsf nap vao RAM). Khong can RISC-V GCC, chi can: pip install pillow

    python3 model/make_demo_hex.py                       # 4 anh mac dinh trong sw_test/demo/images
    python3 model/make_demo_hex.py toi.jpg truong.png    # anh cua ban (1..4 anh, moi co, mau hay xam)

Anh duoc cat vuong o giua, thu nho ve 64x64, doi sang xam, keo tuong phan.
Ten hien tren man hinh = ten file (bo "0_" o dau, toi da 11 ky tu, chi ASCII).
"""
import glob
import os
import re
import sys
from PIL import Image, ImageOps

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEMO = os.path.join(ROOT, "sw_test", "demo")
IMG_BASE, NAME_BASE, IMG_N = 0x4000, 0x8000, 0x8040      # trung voi demo.c


def load(path):
    im = ImageOps.exif_transpose(Image.open(path)).convert("L")
    if im.size != (64, 64):
        im = ImageOps.autocontrast(ImageOps.fit(im, (64, 64), Image.LANCZOS), 1)
    return im.tobytes()


def main():
    files = sys.argv[1:] or sorted(glob.glob(os.path.join(DEMO, "images", "*.png")))
    if not 1 <= len(files) <= 4:
        sys.exit("Can 1 den 4 anh, dang co %d" % len(files))
    fw = [int(x, 16) for x in open(os.path.join(DEMO, "demo_fw.hex")).read().split()]
    mem = bytearray(b"".join(w.to_bytes(4, "little") for w in fw))
    if len(mem) > IMG_BASE:
        sys.exit("Firmware %d byte, de len vung anh" % len(mem))
    mem += bytes(IMG_N + 4 - len(mem))
    for i, p in enumerate(files):
        name = re.sub(r"^\d+_", "", os.path.splitext(os.path.basename(p))[0]).upper()
        name = name.encode("ascii", "replace")[:11]
        mem[IMG_BASE + 4096 * i:IMG_BASE + 4096 * (i + 1)] = bytes(v ^ 0x80 for v in load(p))   # int8 = pixel - 128
        mem[NAME_BASE + 16 * i:NAME_BASE + 16 * i + len(name)] = name
        print("anh %d: %-11s <- %s" % (i, name.decode(), p))
    mem[IMG_N:IMG_N + 4] = len(files).to_bytes(4, "little")
    out = os.path.join(DEMO, "demo.hex")
    with open(out, "w") as f:
        for i in range(0, len(mem), 4):
            f.write("%08x\n" % int.from_bytes(mem[i:i + 4], "little"))
    print("ghi", out)


if __name__ == "__main__":
    main()
