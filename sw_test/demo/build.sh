#!/bin/sh
# Bien dich firmware demo -> demo_fw.hex roi ghep anh -> demo.hex. Chay tu goc repo: sh sw_test/demo/build.sh
# Chi can khi sua demo.c; doi anh thi chay thang model/make_demo_hex.py.
set -e
D=sw_test/demo
mkdir -p build
if command -v riscv64-unknown-elf-gcc >/dev/null 2>&1; then
    riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -O2 -ffreestanding -fno-builtin -nostdlib $CDEFS \
        -T sw_test/linker.ld $D/start.S $D/demo.c -o build/demo.elf
    riscv64-unknown-elf-objcopy -O binary build/demo.elf build/demo.bin
else
    clang --target=riscv32-unknown-elf -march=rv32i -mabi=ilp32 -O2 -ffreestanding -fno-builtin -nostdlib -fuse-ld=lld $CDEFS \
        -T sw_test/linker.ld $D/start.S $D/demo.c -o build/demo.elf
    llvm-objcopy -O binary build/demo.elf build/demo.bin
fi
python3 - $D/demo_fw.hex <<'P'
import sys
d = open("build/demo.bin", "rb").read(); d += bytes(-len(d) % 4)
open(sys.argv[1], "w").write("".join("%08x\n" % int.from_bytes(d[i:i+4], "little") for i in range(0, len(d), 4)))
print("firmware", len(d), "byte")
P
python3 model/make_demo_hex.py
