#!/bin/sh
# Demo VGA day du: 4 anh x 8 bo loc bang Verilator (iverilog cham), chay tu goc repo: sh sim/run_vga_demo.sh
# Khung hinh chup o chan VGA nam trong build/demo/vga_<anh>_<bo loc>.ppm
set -e
RTL="rtl/soc_top.v rtl/core/*.v rtl/bus/*.v rtl/mem/*.v rtl/periph/*.v rtl/dma/*.v rtl/accel/*.v"
V=$(command -v verilator || command -v verilator-cli)
rm -rf build/vdemo build/vjtag build/demo && mkdir -p build/demo
$V --binary --timing -Wno-fatal -Wno-lint -Wno-style -O3 -CFLAGS "-O2" -j 4 --top-module tb_vga_demo \
   --Mdir build/vdemo $RTL sim/tb_vga_demo.v > build/vdemo.log 2>&1 || { tail -20 build/vdemo.log; exit 1; }
$V --binary --timing -Wno-fatal -Wno-lint -Wno-style -O3 -CFLAGS "-O2" -j 4 --top-module tb_jtag_view \
   --Mdir build/vjtag $RTL fpga/jtag_view.v sim/tb_jtag_view.v > build/vjtag.log 2>&1 || { tail -20 build/vjtag.log; exit 1; }
for i in 0 1 2 3; do build/vdemo/Vtb_vga_demo +IMG0=$i +IMGS=1 > build/demo/log_$i.txt & done
wait
build/vjtag/Vtb_jtag_view | tee build/demo/jtag.txt | grep "JV\|=="
grep -q "tb_jtag_view: 0 loi" build/demo/jtag.txt
grep -h "loc \|==\|!!" build/demo/log_*.txt
[ "$(grep -h -c "8 to hop, 0 loi" build/demo/log_*.txt | paste -sd+ | sed 's/+/ + /g' | xargs expr)" = 4 ] || { echo "CO LOI"; exit 1; }
python3 model/demo_golden.py build/demo
