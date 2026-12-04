#!/bin/sh
# Chay toan bo regression bang iverilog (tu thu muc goc repo): sh sim/run_regression.sh
set -e
RTL="rtl/soc_top.v rtl/core/*.v rtl/bus/*.v rtl/mem/*.v rtl/periph/*.v"
BFM="sim/axi_lite_master_bfm.v sim/axi_lite_checker.v"
mkdir -p build

echo "=== Buoc 1: tb_axi_ram ==="
iverilog -g2012 -o build/ram.vvp rtl/mem/axi_ram_slave.v $BFM sim/tb_axi_ram.v
vvp -n build/ram.vvp | grep -v WARNING

echo "=== Buoc 2: tb_isa voi core + bridge + RAM (T12 fail la binh thuong) ==="
iverilog -g2012 -DSTEP2 -o build/step2.vvp rtl/core/*.v rtl/bus/core_axi_bridge.v rtl/mem/axi_ram_slave.v sim/soc_step2.v sim/tb_isa.v
vvp -n build/step2.vvp | grep -v WARNING

echo "=== Buoc 3: tb_interconnect ==="
iverilog -g2012 -o build/ic.vvp rtl/bus/axi_lite_interconnect.v rtl/mem/axi_ram_slave.v rtl/periph/axi_timer_slave.v $BFM sim/tb_interconnect.v
vvp -n build/ic.vvp | grep -v WARNING

echo "=== Buoc 4: tb_isa voi soc_top ==="
iverilog -g2012 -o build/top.vvp $RTL sim/tb_isa.v
vvp -n build/top.vvp | grep -v WARNING
