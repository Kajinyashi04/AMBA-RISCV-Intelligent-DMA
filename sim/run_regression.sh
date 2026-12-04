#!/bin/sh
# Chay toan bo regression bang iverilog (tu thu muc goc repo): sh sim/run_regression.sh
set -e
RTL="rtl/soc_top.v rtl/core/*.v rtl/bus/*.v rtl/mem/*.v rtl/periph/*.v rtl/dma/*.v"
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

echo "=== DMA: tb_axi_dma ==="
iverilog -g2012 -o build/dma.vvp rtl/bus/axi_lite_interconnect.v rtl/mem/axi_ram_slave.v rtl/periph/axi_timer_slave.v rtl/dma/axi_dma.v $BFM sim/tb_axi_dma.v
vvp -n build/dma.vvp | grep -v WARNING

echo "=== DMA: tb_dma_soc (firmware sw_test/dma/dma_test.hex tren core) ==="
iverilog -g2012 -o build/dmasoc.vvp $RTL sim/tb_dma_soc.v
vvp -n build/dmasoc.vvp | grep -v WARNING

echo "=== VP_DMA_01: tb_soc (sw/firmware.hex, che do threshold) ==="
iverilog -g2012 -o build/soc.vvp $RTL sim/tb_soc.v
(cd sim && vvp -n ../build/soc.vvp | grep -E "VP_DMA_01|ERROR|TIMEOUT")

echo "=== Accelerator A1: golden model selftest ==="
python3 model/conv_golden.py --selftest

echo "=== Accelerator A2: tb_accel_array (mang 16x16 PE) ==="
iverilog -g2012 -o build/arr.vvp rtl/accel/*.v sim/tb_accel_array.v
vvp -n build/arr.vvp | grep -v WARNING
