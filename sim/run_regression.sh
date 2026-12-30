#!/bin/sh
# Chay toan bo regression bang iverilog (tu thu muc goc repo): sh sim/run_regression.sh
set -e
RTL="rtl/soc_top.v rtl/core/*.v rtl/bus/*.v rtl/mem/*.v rtl/periph/*.v rtl/dma/*.v rtl/accel/*.v"
BFM="sim/axi_lite_master_bfm.v sim/axi_lite_checker.v"
BFM4="sim/axi4_master_bfm.v sim/axi4_checker.v"
mkdir -p build

echo "=== Buoc 1: tb_axi_ram ==="
iverilog -g2012 -o build/ram.vvp rtl/mem/axi_ram_slave.v $BFM4 sim/tb_axi_ram.v
vvp -n build/ram.vvp | grep -v WARNING

echo "=== Buoc 2: tb_isa voi core + bridge + RAM (T12 fail la binh thuong) ==="
iverilog -g2012 -DSTEP2 -o build/step2.vvp rtl/core/*.v rtl/bus/core_axi_bridge.v rtl/mem/axi_ram_slave.v sim/soc_step2.v sim/tb_isa.v
vvp -n build/step2.vvp | grep -v WARNING

echo "=== Buoc 3: tb_interconnect ==="
iverilog -g2012 -o build/ic.vvp rtl/bus/axi_interconnect.v rtl/mem/axi_ram_slave.v rtl/periph/axi_timer_slave.v $BFM $BFM4 sim/tb_interconnect.v
vvp -n build/ic.vvp | grep -v WARNING

echo "=== Buoc 4: tb_isa voi soc_top ==="
iverilog -g2012 -o build/top.vvp $RTL sim/tb_isa.v
vvp -n build/top.vvp | grep -v WARNING

echo "=== DMA: tb_axi_dma ==="
iverilog -g2012 -o build/dma.vvp rtl/bus/axi_interconnect.v rtl/mem/axi_ram_slave.v rtl/periph/axi_timer_slave.v rtl/dma/axi_dma.v $BFM $BFM4 sim/tb_axi_dma.v
vvp -n build/dma.vvp | grep -v WARNING

echo "=== DMA: tb_dma_soc (firmware sw_test/dma/dma_test.hex tren core) ==="
iverilog -g2012 -o build/dmasoc.vvp $RTL sim/axi4_checker.v sim/tb_dma_soc.v
vvp -n build/dmasoc.vvp | grep -v WARNING

echo "=== VP_DMA_01: tb_soc (sw/firmware.hex, che do threshold) ==="
iverilog -g2012 -o build/soc.vvp $RTL sim/tb_soc.v
(cd sim && vvp -n ../build/soc.vvp | grep -E "VP_DMA_01|ERROR|TIMEOUT")

echo "=== Accelerator A1: golden model selftest ==="
python3 model/conv_golden.py --selftest

echo "=== Accelerator A2: tb_accel_array (mang 16x16 PE) ==="
iverilog -g2012 -o build/arr.vvp rtl/accel/*.v sim/tb_accel_array.v
vvp -n build/arr.vvp | grep -v WARNING

echo "=== Accelerator A3: tb_accel_core (so khop golden model) ==="
G="python3 model/conv_golden.py"
$G --h 3  --w 3  --pad 0 --relu 0 --seed 11 --out build/vec/a3n  >/dev/null
$G --h 8  --w 8  --pad 1 --relu 1 --seed 13 --out build/vec/a8p  >/dev/null
$G --h 5  --w 9  --pad 1 --relu 0 --seed 14 --out build/vec/a59p >/dev/null
$G --h 6  --w 6  --pad 1 --relu 0 --wide 1 --seed 16 --out build/vec/a6w >/dev/null
$G --h 32 --w 32 --pad 1 --relu 1 --seed 17 --out build/vec/a32p >/dev/null
$G --h 3  --w 4  --pad 1 --relu 0 --edge 1 --out build/vec/edge >/dev/null
iverilog -g2012 -o build/core.vvp rtl/accel/*.v sim/tb_accel_core.v
for a in "+DIR=build/vec/a3n" "+DIR=build/vec/a8p +PV=80 +PR=50 +RUNS=3" "+DIR=build/vec/a59p +PV=60 +PR=40" \
         "+DIR=build/vec/a6w +PV=70 +PR=20" "+DIR=build/vec/a32p +PV=90 +PR=25" "+DIR=build/vec/edge"; do
    vvp -n build/core.vvp $a | grep -v "WARNING\|finish"
done

echo "=== Accelerator A4: tb_axi_accel (thanh ghi S3, PIO + stream) ==="
$G --h 6 --w 5 --pad 1 --relu 1 --seed 21 --out build/vec/x >/dev/null
iverilog -g2012 -o build/xa.vvp rtl/accel/*.v $BFM sim/tb_axi_accel.v
vvp -n build/xa.vvp | grep -v WARNING

echo "=== Accelerator A5: tb_accel_soc (firmware do cau hinh A / B / C) ==="
iverilog -g2012 -o build/accsoc.vvp $RTL sim/axi4_checker.v sim/tb_accel_soc.v
vvp -n build/accsoc.vvp | grep -v WARNING

echo "=== Demo VGA: tb_vga_demo (1 anh, 1 bo loc; ca 32 to hop: sh sim/run_vga_demo.sh) ==="
rm -rf build/demo && mkdir -p build/demo
iverilog -g2012 -o build/vgademo.vvp $RTL sim/tb_vga_demo.v
vvp -n build/vgademo.vvp +IMGS=1 +FILT0=7 +FILTERS=1 | grep -v "WARNING\|finish"
python3 model/demo_golden.py build/demo
