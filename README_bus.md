# Bus AXI4-Lite cho SoC (thay bus_arbiter.v)

Thiet ke theo tai lieu "Thiet ke bus AXI4-Lite cho SoC". Core giu nguyen, khong sua dong nao.

## File moi / doi
| File | Noi dung |
|---|---|
| rtl/mem/axi_ram_slave.v | RAM 64 KB, AXI4-Lite slave, ghi theo byte, doc tre 1 cycle |
| rtl/bus/core_axi_bridge.v | Cong native cua core -> AXI4-Lite master, co bus_err |
| rtl/bus/axi_lite_interconnect.v | 2 master x 4 slave, round-robin, giu grant toi het transaction, default slave DECERR |
| rtl/periph/axi_timer_slave.v | Cycle counter tai 0x5000_0000 (COUNTER_EN=0 thanh stub doc ra 0) |
| rtl/soc_top.v | Viet lai: chi con day noi. Them output bus_err |
| rtl/bus/bus_arbiter.v | Xoa |
| sim/axi_lite_master_bfm.v | Master gia lap, task write/read, chinh do tre tung kenh |
| sim/axi_lite_checker.v | Kiem tra valid giu nguyen + payload dung yen + valid = 0 khi reset |
| sim/tb_axi_ram.v, sim/soc_step2.v, sim/tb_interconnect.v | Test buoc 1, 2, 3 |
| sim/tb_isa.v, sw_test/ | ISA test 15 muc, sua duong dan sang uut.u_ram.mem |
| sim/run_regression.sh | Chay ca 4 buoc bang iverilog |

## Ket qua (iverilog 12)
| Buoc | Ket qua |
|---|---|
| 1 tb_axi_ram | 7/7 PASS, 0 vi pham giao thuc |
| 2 core + bridge + RAM | 14/15 (T12 fail vi chua co timer, dung du kien), 17 419 cycle |
| 3 tb_interconnect | 5/5 PASS (2 x 100 transaction song song, round-robin, DECERR, ghi+doc cung luc, checker) |
| 4 soc_top | 15/15 PASS, bus_err = 0, 21 212 cycle |

So cycle chay ISA test: bus cu 13 616 -> them bridge 17 419 -> them interconnect 21 212.
Phan tang la cycle handshake AXI (bridge) + 1 cycle chon master/slave moi transaction (interconnect).

## Chay bang Questa (tu thu muc goc repo)
    vlib work
    vlog rtl/soc_top.v rtl/core/*.v rtl/bus/*.v rtl/mem/*.v rtl/periph/*.v sim/tb_isa.v
    vsim -c tb_isa -do "run -all; quit -f"

    vlog rtl/bus/axi_lite_interconnect.v rtl/mem/axi_ram_slave.v rtl/periph/axi_timer_slave.v \
         sim/axi_lite_master_bfm.v sim/axi_lite_checker.v sim/tb_interconnect.v
    vsim -c tb_interconnect -do "run -all; quit -f"

## Luu y
- M1 (DMA) tam buoc valid = 0. tb_soc.v / VP_DMA_01 khong chay voi soc_top moi cho toi khi viet lai DMA o T3.
  rtl/dma/dma_controller.v van con trong repo nhung khong duoc soc_top dung.
- Mutation check: bo chan in_wr o m0_awready trong interconnect -> tb_interconnect treo (bat duoc loi).
- Duong to hop m_rvalid -> mem_ready ve core: on o 50 MHz; neu Quartus bao timing thi them mot tang thanh ghi o bridge.
