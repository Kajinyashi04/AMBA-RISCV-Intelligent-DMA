# Bus AXI4 cho SoC

Bus chung 2 master x 4 slave. RAM noi bang AXI4 co burst INCR; cac slave thanh ghi (DMA, timer, accelerator) van la AXI4-Lite phia sau interconnect. Core giu nguyen, khong sua dong nao.

## File
| File | Noi dung |
|---|---|
| rtl/mem/axi_ram_slave.v | RAM, AXI4 slave, burst INCR (AxLEN toi 255), ghi theo byte, doc 1 beat/cycle |
| rtl/bus/core_axi_bridge.v | Cong native cua core -> AXI4 master 1 beat (AxLEN = 0, WLAST = 1), co bus_err |
| rtl/bus/axi_interconnect.v | 2 master x 4 slave, round-robin (M1 uu tien khi m1_hiprio = 1), giu grant toi B hoac beat R co RLAST. Default slave: DECERR cho dia chi khong ton tai, SLVERR cho burst toi slave AXI4-Lite. Tu tao RLAST = 1 cho slave Lite |
| rtl/dma/axi_dma.v | Master M1: burst toi 16 beat, khong vuot moc 4 KB, FIFO 32 word moi chieu |
| rtl/periph/axi_timer_slave.v | Cycle counter tai 0x5000_0000 (AXI4-Lite) |
| sim/axi4_master_bfm.v | Master gia lap AXI4: write/read 1 beat, write_burst/read_burst, ngat valid/ready ngau nhien (w_gap, r_gap) |
| sim/axi4_checker.v | Checker AXI4: valid giu nguyen, payload dung yen (ca AxLEN, xLAST), WLAST/RLAST dung beat, khong vuot 4 KB, dem so burst |
| sim/axi_lite_master_bfm.v, sim/axi_lite_checker.v | BFM / checker AXI4-Lite cho cac slave thanh ghi |

## Ban do dia chi
| Slave | Dia chi | Giao thuc |
|---|---|---|
| S0 RAM 128 KB | 0x0000_0000 - 0x0001_FFFF | AXI4, burst |
| S1 DMA | 0x4000_0000 | AXI4-Lite |
| S2 Timer | 0x5000_0000 | AXI4-Lite |
| S3 Accelerator | 0x6000_0000 | AXI4-Lite |

## Chay
    sh sim/run_regression.sh

Questa (tu thu muc goc repo):

    vlib work
    vlog rtl/bus/axi_interconnect.v rtl/mem/axi_ram_slave.v rtl/periph/axi_timer_slave.v \
         sim/axi_lite_master_bfm.v sim/axi_lite_checker.v sim/axi4_master_bfm.v sim/axi4_checker.v \
         sim/tb_interconnect.v
    vsim -c tb_interconnect -do "run -all; quit -f"

## Luu y
- Moi beat 4 byte, chi burst INCR. Master chiu trach nhiem khong de burst vuot moc 4 KB (DMA da tu cat).
- Moi luc chi mot transaction tren bus, nen RAM va default slave chi can mot burst dang cho.
- Duong to hop m_rvalid -> mem_ready ve core: on o 50 MHz; neu Quartus bao timing thi them mot tang thanh ghi o bridge.
