# Tong hop FPGA: DE10-Standard (Cyclone V SX 5CSXFC6D6F31C6N), Quartus Prime 24.1 Lite

Chi dung phan FPGA cua chip; khoi HPS (ARM Cortex-A9) de trong, khong can Platform Designer.
Quartus Lite can co goi Cyclone V device support (thuong da cai san).

## Chay
Mo `fpga/soc_fpga.qpf` trong Quartus roi bam Start Compilation, hoac dong lenh (tu thu muc fpga/):

    quartus_sh --flow compile soc_fpga

Top la `fpga_top.v`: boc `soc_top`, dong bo reset tu KEY[0], ra 3 LED.

| Chan | Chuc nang |
|---|---|
| CLOCK_50 (PIN_AF14) | Clock 50 MHz, SDC: `soc_fpga.sdc` |
| KEY[0] (PIN_AJ4) | Reset (nhan = reset) |
| LEDR[0] (PIN_AA24) | DMA STATUS.DONE |
| LEDR[1] (PIN_AB23) | bus_err |
| LEDR[2] (PIN_AC23) | Nhip tim ~1,5 Hz |

RAM 128 KB duoc nap san `sw_test/accel/accel_test.hex` (tham so `RAM_INIT` trong qsf). Doi firmware: sua dong `set_parameter -name RAM_INIT` roi compile lai.

## Can lay gi tu bao cao
- `output_files/soc_fpga.fit.summary`: Logic utilization (in ALMs), Total registers, Total block memory bits, Total RAM Blocks, Total DSP Blocks
- `output_files/soc_fpga.sta.rpt` (hoac Timing Analyzer > Report Fmax Summary): Fmax cua clk50 o Slow 1100mV 85C, va 10 duong slack xau nhat
- Fitter > Resource Section > Resource Utilization by Entity: tai nguyen cua tung khoi (cpu, u_dma, u_accel, u_ic, u_ram)

## Uoc luong truoc bang Yosys (chua phai so Quartus)
Lay tu `yosys` (synth -run coarse, flatten) tren main sau PR #14:

| Muc | Uoc luong | 5CSXFC6 co | Ghi chu |
|---|---|---|---|
| Flip-flop | ~36.300 | 41.910 ALM (4 FF/ALM) | Chu yeu la 2.304 thanh ghi trong so 8 bit trong mang PE va FIFO ra 16 x 128 bit |
| Bo nhan | 256 nhan 8x8 + 16 nhan 32x17 | 112 khoi DSP | Moi khoi DSP lam duoc 3 nhan 9x9 hoac 2 nhan 18x18. Co the DSP het cho, Quartus se dung ALM cho phan con lai |
| Bo nho | 5 khoi | 553 M10K | RAM 1 Mbit (~128 M10K), buffer anh 512 Kbit (~52-64 M10K); reg file va 2 FIFO DMA nho |

Khong co latch. So ALM, DSP va Fmax that lay tu Quartus.

## Duong co the gay timing
- Bo sinh dia chi trong `accel_core`: `gaddr = iy*W + ix` roi so voi `n_ld` de ra `gen_go`, ma `gen_go` lai dieu khien bo dem va dia chi doc buffer trong cung cycle
- Requant: nhan 32x17 trong mot cycle (`prod`), roi dich, lam tron, bao hoa 49 bit o cycle sau
- Tin hieu `en` cua mang PE: fan-out toi 256 PE
- Duong to hop CPU -> bridge -> interconnect -> slave -> nguoc ve core (`m_rvalid -> mem_ready`)
