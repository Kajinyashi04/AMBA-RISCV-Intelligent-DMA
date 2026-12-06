# Tong hop FPGA: DE2-115 (EP4CE115F29C7), Quartus Prime 24.1 Lite

## Chay
Mo `fpga/soc_fpga.qpf` trong Quartus roi bam Start Compilation, hoac dong lenh (tu thu muc fpga/):

    quartus_sh --flow compile soc_fpga

Top la `fpga_top.v`: boc `soc_top`, dong bo reset tu KEY[0], ra 3 LED.

| Chan | Chuc nang |
|---|---|
| CLOCK_50 (PIN_Y2) | Clock 50 MHz, SDC: `soc_fpga.sdc` |
| KEY[0] (PIN_M23) | Reset (nhan = reset) |
| LEDR[0] (PIN_G19) | DMA STATUS.DONE |
| LEDR[1] (PIN_F19) | bus_err |
| LEDG[0] (PIN_E21) | Nhip tim ~1,5 Hz |

RAM 128 KB duoc nap san `sw_test/accel/accel_test.hex` (tham so `RAM_INIT` trong qsf). Doi firmware: sua dong `set_parameter -name RAM_INIT` roi compile lai.

## Can lay gi tu bao cao
- `output_files/soc_fpga.fit.summary`: Total logic elements, Total registers, Total memory bits, Embedded Multiplier 9-bit elements
- `output_files/soc_fpga.sta.rpt` (hoac Timing Analyzer > Report Fmax Summary): Fmax cua clk50 o Slow 1200mV 85C, va 10 duong slack xau nhat
- Fitter > Resource Section > Resource Utilization by Entity: tai nguyen cua tung khoi (cpu, u_dma, u_accel, u_ic, u_ram)

## Uoc luong truoc bang Yosys (chua phai so Quartus)
Lay tu `yosys` (synth -run coarse, flatten) tren main sau PR #14:

| Muc | Uoc luong | EP4CE115 co | Ghi chu |
|---|---|---|---|
| Flip-flop | ~36.300 | 114.480 LE | Chu yeu la 2.304 thanh ghi trong so 8 bit trong mang PE va FIFO ra 16 x 128 bit |
| Bo nhan 9-bit | ~322 | 532 | 256 bo nhan 8x8 trong PE, 16 bo nhan 32x17 cho requant (moi bo 4 phan tu 9-bit) |
| Bo nho | 5 khoi | 3,9 Mbit M9K | RAM 1 Mbit (128 M9K), buffer anh 512 Kbit (64 M9K); reg file va 2 FIFO DMA nho |

Khong co latch. Yosys khong dung carry chain va DSP cho Cyclone IV nen khong dung so LE cua no; so LE that lay tu Quartus.

## Duong co the gay timing
- Bo sinh dia chi trong `accel_core`: `gaddr = iy*W + ix` roi so voi `n_ld` de ra `gen_go`, ma `gen_go` lai dieu khien bo dem va dia chi doc buffer trong cung cycle
- Requant: nhan 32x17 trong mot cycle (`prod`), roi dich, lam tron, bao hoa 49 bit o cycle sau
- Tin hieu `en` cua mang PE: fan-out toi 256 PE
- Duong to hop CPU -> bridge -> interconnect -> slave -> nguoc ve core (`m_rvalid -> mem_ready`)
