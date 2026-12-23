# Tong hop FPGA: DE10-Standard (Cyclone V SX 5CSXFC6D6F31C6N), Quartus Prime 25.1 Lite

Chi dung phan FPGA cua chip; khoi HPS (ARM Cortex-A9) de trong, khong can Platform Designer.
Quartus Lite can co goi Cyclone V device support (thuong da cai san).

## Chay
Mo `fpga/soc_fpga.qpf` trong Quartus roi bam Start Compilation, hoac dong lenh (tu thu muc fpga/):

    quartus_sh --flow compile soc_fpga

Top la `fpga_top.v`: boc `soc_top`, dong bo reset tu KEY[0], LED bao trang thai, LED 7 doan hien so do.

| Chan | Chuc nang |
|---|---|
| CLOCK_50 (PIN_AF14) | Clock 50 MHz, SDC: `soc_fpga.sdc` |
| KEY[0] (PIN_AJ4) | Reset (nhan = reset, firmware chay lai tu dau) |
| LEDR[0] | Firmware chay xong |
| LEDR[1] | bus_err (co loi bus) |
| LEDR[2] | Nhip tim ~1,5 Hz, clock dang chay |
| LEDR[3] | **PASS**: ca 6 bai khop golden model |
| LEDR[4] | **FAIL**: co bai sai |
| LEDR[5] | DMA STATUS.DONE |
| SW[3:0] | Chon so DBG[k] hien len HEX5..HEX0 (thap phan) |
| SW[4] | 0 = 6 chu so thap, 1 = 4 chu so cao (chi can khi so >= 1.000.000) |

Chan HEX0..HEX5, SW xem `soc_fpga.qsf` / `soc_pin.csv`. Tat ca 3.3-V LVTTL (SW phu thuoc jumper JP3, de mac dinh 3.3 V).

## Doc ket qua tren kit
Nap `output_files/soc_fpga.sof`. Firmware chay ~1,75 trieu cycle (35 ms) roi bat LEDR0 va LEDR3. Gat SW[3:0] de doc so cycle do tren phan cung (so trong ngoac la ket qua mo phong, phai trung):

| SW[3:0] | DBG | Noi dung | Mo phong |
|---|---|---|---|
| 0 | 0 | A: CPU tu tinh, anh 3x3 | 751068 |
| 1 | 1 | B: PIO, anh 3x3 | 16900 |
| 2 | 2 | C: DMA, anh 3x3 | 877 |
| 3 | 3 | B: PIO, anh 32x32 | 232985 |
| 4 | 4 | **C: DMA, anh 32x32** | **10197** |
| 5 | 5 | C': DMA PRIO = 0, anh 32x32 | 10761 |
| 6 | 6 | C: accelerator ban (tong) | 10114 |
| 7 | 7 | C: mang PE tinh | 9216 |
| 8 | 8 | C: cho du lieu vao | 251 |
| 9 | 9 | C: nghen dau ra | 0 |
| 10 | 10 | C: bo dem cycle cua DMA | 10059 |
| 11 | 11 | B: accelerator ban | 232918 |
| 12 | 12 | B: cho du lieu vao | 20200 |
| 13 | 13 | C': accelerator ban | 10674 |
| 14 | 14 | C': cho du lieu vao | 811 |
| 15 | 15 | So bai PASS (tren 6) | 6 |

Firmware ghi cac so nay vao thanh ghi DBG cua timer S2 (0x5000_0040..0x5000_007C) va BOARD (0x5000_0010). Mo phong toan bo kit: `tb_accel_soc` (test C6) kiem tra BOARD va 16 so DBG.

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
