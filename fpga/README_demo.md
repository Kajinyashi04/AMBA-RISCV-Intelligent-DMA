# Demo loc anh that tren DE10-Standard, hien ra man hinh VGA

Anh xam 64x64 nam trong RAM -> DMA dua qua accelerator -> ket qua hien canh anh goc, kem so cycle.
Ngay sau do CPU tinh lai dung bai do bang phan mem, do cycle, va so tung pixel voi accelerator.

Project Quartus **rieng**: `fpga/soc_demo.qpf` (top `demo_top.v`). Ban do hieu nang `soc_fpga.qpf` giu nguyen:
khoi VGA chi duoc sinh khi `VGA_EN = 1`.

## Chay tren kit
1. Cam man hinh vao cong VGA cua kit (can man hinh hoac bo chuyen nhan duoc 640x480 @ 60 Hz).
2. Mo `fpga/soc_demo.qpf`, Start Compilation, hoac tu thu muc `fpga/`: `quartus_sh --flow compile soc_demo`
3. Nap `fpga/output_demo/soc_demo.sof` nhu ban cu.

| Dieu khien | Chuc nang |
|---|---|
| SW[2:0] | Bo loc: 0 Sobel edge, 1 Sobel X, 2 Sobel Y, 3 Outline, 4 Sharpen, 5 Gauss blur x3, 6 Emboss, 7 Negative |
| SW[4:3] | Anh 0..3 |
| SW[8] | LED 7 doan: 0 = cycle accelerator, 1 = cycle CPU (6 chu so thap) |
| SW[9] | 1 = tu chuyen bo loc / anh, dung 2,5 giay moi hinh |
| KEY[0] | Reset |
| LEDR[3] / LEDR[4] | PASS / FAIL: moi pixel accelerator trung voi CPU |
| LEDR[0], [1], [2] | Da xong it nhat mot hinh / bus_err / nhip tim |

## Khong co man hinh VGA: xem tren laptop
Cam day USB-Blaster (day dang dung de nap), nap `soc_demo.sof`, dong cua so Programmer roi chay:

    python3 fpga/laptop_view.py

Trinh duyet mo ra, hien anh goc, anh da loc va so cycle, doc truc tiep tu bo nho hien thi trong FPGA. Khong can cai
them goi Python. Neu bao khong thay quartus_stp thi them `--quartus <thu muc cai>/quartus/bin/quartus_stp`.

- Nut bam hoac phim 1..8: bo loc. Mui ten trai / phai: anh. `a`: tu chuyen. `k`: tra quyen ve SW tren kit.
- Bam nut tren laptop thi SW tren kit tam thoi khong co tac dung; dong script (Ctrl+C) thi SW lai dung nhu cu.
- FPGA: `fpga/jtag_view.v` dung IP In-System Sources and Probes. Laptop chi doc va ve, moi phep loc van chay tren kit.

## Dung anh cua ban
Khong can RISC-V GCC, chi can `pip install pillow`:

    python3 model/make_demo_hex.py anh1.jpg anh2.png     # 1..4 anh, moi kich thuoc

Script cat vuong, thu ve 64x64, doi sang xam va ghi `sw_test/demo/demo.hex`; sau do compile lai Quartus.
Bo dau tham so de tro ve 4 anh mac dinh. Anh nen it chi tiet, chu the to, tuong phan ro.

## So do (mo phong, phai trung tren kit vi cung clock)

| Bo loc | So lop conv | Accelerator (cycle) | CPU, anh 0 (cycle) | Ti so |
|---|---|---|---|---|
| Sobel edge | 2 | 69,784 | 16,016,322 | 230x |
| Sobel X | 1 | 35,998 | 3,313,306 | 92x |
| Sobel Y | 1 | 35,998 | 3,312,951 | 92x |
| Outline | 1 | 35,998 | 4,773,447 | 133x |
| Sharpen | 1 | 35,998 | 2,879,414 | 80x |
| Gauss blur x3 | 3 | 101,429 | 14,524,089 | 143x |
| Emboss | 1 | 35,998 | 3,486,518 | 97x |
| Negative | 1 | 35,998 | 853,161 | 24x |

Cach do, can noi dung khi trinh bay:
- **Accelerator**: tu luc ghi thanh ghi cau hinh toi khi DMA bao DONE, cong het cac lop. Accelerator luon tinh du
  16 kenh vao x 16 kenh ra; bo loc nay chi dung 1..4 kenh, cac kenh khac bang 0.
- **CPU**: chi tinh dung cac kenh va trong so khac 0 (loi the cho CPU). RV32I khong co lenh nhan nen phai cong-dich.
  Vi vay ti so o day **khac** ti so trong quyen (quyen tinh du 16x16 kenh), khong duoc tron hai so.
- **Chua tinh vao accelerator**: CPU trai anh 1 kenh thanh 16 kenh truoc khi loc, 245,814 cycle (DBG[2]). Phan nay cham
  hon ca lan loc; la chi phi cua demo vi anh xam chi co 1 kenh, con giua cac lop conv thi khong phai lam lai.

## Cach hoat dong
- Pixel 0..255 luu thanh int8 = pixel - 128; hien = q + 128. Khong padding, moi lop anh nho di 2 pixel (vien den).
- Sobel edge la 2 lop conv noi tiep: lop 1 tinh +gx, -gx, +gy, -gy va ReLU; lop 2 cong lai = |gx| + |gy|.
  DMA ghi ket qua lop truoc de len vung anh vao, nen thanh ngay dau vao lop sau.
- `rtl/periph/vga_port.v` nam o nua tren vung 4 KB cua timer S2: 0x5000_0800 VGA_PTR, 0x804 VGA_DATA (tu tang),
  0x808 SW. No chi nghe bus nen interconnect, timer, DMA va accelerator khong sua dong nao.

## Kiem tra
- `sh sim/run_vga_demo.sh` (Verilator): 4 anh x 8 bo loc, so bo nho hien thi va khung hinh lay o chan VGA voi
  golden model numpy (`model/demo_golden.py`), kiem tra timing HS/VS 800x525.
- `sim/tb_jtag_view.v` (nam trong `run_vga_demo.sh`): doc het man hinh qua probe, so voi bo nho VGA. Thu cua so
  laptop khong can kit: `python3 fpga/laptop_view.py --quartus model/mock_quartus.tcl` (sau khi chay mo phong).
- `sh sim/run_regression.sh` chay them 1 to hop bang iverilog.
- Sua `demo.c` thi chay `sh sw_test/demo/build.sh`.

## Nguon
- Anh mac dinh lay tu bo anh mau cua scikit-image (camera, chelsea, coffee, coins), cat va thu nho 64x64.
- Font 8x8: font8x8_basic (Daniel Hepper), public domain. Chan VGA theo project mau cua Terasic.
