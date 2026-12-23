# Kiểm chứng UVM

Hai môi trường UVM, dùng chung agent trong `common/`:

- **accelerator conv 16×16** (slave S3, `rtl/accel/axi_accel.v`)
- **DMA** (slave S1 + master AXI4 burst + 2 cổng stream, `rtl/dma/axi_dma.v`)

## Cấu trúc

```
uvm/
  hello/hello_uvm.sv          test nhỏ: trình mô phỏng có chạy được UVM, randomize, covergroup, uvm_reg không
  common/axil_if.sv           giao diện AXI4-Lite + assertion giao thức
  common/axis_if.sv           giao diện AXI-Stream + assertion
  common/axil_agent_pkg.sv    agent AXI4-Lite master (driver, monitor, sequencer) + adapter cho RAL
  common/axis_agent_pkg.sv    agent AXI-Stream (master hoặc slave) có back-pressure ngẫu nhiên
  common/axi4_if.sv           giao diện AXI4 (burst INCR) + assertion
  common/axi4_slave_pkg.sv    agent AXI4 slave đóng vai bộ nhớ: trễ ngẫu nhiên, vùng địa chỉ trả SLVERR, monitor theo burst
  common/man_cov_pkg.sv       bộ đếm bin thay covergroup (chế độ NO_SVVERIF)
  accel/accel_regs.svh        mô hình thanh ghi RAL của S3
  accel/accel_job.svh         conv_job (cấu hình ngẫu nhiên có ràng buộc) + accel_ref (mô hình tham chiếu)
  accel/accel_scoreboard.svh  dựng lại từng job từ bus, so từng word ra với accel_ref
  accel/accel_cov.svh         functional coverage
  accel/accel_env.svh         env: 3 agent + RAL + predictor + scoreboard + coverage
  accel/accel_seqs.svh        virtual sequence
  accel/accel_tests.svh       các test
  accel/accel_tb_top.sv       top: DUT + giao diện
  dma/dma_regs.svh            RAL của S1 (0x0C: CTRL chỉ ghi và CODE chỉ đọc, cùng địa chỉ)
  dma/dma_job.svh             dma_job: một lần chạy ngẫu nhiên có ràng buộc
  dma/dma_scoreboard.svh      side monitor (hiprio_o, done_o) + scoreboard
  dma/dma_cov.svh             functional coverage
  dma/dma_env.svh, dma_seqs.svh, dma_tests.svh, dma_pkg.sv, dma_tb_top.sv, dma_side_if.sv
  run_verilator.sh            chạy bản đầy đủ bằng Verilator
  run_questa.sh               chạy bằng Questa (mặc định cho bản Starter)
```

```
        +------------------------- accel_env --------------------------+
        |  axil agent (master) ---AXI4-Lite---> +-----------+          |
        |        ^  regs (RAL) qua adapter      |           |          |
        |  sin agent (master) ----s_axis------> | axi_accel |          |
        |  sout agent (slave) <---m_axis------- |   (DUT)   |          |
        |                                       +-----------+          |
        |  3 monitor --> scoreboard (accel_ref) --> coverage           |
        |  monitor AXI4-Lite --> uvm_reg_predictor --> mirror của RAL  |
        +--------------------------------------------------------------+
```

Scoreboard không hỏi test đã gửi gì. Nó **dựng lại job chỉ từ những gì thấy trên bus**
(ghi SHAPE/CTRL, word vào qua `s_axis` hoặc `DATA_IN`, word ra qua `m_axis` hoặc `DATA_OUT`).
Khi đủ stream vào, nó gọi `accel_ref::conv` và so từng word. `accel_ref` tính đúng bit như
`model/conv_golden.py`, và `accel_vec_test` kiểm tra điều đó trên một vector do Python sinh.

## Accelerator: các test

| Test | Nội dung |
| --- | --- |
| `accel_reg_test` | RAL: `uvm_reg_hw_reset_seq` (giá trị reset) + `uvm_reg_bit_bash_seq` |
| `accel_smoke_test` | 6 job định trước: stream/PIO, PAD, RELU, dữ liệu biên, S = 0..31, back-pressure |
| `accel_err_test` | DATA_IN/DATA_OUT khi rảnh → SLVERR, ô trống đọc ra 0, ghi CTRL/SHAPE lúc bận bị bỏ qua, ghi DATA_IN thừa → SLVERR |
| `accel_vec_test` | chạy vector của `model/conv_golden.py`, chứng minh ref SV = golden Python |
| `accel_rand_test` | `+NJOBS=n` job ngẫu nhiên có ràng buộc (kích thước 3..64, H·W ≤ 4096, chế độ, dữ liệu, back-pressure, trễ bus) |
| `accel_full_test` | reg + err + smoke + rand, dùng để lấy coverage |

Coverage (`accel_cov.svh`) lấy mẫu từ những gì scoreboard quan sát được:

| Covergroup | Bin |
| --- | --- |
| `cg_job` | H, W (3 / 4–8 / 9–16 / 17–32 / 33–64), PAD, RELU, chế độ, loại dữ liệu, H×W, chế độ×PAD×RELU |
| `cg_bp` | back-pressure vào × ra (không / nhẹ / nặng), job stream |
| `cg_quant` | S của từng kênh (0 / 1–15 / 16–26 / 27–31), bão hòa +127 và −128, ReLU cắt về 0 |
| `cg_reg` | đọc/ghi từng thanh ghi, ghi thanh ghi chỉ đọc, ô trống, 5 trường hợp lỗi/bỏ qua |

## DMA

```
      axil agent (master) --AXI4-Lite--> S1 thanh ghi  <--- regs (RAL)
      sin  agent (master) --s_axis-----> DMA   (vai accelerator gửi kết quả về)
      sout agent (slave)  <--m_axis----- DMA   (vai accelerator nhận dữ liệu)
      mem  agent (slave, bộ nhớ) <--AXI4 burst-- cổng master M1 của DMA
      side monitor: hiprio_o, done_o
      mọi monitor --> scoreboard --> coverage
```

DMA được thử riêng (không qua interconnect), cổng master nối thẳng vào bộ nhớ của UVM.
Scoreboard cũng dựng lại từng lần chạy từ bus và kiểm tra:

- địa chỉ và độ dài **từng burst** đúng đặc tả: burst sau nối tiếp burst trước, độ dài = min(16, số word còn lại, số word tới mốc 4 KB);
- dữ liệu ghi = nguồn (memcpy), ngưỡng > 128 (threshold), stream vào (stream); stream ra = nguồn đúng thứ tự;
- xong: đủ burst, đủ word, bộ nhớ đích đúng; gặp SLVERR thì DMA dừng ngay sau burst đó;
- `CYCLES` = đúng số cycle từ START tới DONE; `hiprio_o` = BUSY && PRIO đúng từng cycle;
- STATUS / CODE đọc ra đúng trạng thái, ghi cấu hình hoặc START lúc bận bị bỏ qua, ô trống đọc ra 0.

| Test | Nội dung |
| --- | --- |
| `dma_reg_test` | RAL: giá trị reset + bit-bash |
| `dma_smoke_test` | 8 lần chạy định trước: 3 chế độ, cắt ở mốc 4 KB, PRIO, OUT_LEN nhỏ hơn / lớn hơn / bằng 0, 16 KB |
| `dma_err_test` | ghi cấu hình và START lúc bận, LEN = 0, LEN lẻ, SLVERR khi đọc / ghi / stream, chạy lại sau lỗi |
| `dma_rand_test` | `+NJOBS=n` lần chạy ngẫu nhiên (chế độ, địa chỉ hay sát mốc 4 KB, độ dài 0..8 KB, lỗi, back-pressure) |
| `dma_full_test` | reg + err + smoke + rand |

| Covergroup | Bin |
| --- | --- |
| `cg_job` | chế độ × PRIO, số word đọc / ghi (0 / 1 / 2–15 / 16 / 17–256 / 257–1024 / lớn hơn), lệch địa chỉ, cắt ở mốc 4 KB, lỗi đọc / ghi theo chế độ, LEN với OUT_LEN, nguồn có byte đúng ngưỡng 128 / 129 (threshold) |
| `cg_burst` | đọc / ghi × lý do độ dài (đủ 16 / phần cuối / mốc 4 KB) |
| `cg_bp` | ép từ bộ nhớ (R, W), từ stream vào, stream ra |
| `cg_reg` | đọc / ghi từng thanh ghi, 4 giá trị CODE, ghi thanh ghi chỉ đọc, ô trống, ghi lúc bận |

**Một điểm môi trường tìm ra:** ở chế độ stream, khi DMA dừng vì SLVERR nó hạ
`m_axis_tvalid` ngay, kể cả khi word đang treo chưa được nhận. Theo AXI-Stream, TVALID đã
bật thì phải giữ tới khi bắt tay. Lúc đó DMA đã bỏ dở lần chạy nên accelerator cũng không
nhận đủ dữ liệu, nhưng đây vẫn là vi phạm giao thức. Assertion `a_hold` trên `m_axis` hiện
được cho phép bỏ qua khi `done_o = 1` (chỉ xảy ra ở trường hợp lỗi), trong lúc chạy bình
thường vẫn kiểm tra đầy đủ.

## Chạy bằng Verilator (bản đầy đủ)

Verilator chạy được UVM, `randomize()` và `covergroup` từ bản 5.036. Đã thử với 5.054.

```sh
# cài một lần
sudo apt install z3 g++ make autoconf flex bison help2man   # z3 cần cho randomize()
git clone https://github.com/verilator/verilator && cd verilator
git checkout v5.054 && autoconf && ./configure && make -j4 && sudo make install && cd ..
git clone https://github.com/chipsalliance/uvm-verilator

# chạy (từ thư mục gốc repo)
export UVM_HOME=$PWD/../uvm-verilator/src
sh uvm/run_verilator.sh                       # 5 test accelerator + 4 test DMA
sh uvm/run_verilator.sh dma                   # chỉ DMA ("accel" = chỉ accelerator)
NJOBS=200 SEED=7 sh uvm/run_verilator.sh accel_full_test
NJOBS=300 SEED=3 sh uvm/run_verilator.sh dma_full_test
sh uvm/run_verilator.sh hello                 # chỉ test hello
```

Mỗi môi trường biên dịch mất khoảng 2–4 phút. Tên test lạ thì script báo lỗi và dừng.

## Chạy bằng Questa

Questa Altera Starter có UVM nhưng **không có license cho `randomize()` và `covergroup`**.
Vì vậy `run_questa.sh` mặc định biên dịch với `+define+NO_SVVERIF`:

- job được ngẫu nhiên hóa bằng `$urandom` (`conv_job::manual_rand`), cùng phân bố với ràng buộc;
- coverage đếm bằng mảng (`man_cp`), cùng danh sách bin, vẫn in ra %.

```sh
sh uvm/run_questa.sh hello              # mong "HELLO UVM: 2/2 PASS"
sh uvm/run_questa.sh                    # hello + 5 test accelerator + 4 test DMA
sh uvm/run_questa.sh dma                # chỉ DMA
NJOBS=300 sh uvm/run_questa.sh dma_full_test
SVVERIF=1 sh uvm/run_questa.sh hello    # thử bản đầy đủ: lỗi license thì Starter không hỗ trợ
SVA=1 sh uvm/run_questa.sh accel_err_test   # thử bật assertion giao thức
```

Nếu `vlog` báo không tìm thấy `uvm_macros.svh` hoặc `uvm_pkg`, đặt `UVM_HOME` tới thư mục
`src` của UVM (ví dụ `uvm-verilator/src` ở trên). Script sẽ tự biên dịch UVM từ nguồn.

## Kết quả

Questa Altera Starter 2025.2 (UVM 1.1d, chế độ NO_SVVERIF): hello và 5 test accelerator đều PASSED.

Verilator 5.054, UVM 2020.3.2:

`accel_full_test`, `NJOBS=200`, seed 7: 208 job khớp, 126.096 word ra được so, 0 lỗi.
Coverage đạt 100% ở cả `cg_job`, `cg_bp`, `cg_quant` và `cg_reg`. Mô phỏng chạy khoảng 48 giây.
Chạy lại với `+define+NO_SVVERIF` (giả lập đường chạy của Questa Starter): 208 job khớp, 0 lỗi,
coverage đếm tay đạt 100% mọi bin.

Môi trường bắt được lỗi cố ý cài vào RTL (mutation), mỗi lỗi được ít nhất một test báo FAILED:

| Lỗi cài vào | Test bắt được | Thông báo |
| --- | --- | --- |
| Bỏ làm tròn ở requant (`accel_core.v`) | `accel_smoke_test`, `accel_err_test` | scoreboard: word ra sai |
| `DATA_IN` khi rảnh trả OKAY thay vì SLVERR (`axi_accel.v`) | `accel_err_test` | sai resp, scoreboard báo DATA_IN nhận sai lúc |
| Ghi `SHAPE` lúc bận vẫn được nhận (`axi_accel.v`) | `accel_err_test` | scoreboard và RAL: SHAPE đọc lại sai |

DMA: `dma_full_test`, `NJOBS=300`, seed 3: 315 lần chạy khớp, 21.100 burst, 240.748 word được so,
0 lỗi. Coverage 100% ở cả `cg_job`, `cg_burst`, `cg_bp`, `cg_reg`. Mô phỏng khoảng 1 phút.
Với `NO_SVVERIF`: 315 lần chạy khớp, coverage đếm tay 100% mọi bin.

| Lỗi cài vào `axi_dma.v` | Test bắt được | Thông báo |
| --- | --- | --- |
| Bỏ giới hạn mốc 4 KB khi tính độ dài burst | `dma_smoke_test`, `dma_err_test`, `dma_rand_test` | burst sai độ dài |
| Ngưỡng threshold `> 127` thay vì `> 128` | `dma_smoke_test`, `dma_err_test`, `dma_rand_test` | word ghi sai |
| `hiprio_o = PRIO` (thiếu `&& BUSY`) | `dma_smoke_test`, `dma_err_test`, `dma_rand_test` | hiprio_o thừa 1 cycle |
| Ghi SRC/DST/LEN lúc bận vẫn được nhận | `dma_err_test` | SRC đọc lại sai |
