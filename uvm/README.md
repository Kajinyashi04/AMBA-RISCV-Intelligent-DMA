# Kiểm chứng UVM

Môi trường UVM cho **accelerator conv 16×16** (slave S3, `rtl/accel/axi_accel.v`).
DMA sẽ làm tiếp, dùng lại agent AXI4-Lite trong `common/`.

## Cấu trúc

```
uvm/
  hello/hello_uvm.sv          test nhỏ: trình mô phỏng có chạy được UVM, randomize, covergroup, uvm_reg không
  common/axil_if.sv           giao diện AXI4-Lite + assertion giao thức
  common/axis_if.sv           giao diện AXI-Stream + assertion
  common/axil_agent_pkg.sv    agent AXI4-Lite master (driver, monitor, sequencer) + adapter cho RAL
  common/axis_agent_pkg.sv    agent AXI-Stream (master hoặc slave) có back-pressure ngẫu nhiên
  accel/accel_regs.svh        mô hình thanh ghi RAL của S3
  accel/accel_job.svh         conv_job (cấu hình ngẫu nhiên có ràng buộc) + accel_ref (mô hình tham chiếu)
  accel/accel_scoreboard.svh  dựng lại từng job từ bus, so từng word ra với accel_ref
  accel/accel_cov.svh         functional coverage
  accel/accel_env.svh         env: 3 agent + RAL + predictor + scoreboard + coverage
  accel/accel_seqs.svh        virtual sequence
  accel/accel_tests.svh       các test
  accel/accel_tb_top.sv       top: DUT + giao diện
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

## Các test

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

## Chạy bằng Verilator (bản đầy đủ)

Verilator chạy được UVM, `randomize()` và `covergroup` từ bản 5.036. Đã thử với 5.054.

```sh
# cài một lần
sudo apt install z3 g++ make autoconf flex bison help2man   # z3 cần cho randomize()
git clone https://github.com/verilator/verilator && cd verilator
git checkout v5.054 && autoconf && ./configure && make -j4 && sudo make install && cd ..
git clone https://github.com/chipsalliance/uvm-verilator

# chạy (từ thư mục gốc repo)
UVM_HOME=$PWD/../uvm-verilator/src sh uvm/run_verilator.sh                    # 5 test
UVM_HOME=$PWD/../uvm-verilator/src NJOBS=200 SEED=7 sh uvm/run_verilator.sh accel_full_test
UVM_HOME=$PWD/../uvm-verilator/src TB=hello sh uvm/run_verilator.sh           # chỉ test hello
```

Lần biên dịch đầu mất khoảng 2–4 phút. Sau đó mỗi test chỉ chạy lại file đã biên dịch.

## Chạy bằng Questa

Questa Altera Starter có UVM nhưng **không có license cho `randomize()` và `covergroup`**.
Vì vậy `run_questa.sh` mặc định biên dịch với `+define+NO_SVVERIF`:

- job được ngẫu nhiên hóa bằng `$urandom` (`conv_job::manual_rand`), cùng phân bố với ràng buộc;
- coverage đếm bằng mảng (`man_cp`), cùng danh sách bin, vẫn in ra %.

```sh
sh uvm/run_questa.sh hello              # mong "HELLO UVM: 2/2 PASS"
sh uvm/run_questa.sh                    # hello + 5 test
SVVERIF=1 sh uvm/run_questa.sh hello    # thử bản đầy đủ: lỗi license thì Starter không hỗ trợ
SVA=1 sh uvm/run_questa.sh accel_err_test   # thử bật assertion giao thức
```

Nếu `vlog` báo không tìm thấy `uvm_macros.svh` hoặc `uvm_pkg`, đặt `UVM_HOME` tới thư mục
`src` của UVM (ví dụ `uvm-verilator/src` ở trên). Script sẽ tự biên dịch UVM từ nguồn.

## Kết quả (Verilator 5.054, UVM 2020.3.2)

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
