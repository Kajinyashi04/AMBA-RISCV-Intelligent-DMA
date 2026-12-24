# Verification plan (V-plan)

Kế hoạch kiểm chứng cho hai khối được kiểm bằng UVM:

- accelerator conv 16×16 (`rtl/accel/axi_accel.v`, slave S3 tại `0x6000_0000`)
- DMA (`rtl/dma/axi_dma.v`, slave S1 tại `0x4000_0000`, master AXI4 burst, 2 cổng AXI-Stream)

Mỗi tính năng có một mã (`ACC-Fxx`, `DMA-Fxx`). Mỗi dòng ghi tính năng được kiểm bằng gì,
test nào chạy tới nó, bin coverage nào chứng minh nó đã được chạy tới, và kết quả.
Cấu trúc thư mục và cách chạy nằm trong [README.md](README.md).

## 1. Phạm vi và chiến lược

| Mục | Nội dung |
| --- | --- |
| DUT | mỗi khối thử riêng, không qua interconnect: cổng slave AXI4-Lite nối thẳng agent master, cổng AXI4 master của DMA nối thẳng agent bộ nhớ |
| Kích thích | constrained random (`conv_job`, `dma_job`) cộng các trường hợp định trước (smoke, err) |
| Kiểm tra | scoreboard dựng lại từng job/lần chạy chỉ từ monitor trên bus, so với mô hình tham chiếu; RAL + predictor cho thanh ghi; SVA giao thức trên interface |
| Mô hình tham chiếu | `accel_ref` (SV, đúng bit như `model/conv_golden.py`); DMA: luật burst và dữ liệu viết trong `dma_scoreboard` |
| Coverage | functional coverage lấy mẫu từ những gì monitor quan sát được, không từ ý định của test |
| Tiêu chí xong | mọi test PASSED, 0 `UVM_ERROR`/`UVM_FATAL`, scoreboard 0 sai, 100% bin của mọi covergroup ở `*_full_test`, mọi lỗi cài vào (mutation) bị ít nhất một test bắt |
| Công cụ | Verilator 5.054 + UVM 2020.3.2 (bản đầy đủ); Questa Altera Starter 2025.2, UVM 1.1d (`NO_SVVERIF`: `$urandom` thay `randomize()`, bộ đếm bin thay `covergroup`, SVA tắt) |

Ngoài phạm vi: reset giữa lúc đang chạy, code coverage, kiểm chứng hình thức. Ảnh đúng 64×64
(H·W = 4096) hợp lệ nhưng chưa được chọn tới; lớn nhất đã chạy là cỡ 59×60.

## 2. Thành phần môi trường

| Thành phần | File | Vai trò |
| --- | --- | --- |
| VIP AXI4-Lite | `vip/axi4lite/` | agent master: driver (AW/W độc lập, trễ ngẫu nhiên), monitor, sequencer, adapter RAL |
| VIP AXI-Stream | `vip/axis/` | agent master hoặc slave, back-pressure ngẫu nhiên theo `axis_cfg` |
| VIP AXI4 slave | `vip/axi4/` | bộ nhớ thưa, burst INCR, trễ ngẫu nhiên, vùng địa chỉ trả SLVERR, monitor theo burst |
| RAL | `accel/ral/`, `dma/ral/` | mô hình thanh ghi, predictor tường minh (tắt auto-predict) |
| Scoreboard | `accel/env/accel_scoreboard.svh`, `dma/env/dma_scoreboard.svh` | dựng lại job từ bus, so với tham chiếu |
| Coverage | `accel/env/accel_cov.svh`, `dma/env/dma_cov.svh` | covergroup, hoặc `man_cp` khi `NO_SVVERIF` |
| SVA | `vip/*/…_if.sv` | VALID phải giữ cho tới khi bắt tay, dữ liệu không đổi khi đang chờ (tắt bằng `NO_SVA`) |

## 3. Accelerator

| ID | Tính năng (đặc tả) | Cách kiểm | Test | Coverage | Kết quả |
| --- | --- | --- | --- | --- | --- |
| ACC-F01 | Giá trị reset của mọi thanh ghi | RAL `uvm_reg_hw_reset_seq` | `accel_reg_test` | `cg_reg` (đọc từng thanh ghi) | Đạt |
| ACC-F02 | Bit đọc/ghi được của CTRL, SHAPE; thanh ghi chỉ đọc không đổi khi ghi | RAL `uvm_reg_bit_bash_seq` (CTRL, DATA_IN, DATA_OUT loại trừ vì có tác dụng phụ) | `accel_reg_test` | `cg_reg.EV_RO_W` | Đạt |
| ACC-F03 | Conv 3×3, 16 kênh vào × 16 kênh ra, int8, cộng dồn int32 | scoreboard so từng word ra với `accel_ref::conv` | smoke, rand, full | `cg_job` (H, W, H×W, loại dữ liệu) | Đạt |
| ACC-F04 | Kích thước ảnh H, W 3..64, H·W ≤ 4096 | scoreboard | rand, full | `cg_job.cp_h`, `cp_w`: 3 / 4–8 / 9–16 / 17–32 / 33–64 | Đạt |
| ACC-F05 | Padding same (CTRL.PAD) | scoreboard | smoke, rand | `cg_job` PAD, chế độ×PAD×RELU | Đạt |
| ACC-F06 | ReLU (CTRL.RELU) | scoreboard | smoke, rand | `cg_job` RELU; `cg_quant` ReLU cắt về 0 | Đạt |
| ACC-F07 | Requant theo kênh: `(acc·M + 2^(S−1)) >>> S`, M 16 bit không dấu, S 0..31 | scoreboard | smoke (S = 0..31), rand | `cg_quant.cp_s`: 0 / 1–15 / 16–26 / 27–31 | Đạt |
| ACC-F08 | Bão hòa về [−128, 127] | scoreboard | smoke (dữ liệu biên), rand | `cg_quant` bão hòa +127, −128 | Đạt |
| ACC-F09 | Chế độ stream: dữ liệu vào `s_axis`, ra `m_axis` | scoreboard; SVA trên `axis_if` | smoke, rand | `cg_job` chế độ | Đạt |
| ACC-F10 | Chế độ PIO: ghi DATA_IN, đọc DATA_OUT | scoreboard | smoke, rand | `cg_job` chế độ; `cg_reg` DIN_W, DOUT_R | Đạt |
| ACC-F11 | Chịu back-pressure ở cả hai phía stream | scoreboard (không mất, không lặp word) | rand, full | `cg_bp` vào × ra (không / nhẹ / nặng) | Đạt |
| ACC-F12 | DATA_IN khi không nhận được → SLVERR; DATA_OUT khi không có gì → SLVERR | scoreboard kiểm resp; vseq kiểm resp | `accel_err_test` | `cg_reg` DIN_IDLE_ERR, DOUT_IDLE_ERR | Đạt |
| ACC-F13 | Ghi DATA_IN thừa khi ảnh đã nạp đủ → SLVERR | scoreboard | `accel_err_test` | `cg_reg` DIN_FULL_ERR | Đạt |
| ACC-F14 | Ghi CTRL / SHAPE lúc bận bị bỏ qua | scoreboard + RAL đọc lại | `accel_err_test` | `cg_reg` CTRL_BUSY_IGN, SHAPE_BUSY_IGN | Đạt |
| ACC-F15 | Ô địa chỉ trống đọc ra 0, ghi không tác dụng | scoreboard | `accel_err_test` | `cg_reg` UNMAPPED_R, UNMAPPED_W | Đạt |
| ACC-F16 | STATUS: không báo DONE khi chưa ra đủ word; sau job BUSY=0 DONE=1 | scoreboard, vseq | smoke, rand | `cg_reg` STATUS_R | Đạt |
| ACC-F17 | CYC_COMPUTE sau job = Hout·Wout·9 | scoreboard | smoke, rand | `cg_reg` CYC_C_R | Đạt |
| ACC-F18 | Mô hình SV đúng bit với golden Python | so file vector | `accel_vec_test` | – | Đạt |
| ACC-F19 | Giao thức AXI4-Lite / AXI-Stream (VALID giữ tới bắt tay) | SVA trên interface | mọi test (Verilator) | – | Đạt trên Verilator; tắt trên Questa Starter |

## 4. DMA

| ID | Tính năng (đặc tả) | Cách kiểm | Test | Coverage | Kết quả |
| --- | --- | --- | --- | --- | --- |
| DMA-F01 | Giá trị reset của thanh ghi | RAL `uvm_reg_hw_reset_seq` | `dma_reg_test` | `cg_reg` | Đạt |
| DMA-F02 | Bit đọc/ghi của SRC, DST, LEN, OUT_LEN; 0x0C là CTRL (chỉ ghi) và CODE (chỉ đọc) | RAL bit-bash (CTRL, CODE loại trừ) | `dma_reg_test` | `cg_reg` | Đạt |
| DMA-F03 | memcpy: đích = nguồn | scoreboard so dữ liệu ghi và bộ nhớ đích khi xong | smoke, rand | `cg_job` chế độ × PRIO | Đạt |
| DMA-F04 | threshold: từng byte so không dấu, > 128 thành 0xFF, còn lại (kể cả đúng 128) thành 0x00 | scoreboard | smoke, rand | `cg_job.cp_thr`: có byte 128, có byte 129 | Đạt |
| DMA-F05 | stream: nguồn ra `m_axis` đúng thứ tự, `s_axis` vào ghi xuống đích, OUT_LEN word | scoreboard | smoke, rand | `cg_job` LEN với OUT_LEN (nhỏ hơn / bằng / lớn hơn / 0) | Đạt |
| DMA-F06 | Độ dài burst = min(16, số word còn lại, số word tới mốc 4 KB); burst sau nối tiếp burst trước | scoreboard kiểm từng burst | smoke, rand | `cg_burst`: đọc/ghi × (đủ 16 / phần cuối / mốc 4 KB) | Đạt |
| DMA-F07 | Không burst nào vượt mốc 4 KB | scoreboard | smoke (cắt ở mốc), rand | `cg_job` cắt ở mốc 4 KB | Đạt |
| DMA-F08 | Độ dài 0, 1, lẻ, tới 16 KB | scoreboard | smoke, err, rand | `cg_job` số word: 0 / 1 / 2–15 / 16 / 17–256 / 257–1024 / lớn hơn | Đạt |
| DMA-F09 | SRC, DST hoặc LEN có 2 bit thấp khác 0 (DMA làm theo word) | scoreboard | rand | `cg_job.cp_mis` | Đạt |
| DMA-F10 | SLVERR khi đọc hoặc ghi: dừng ngay sau burst đó, CODE báo lỗi | scoreboard | `dma_err_test`, rand | `cg_job` lỗi đọc/ghi theo chế độ; `cg_reg` CODE 0..3 | Đạt (xem 6.1) |
| DMA-F11 | Chạy lại bình thường sau một lần lỗi | scoreboard | `dma_err_test` | – | Đạt |
| DMA-F12 | Ghi SRC/DST/LEN/OUT_LEN hoặc START lúc bận bị bỏ qua | scoreboard + RAL | `dma_err_test` | `cg_reg` CFG_BUSY_IGN, START_BUSY_IGN | Đạt |
| DMA-F13 | CYCLES = số cycle từ START tới DONE | scoreboard (đếm cạnh clock ở side monitor) | smoke, rand | `cg_reg` CYC_R | Đạt |
| DMA-F14 | `hiprio_o` = BUSY && PRIO, đúng từng cycle | side monitor + scoreboard | smoke, rand | `cg_job` PRIO | Đạt |
| DMA-F15 | Chịu back-pressure từ bộ nhớ (R, W) và từ hai cổng stream | scoreboard | rand, full | `cg_bp` | Đạt |
| DMA-F16 | Ô trống đọc ra 0, ghi thanh ghi chỉ đọc không tác dụng | scoreboard | `dma_err_test` | `cg_reg` RO_W, UNMAPPED_R/W | Đạt |
| DMA-F17 | Giao thức AXI4 (burst, wlast/rlast), AXI4-Lite, AXI-Stream | SVA trên interface; monitor AXI4 kiểm wlast/rlast | mọi test (Verilator) | – | Đạt, trừ 6.1 |

## 5. Kết quả

| Lần chạy | Công cụ | Kết quả |
| --- | --- | --- |
| `accel_full_test`, NJOBS=200, seed 7 | Verilator 5.054 | 208 job khớp, 126.096 word ra, 0 lỗi; `cg_job`, `cg_bp`, `cg_quant`, `cg_reg` 100% |
| `accel_full_test`, NJOBS=200, seed 7, `NO_SVVERIF` | Verilator 5.054 | 208 job khớp, 144.448 word ra, 0 lỗi, mọi bin đếm tay 100% |
| `accel_full_test`, NJOBS=200 | Questa Starter 2025.2 | 208 job khớp, 149.308 word ra, 0 lỗi, mọi bin 100% |
| `dma_full_test`, NJOBS=300, seed 3 | Verilator 5.054 | 315 lần chạy khớp, 21.100 burst, 240.748 word, 0 lỗi; `cg_job`, `cg_burst`, `cg_bp`, `cg_reg` 100% |
| `dma_full_test`, NJOBS=300, seed 3, `NO_SVVERIF` | Verilator 5.054 | 315 lần chạy khớp, 15.171 burst, 162.431 word, 0 lỗi, mọi bin 100% |
| `dma_full_test`, NJOBS=300 | Questa Starter 2025.2 | 315 lần chạy khớp, 15.785 burst, 170.153 word, 0 lỗi, mọi bin 100% |
| hello + 5 test accelerator + 4 test DMA | Questa Starter 2025.2 | tất cả PASSED |

Số word khác nhau giữa các dòng vì bộ sinh số ngẫu nhiên khác nhau (`randomize()` với `$urandom`, Verilator với Questa): cùng ràng buộc, khác chuỗi.

Lỗi cài vào RTL (mutation), mỗi lỗi bị ít nhất một test báo FAILED:

| ID | Lỗi cài vào | Tính năng | Test bắt được |
| --- | --- | --- | --- |
| M1 | bỏ làm tròn ở requant (`accel_core.v`) | ACC-F07 | `accel_smoke_test`, `accel_err_test` |
| M2 | DATA_IN khi rảnh trả OKAY | ACC-F12 | `accel_err_test` |
| M3 | ghi SHAPE lúc bận vẫn được nhận | ACC-F14 | `accel_err_test` |
| M4 | bỏ giới hạn mốc 4 KB | DMA-F06, F07 | `dma_smoke_test`, `dma_err_test`, `dma_rand_test` |
| M5 | ngưỡng `> 127` thay vì `> 128` | DMA-F04 | `dma_smoke_test`, `dma_err_test`, `dma_rand_test` |
| M6 | `hiprio_o = PRIO` (thiếu BUSY) | DMA-F14 | `dma_smoke_test`, `dma_err_test`, `dma_rand_test` |
| M7 | ghi SRC/DST/LEN lúc bận vẫn được nhận | DMA-F12 | `dma_err_test` |

## 6. Vấn đề còn mở

### 6.1 DMA hạ `m_axis_tvalid` khi dừng vì SLVERR (giữ nguyên RTL)

Ở chế độ stream, khi DMA dừng vì SLVERR nó hạ `m_axis_tvalid` ngay, kể cả khi word đang treo
chưa được nhận. AXI-Stream yêu cầu TVALID đã bật thì phải giữ tới khi bắt tay. Assertion `a_hold`
bắt được điều này. Quyết định: giữ RTL, ghi vào luận văn như một hạn chế đã biết do UVM tìm ra.
Trong testbench, assertion được bỏ qua khi `done_o = 1` (`allow_drop`), nên lúc chạy bình thường
vẫn được kiểm đầy đủ.

### 6.2 Chưa làm

- reset giữa lúc đang chạy
- code coverage (line / toggle / FSM)
- ảnh đúng 64×64
- SVA và `randomize()` trên Questa Starter (thiếu license)
