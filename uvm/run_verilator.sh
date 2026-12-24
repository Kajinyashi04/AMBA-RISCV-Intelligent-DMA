#!/bin/sh
# =============================================================================
# run_verilator.sh : bien dich + chay moi truong UVM bang Verilator (ban day du:
# randomize, covergroup, RAL). Chay tu thu muc goc repo.
#
#   UVM_HOME=<duong dan>/uvm-verilator/src sh uvm/run_verilator.sh [test ...]
#   Test: hello, accel_{reg,smoke,err,vec,rand,full}_test, dma_{reg,smoke,err,rand,full}_test
#   Viet tat: "accel" = 5 test accelerator, "dma" = 4 test DMA, khong ghi gi = ca hai.
#   Bien moi truong:
#     VERILATOR  lenh verilator (mac dinh "verilator")
#     SEED       seed ngau nhien (mac dinh 1)
#     NJOBS      so lan chay cua test *_rand_test / *_full_test
#   Can: Verilator >= 5.036 (da thu 5.054), z3 (randomize), g++, make.
# =============================================================================
set -e
VERILATOR=${VERILATOR:-verilator}
SEED=${SEED:-1}
: "${UVM_HOME:?dat UVM_HOME toi thu muc src cua UVM (vd uvm-verilator/src)}"
OUT=build/uvm_vl
mkdir -p "$OUT"

ACCEL_TESTS="accel_reg_test accel_smoke_test accel_err_test accel_vec_test accel_rand_test"
DMA_TESTS="dma_reg_test dma_smoke_test dma_err_test dma_rand_test"
TESTS=""
for a in ${*:-accel dma}; do
    case "$a" in
        accel) TESTS="$TESTS $ACCEL_TESTS" ;;
        dma)   TESTS="$TESTS $DMA_TESTS" ;;
        hello|accel_reg_test|accel_smoke_test|accel_err_test|accel_vec_test|accel_rand_test|accel_full_test|\
        dma_reg_test|dma_smoke_test|dma_err_test|dma_rand_test|dma_full_test) TESTS="$TESTS $a" ;;
        *) echo "!! khong co test '$a'"; exit 2 ;;
    esac
done

VFLAGS="--binary --timing -j 0 -Wno-fatal -Wno-lint -Wno-style
        +define+UVM_NO_DPI +incdir+$UVM_HOME +incdir+uvm/vip/axi4lite +incdir+uvm/vip/axis +incdir+uvm/vip/axi4 +incdir+uvm/accel +incdir+uvm/dma"
COMMON="$UVM_HOME/uvm_pkg.sv uvm/common/man_cov_pkg.sv uvm/vip/axi4lite/axil_if.sv uvm/vip/axis/axis_if.sv
        uvm/vip/axi4lite/axil_agent_pkg.sv uvm/vip/axis/axis_agent_pkg.sv"

build() {   # $1 = ten, phan con lai = file
    name=$1; shift
    echo "== Bien dich $name (lan dau mat 2-4 phut) =="
    $VERILATOR $VFLAGS --Mdir "$OUT/$name" --top-module ${name}_top "$@" >"$OUT/${name}_build.log" 2>&1 \
        || { grep -E "%Error" "$OUT/${name}_build.log" | head -30; exit 1; }
}
case "$TESTS" in *hello*) build hello "$UVM_HOME/uvm_pkg.sv" uvm/hello/hello_uvm.sv ;; esac
case "$TESTS" in *accel_*) build accel_tb $COMMON uvm/accel/accel_pkg.sv rtl/accel/*.v uvm/accel/tb/accel_tb_top.sv ;; esac
case "$TESTS" in *dma_*) build dma_tb $COMMON uvm/vip/axi4/axi4_if.sv uvm/vip/axi4/axi4_slave_pkg.sv \
                                uvm/dma/tb/dma_side_if.sv uvm/dma/dma_pkg.sv rtl/dma/axi_dma.v uvm/dma/tb/dma_tb_top.sv ;; esac
case "$TESTS" in *accel_vec_test*)
    python3 model/conv_golden.py --h 7 --w 9 --pad 0 --relu 1 --seed 31 --out build/vec/uvm >/dev/null ;;
esac

fail=0
for t in $TESTS; do
    log="$OUT/$t.log"
    case "$t" in
        hello)  "$OUT/hello/Vhello_top" >"$log" 2>&1 || true
                grep -E "HELLO UVM" "$log" | sed 's/^.*\] /    /'; continue ;;
        accel_*) bin="$OUT/accel_tb/Vaccel_tb_top" ;;
        dma_*)   bin="$OUT/dma_tb/Vdma_tb_top" ;;
    esac
    "$bin" +UVM_TESTNAME=$t +verilator+seed+$SEED +NJOBS=${NJOBS:-40} +VEC=build/vec/uvm >"$log" 2>&1 || true
    res=$(grep -o "==== $t: [A-Z]* ====" "$log" || echo "==== $t: KHONG XONG ====")
    echo "$res   (log: $log)"
    grep -E "\[SB\] Scoreboard|\[VEC\] ref|^ +(cg|cp|x)_[a-z0-9_]+ +[0-9.]+%" "$log" | sed 's/^.*\] /    /' || true
    case "$res" in *PASSED*) ;; *) fail=1; grep -E "UVM_(ERROR|FATAL) " "$log" | head -5 ;; esac
done
exit $fail
