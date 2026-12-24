#!/bin/sh
# =============================================================================
# run_questa.sh : bien dich + chay moi truong UVM bang Questa (vlog / vsim).
# Chay tu thu muc goc repo:   sh uvm/run_questa.sh [test ...]
#
#   Mac dinh danh cho Questa Altera Starter: Starter co UVM nhung KHONG co license
#   randomize() / covergroup, nen bien dich voi +define+NO_SVVERIF (ngau nhien
#   bang $urandom, coverage dem bang tay) va chay vsim -nocvg.
#   Test: hello, accel_{reg,smoke,err,vec,rand,full}_test, dma_{reg,smoke,err,rand,full}_test
#   Viet tat: "accel" = 5 test accelerator, "dma" = 4 test DMA,
#             khong ghi gi = hello + accel + dma.
#   Bien moi truong:
#     SVVERIF=1  co license Questa day du: dung randomize + covergroup that
#     SVA=1      bat assertion giao thuc trong cac interface (mac dinh tat)
#     UVM_HOME   neu Questa khong tu tim duoc UVM: tro toi thu muc src cua UVM
#     SEED       seed (mac dinh 1),  NJOBS  so lan chay cho test ngau nhien
# =============================================================================
set -e
SEED=${SEED:-1}
OUT=build/uvm_qs
mkdir -p "$OUT"
DEFS=""
VSIMF="-c -sv_seed $SEED"
[ "${SVVERIF:-0}" = "1" ] || { DEFS="$DEFS +define+NO_SVVERIF"; VSIMF="$VSIMF -nocvg"; }
[ "${SVA:-0}" = "1" ]     || DEFS="$DEFS +define+NO_SVA"

ACCEL_TESTS="accel_reg_test accel_smoke_test accel_err_test accel_vec_test accel_rand_test"
DMA_TESTS="dma_reg_test dma_smoke_test dma_err_test dma_rand_test"
TESTS=""
for a in ${*:-hello accel dma}; do
    case "$a" in
        accel) TESTS="$TESTS $ACCEL_TESTS" ;;
        dma)   TESTS="$TESTS $DMA_TESTS" ;;
        hello|accel_reg_test|accel_smoke_test|accel_err_test|accel_vec_test|accel_rand_test|accel_full_test|\
        dma_reg_test|dma_smoke_test|dma_err_test|dma_rand_test|dma_full_test) TESTS="$TESTS $a" ;;
        *) echo "!! khong co test '$a'"; exit 2 ;;
    esac
done

rm -rf "$OUT/work"
vlib "$OUT/work" >/dev/null
UVMSRC=""
if [ -n "${UVM_HOME:-}" ]; then
    vlog -sv -work "$OUT/work" +define+UVM_NO_DPI +incdir+"$UVM_HOME" "$UVM_HOME/uvm_pkg.sv" >"$OUT/uvm.log" \
        || { tail -20 "$OUT/uvm.log"; exit 1; }
    UVMSRC="+define+UVM_NO_DPI +incdir+$UVM_HOME"
fi
VLOG="vlog -sv -work $OUT/work $DEFS $UVMSRC +incdir+uvm/vip/axi4lite +incdir+uvm/vip/axis +incdir+uvm/vip/axi4 +incdir+uvm/accel +incdir+uvm/dma"
COMMON="uvm/common/man_cov_pkg.sv uvm/vip/axi4lite/axil_if.sv uvm/vip/axis/axis_if.sv
        uvm/vip/axi4lite/axil_agent_pkg.sv uvm/vip/axis/axis_agent_pkg.sv"

case "$TESTS" in *accel_*)
    echo "== vlog moi truong accelerator =="
    $VLOG $COMMON uvm/accel/accel_pkg.sv rtl/accel/*.v uvm/accel/tb/accel_tb_top.sv >"$OUT/vlog_accel.log" \
        || { grep -E "Error" "$OUT/vlog_accel.log" | head -20; exit 1; } ;;
esac
case "$TESTS" in *dma_*)
    echo "== vlog moi truong DMA =="
    $VLOG $COMMON uvm/vip/axi4/axi4_if.sv uvm/vip/axi4/axi4_slave_pkg.sv uvm/dma/tb/dma_side_if.sv \
        uvm/dma/dma_pkg.sv rtl/dma/axi_dma.v uvm/dma/tb/dma_tb_top.sv >"$OUT/vlog_dma.log" \
        || { grep -E "Error" "$OUT/vlog_dma.log" | head -20; exit 1; } ;;
esac
case "$TESTS" in *hello*)
    $VLOG uvm/hello/hello_uvm.sv >"$OUT/vlog_hello.log" || { grep -E "Error" "$OUT/vlog_hello.log" | head; exit 1; } ;;
esac
case "$TESTS" in *accel_vec_test*)
    python3 model/conv_golden.py --h 7 --w 9 --pad 0 --relu 1 --seed 31 --out build/vec/uvm >/dev/null ;;
esac

fail=0
for t in $TESTS; do
    log="$OUT/$t.log"
    case "$t" in
        hello) vsim $VSIMF -lib "$OUT/work" hello_top -do "run -all; quit -f" >"$log" 2>&1 || true
               grep -E "HELLO UVM|\*\* (Error|Fatal)" "$log" | sed 's/^.*\] /    /' | head -5; continue ;;
        accel_*) top=accel_tb_top ;;
        dma_*)   top=dma_tb_top ;;
    esac
    vsim $VSIMF -lib "$OUT/work" $top +UVM_TESTNAME=$t +NJOBS=${NJOBS:-40} +VEC=build/vec/uvm \
        -do "run -all; quit -f" >"$log" 2>&1 || true
    res=$(grep -o "==== $t: [A-Z]* ====" "$log" || echo "==== $t: KHONG XONG ====")
    echo "$res   (log: $log)"
    grep -E "\[SB\] Scoreboard|\[VEC\] ref|^# +(cg|cp|x)_[a-z0-9_]+ +[0-9.]+%|^ +(cg|cp|x)_[a-z0-9_]+ +[0-9.]+%" "$log" \
        | sed -e 's/^.*\] /    /' -e 's/^# /  /' || true
    case "$res" in *PASSED*) ;; *) fail=1; grep -E "UVM_(ERROR|FATAL) |\*\* (Error|Fatal)" "$log" | head -5 ;; esac
done
exit $fail
