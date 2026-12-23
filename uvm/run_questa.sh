#!/bin/sh
# =============================================================================
# run_questa.sh : bien dich + chay moi truong UVM bang Questa (vlog / vsim).
# Chay tu thu muc goc repo:   sh uvm/run_questa.sh [test ...]
#
#   Mac dinh danh cho Questa Altera Starter: Starter co UVM nhung KHONG co license
#   randomize() / covergroup, nen bien dich voi +define+NO_SVVERIF (ngau nhien
#   bang $urandom, coverage dem bang tay) va chay vsim -nocvg.
#   Bien moi truong:
#     SVVERIF=1  co license Questa day du: dung randomize + covergroup that
#     SVA=1      bat assertion giao thuc trong axil_if / axis_if (mac dinh tat,
#                vi chua chac Starter cho phep)
#     UVM_HOME   neu Questa khong tu tim duoc UVM: tro toi thu muc src cua UVM,
#                script se bien dich uvm_pkg.sv tu nguon
#     SEED       seed (mac dinh 1),  NJOBS  so job cho test ngau nhien
#   Test: hello (kiem tra cai dat), accel_reg_test, accel_smoke_test,
#         accel_err_test, accel_vec_test, accel_rand_test, accel_full_test
#   Khong ghi test nao: chay hello + 5 test dau.
# =============================================================================
set -e
SEED=${SEED:-1}
OUT=build/uvm_qs
mkdir -p "$OUT"
DEFS=""
VSIMF="-c -sv_seed $SEED"
[ "${SVVERIF:-0}" = "1" ] || { DEFS="$DEFS +define+NO_SVVERIF"; VSIMF="$VSIMF -nocvg"; }
[ "${SVA:-0}" = "1" ]     || DEFS="$DEFS +define+NO_SVA"

rm -rf "$OUT/work"
vlib "$OUT/work" >/dev/null
UVMSRC=""
if [ -n "${UVM_HOME:-}" ]; then
    vlog -sv -work "$OUT/work" +define+UVM_NO_DPI +incdir+"$UVM_HOME" "$UVM_HOME/uvm_pkg.sv" >"$OUT/uvm.log" \
        || { tail -20 "$OUT/uvm.log"; exit 1; }
    UVMSRC="+define+UVM_NO_DPI +incdir+$UVM_HOME"
fi

TESTS=${*:-"hello accel_reg_test accel_smoke_test accel_err_test accel_vec_test accel_rand_test"}
case "$TESTS" in *accel_*)
    echo "== vlog moi truong accelerator =="
    vlog -sv -work "$OUT/work" $DEFS $UVMSRC +incdir+uvm/common +incdir+uvm/accel \
        uvm/common/axil_if.sv uvm/common/axis_if.sv \
        uvm/common/axil_agent_pkg.sv uvm/common/axis_agent_pkg.sv \
        uvm/accel/accel_pkg.sv rtl/accel/*.v uvm/accel/accel_tb_top.sv >"$OUT/vlog.log" \
        || { grep -E "Error" "$OUT/vlog.log" | head -20; exit 1; } ;;
esac
case "$TESTS" in *accel_vec_test*)
    python3 model/conv_golden.py --h 7 --w 9 --pad 0 --relu 1 --seed 31 --out build/vec/uvm >/dev/null ;;
esac

fail=0
for t in $TESTS; do
    log="$OUT/$t.log"
    if [ "$t" = "hello" ]; then
        vlog -sv -work "$OUT/work" $DEFS $UVMSRC uvm/hello/hello_uvm.sv >"$OUT/vlog_hello.log" \
            || { grep -E "Error" "$OUT/vlog_hello.log" | head; exit 1; }
        vsim $VSIMF -lib "$OUT/work" hello_top -do "run -all; quit -f" >"$log" 2>&1 || true
        grep -E "HELLO UVM|Error|Fatal" "$log" | head -5
        continue
    fi
    vsim $VSIMF -lib "$OUT/work" accel_tb_top +UVM_TESTNAME=$t +NJOBS=${NJOBS:-40} +VEC=build/vec/uvm \
        -do "run -all; quit -f" >"$log" 2>&1 || true
    res=$(grep -o "==== $t: [A-Z]* ====" "$log" || echo "==== $t: KHONG XONG ====")
    echo "$res   (log: $log)"
    grep -E "\[SB\] Scoreboard|\[VEC\] ref|cg_|cp_|x_" "$log" | sed 's/^.*\] /    /' || true
    case "$res" in *PASSED*) ;; *) fail=1; grep -E "UVM_(ERROR|FATAL) |Error|Fatal" "$log" | head -5 ;; esac
done
exit $fail
