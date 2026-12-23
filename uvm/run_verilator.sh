#!/bin/sh
# =============================================================================
# run_verilator.sh : bien dich + chay moi truong UVM bang Verilator (ban day du:
# randomize, covergroup, RAL). Chay tu thu muc goc repo.
#
#   UVM_HOME=<duong dan>/uvm-verilator/src sh uvm/run_verilator.sh [test ...]
#   vd: sh uvm/run_verilator.sh accel_smoke_test accel_rand_test
#   Khong ghi test nao: chay accel_reg_test accel_smoke_test accel_err_test
#                       accel_vec_test accel_rand_test
#   Bien moi truong:
#     VERILATOR  lenh verilator (mac dinh "verilator")
#     SEED       seed ngau nhien (mac dinh 1)
#     NJOBS      so job cua accel_rand_test / accel_full_test
#     TB=hello   chi chay test hello (kiem tra cai dat)
#   Can: Verilator >= 5.036 (da thu 5.054), z3 (randomize), g++, make.
# =============================================================================
set -e
VERILATOR=${VERILATOR:-verilator}
SEED=${SEED:-1}
: "${UVM_HOME:?dat UVM_HOME toi thu muc src cua UVM (vd uvm-verilator/src)}"
OUT=build/uvm_vl
mkdir -p "$OUT"

VFLAGS="--binary --timing -j 0 -Wno-fatal -Wno-lint -Wno-style -Wno-SYMRSVDWORD
        +define+UVM_NO_DPI +incdir+$UVM_HOME +incdir+uvm/common +incdir+uvm/accel"

if [ "${TB:-}" = "hello" ]; then
    $VERILATOR $VFLAGS --Mdir "$OUT/hello" --top-module hello_top \
        "$UVM_HOME/uvm_pkg.sv" uvm/hello/hello_uvm.sv >"$OUT/hello_build.log" 2>&1 \
        || { tail -30 "$OUT/hello_build.log"; exit 1; }
    "$OUT/hello/Vhello_top" | grep -E "HELLO|UVM_(ERROR|FATAL) :"
    exit 0
fi

echo "== Bien dich (lan dau mat 2-4 phut) =="
$VERILATOR $VFLAGS --Mdir "$OUT/accel" --top-module accel_tb_top \
    "$UVM_HOME/uvm_pkg.sv" \
    uvm/common/axil_if.sv uvm/common/axis_if.sv \
    uvm/common/axil_agent_pkg.sv uvm/common/axis_agent_pkg.sv \
    uvm/accel/accel_pkg.sv rtl/accel/*.v uvm/accel/accel_tb_top.sv \
    >"$OUT/accel_build.log" 2>&1 || { grep -E "%Error" "$OUT/accel_build.log" | head -30; exit 1; }

TESTS=${*:-"accel_reg_test accel_smoke_test accel_err_test accel_vec_test accel_rand_test"}
case "$TESTS" in *accel_vec_test*|*accel_full_test*)
    python3 model/conv_golden.py --h 7 --w 9 --pad 0 --relu 1 --seed 31 --out build/vec/uvm >/dev/null ;;
esac
fail=0
for t in $TESTS; do
    log="$OUT/$t.log"
    "$OUT/accel/Vaccel_tb_top" +UVM_TESTNAME=$t +verilator+seed+$SEED +NJOBS=${NJOBS:-40} \
        +VEC=build/vec/uvm >"$log" 2>&1 || true
    res=$(grep -o "==== $t: [A-Z]* ====" "$log" || echo "==== $t: KHONG XONG ====")
    echo "$res   (log: $log)"
    grep -E "\[SB\] Scoreboard|\[VEC\] ref|cg_|cp_|x_" "$log" | sed 's/^.*\] /    /' || true
    case "$res" in *PASSED*) ;; *) fail=1; grep -E "UVM_(ERROR|FATAL) " "$log" | head -5 ;; esac
done
exit $fail
