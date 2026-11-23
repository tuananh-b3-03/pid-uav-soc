#!/usr/bin/env bash
#==============================================================================
# fast_regress.sh — fast regression for the daily loop (OWNER: Opus). Git Bash:
#     bash scripts/fast_regress.sh [--strict new1.v,new2.v] [--lib w_fast]
#   1. Verilator lint of the SoC (WSL, scripts/lint_verilator.sh); skipped with a note if WSL/Verilator is missing
#   2. Questa unit + PID engine testbenches (run_unit.do, run_pid.do) in their own library
#   3. pytest model/ -q
# Not covered (sign-off only): run_tb.do SoC self-test with/without PID, HIL replay, Quartus timing.
#==============================================================================
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT" || exit 1
STRICT=""; LIB=w_fast
while [ $# -gt 0 ]; do
    case "$1" in
        --strict) STRICT="$2"; shift 2 ;;
        --lib)    LIB="$2"; shift 2 ;;
        *) echo "unknown option $1"; exit 2 ;;
    esac
done
PY="${PY:-python}"
WROOT="/mnt/$(echo "${ROOT:1:1}" | tr 'A-Z' 'a-z')${ROOT:2}"
case "$ROOT" in [A-Za-z]:*) WROOT="/mnt/$(echo "${ROOT:0:1}" | tr 'A-Z' 'a-z')${ROOT:2}" ;; esac

declare -a NAMES RCS TIMES
step() { local name="$1" t0 rc; shift; echo "=== $name"; t0=$(date +%s); "$@"; rc=$?
         NAMES+=("$name"); RCS+=("$rc"); TIMES+=("$(( $(date +%s) - t0 ))"); }

lint() {
    if ! MSYS_NO_PATHCONV=1 wsl.exe -d Ubuntu -- which verilator > /dev/null 2>&1; then
        echo "  (Verilator in WSL not found -> lint skipped)"; return 0; fi
    local a=(); [ -n "$STRICT" ] && a=(--strict "$STRICT")
    MSYS_NO_PATHCONV=1 wsl.exe -d Ubuntu -- bash "$WROOT/scripts/lint_verilator.sh" "${a[@]}" 2>&1 | tr -d '\0' | grep -vE "^ +[0-9]+ "
    return "${PIPESTATUS[0]}"
}
questa() {   # questa <do> <expected PASS lines>
    local out="$ROOT/.ai_workspace/fast_$1.log"
    ( cd tb && vsim -c -l "transcript_fast_$1" -do "set LIB $LIB; do $1.do" > "$out" 2>&1 )
    local np nf; np=$(grep -c "\[PASS\]" "$out"); nf=$(grep -cE "\[FAIL\]|\*\* (Error|Fatal)" "$out")
    echo "  $1: PASS $np/$2, FAIL/Error $nf"
    [ "$nf" -eq 0 ] && [ "$np" -eq "$2" ] || { bash scripts/logtail.sh "$out" 15; return 1; }
}
unit_vec() { [ -f tb/vectors/qmul_vec.hex ] || "$PY" model/gen_unit_vectors.py > /dev/null; }
pyt() { "$PY" -m pytest model -q 2>&1 | tail -3; return "${PIPESTATUS[0]}"; }

T0=$(date +%s)
step "lint (Verilator)" lint
unit_vec
step "Questa run_unit" questa run_unit 3
step "Questa run_pid" questa run_pid 2
step "pytest model/" pyt

echo; echo "=== fast_regress summary"; fail=0
for i in "${!NAMES[@]}"; do
    if [ "${RCS[$i]}" -eq 0 ]; then st=PASS; else st=FAIL; fail=1; fi
    printf "  %-4s %4s s  %s\n" "$st" "${TIMES[$i]}" "${NAMES[$i]}"
done
echo "  total $(( $(date +%s) - T0 )) s"
[ $fail -eq 0 ] && echo "[PASS] fast_regress" || echo "[FAIL] fast_regress"
exit $fail
