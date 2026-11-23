#!/usr/bin/env bash
#==============================================================================
# questa_suite.sh — full Questa regression in parallel, one library per suite (OWNER: Opus).
#     bash scripts/questa_suite.sh [tag]        (Git Bash; run in the background)
# Suites: run_unit, run_pid, run_tb (scratch bank), run_tb PID=1. Logs: .ai_workspace/questa_<tag>_<suite>.log.
# On PASS writes HEAD to .ai_workspace/last_questa.sha (commit-msg hook: <= 5 RTL commits without Questa).
# Edit EXP when a testbench is added (a missing testbench is a FAIL, not a smaller PASS count).
#==============================================================================
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT" || exit 1
TAG="${1:-adhoc}"; PY="${PY:-python}"; WS="$ROOT/.ai_workspace"
[ -f tb/vectors/qmul_vec.hex ] || "$PY" model/gen_unit_vectors.py > /dev/null
declare -A EXP=([run_unit]=3 [run_pid]=2 [run_tb]=12 [run_tb_pid]=12)
declare -A CMD=([run_unit]="do run_unit.do" [run_pid]="do run_pid.do" [run_tb]="do run_tb.do" [run_tb_pid]="set PID 1; do run_tb.do")
SUITES="run_unit run_pid run_tb run_tb_pid"
for s in $SUITES; do
    ( cd tb && vsim -c -l "transcript_$s" -do "set LIB w_${s#run_}; ${CMD[$s]}" > "$WS/questa_${TAG}_$s.log" 2>&1 ) &
done
wait
rc=0
for s in $SUITES; do
    out="$WS/questa_${TAG}_$s.log"
    np=$(grep -c "\[PASS\]" "$out"); nf=$(grep -cE "\[FAIL\]|\*\* (Error|Fatal)" "$out")
    echo "  $s: PASS lines $np/${EXP[$s]}, FAIL/Error lines $nf"
    if [ "$nf" -ne 0 ] || [ "$np" -ne "${EXP[$s]}" ]; then rc=1; bash scripts/logtail.sh "$out" 15; fi
done
[ $rc -eq 0 ] && git rev-parse HEAD > "$WS/last_questa.sha"
exit $rc
