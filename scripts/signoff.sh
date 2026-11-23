#!/usr/bin/env bash
#==============================================================================
# signoff.sh — milestone sign-off in ONE command (OWNER: Opus). Git Bash, in the background:
#     bash scripts/signoff.sh <tag> [--skip-fast]
#   1. fast_regress                 lint + run_unit + run_pid + pytest (stop here on FAIL)
#   2. Quartus full compile    ┐    heavy
#      Questa suite (4 libs)   ┘    light, next to Quartus (never two Quartus at once)
#   3. pytest model/ again          timing / resource tests read the fresh Quartus reports
# Log: .ai_workspace/signoff_<tag>.log. Exit 0 only if every step passed.
#==============================================================================
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT" || exit 1
TAG="${1:?usage: signoff.sh <tag> [--skip-fast]}"; shift
SKIP_FAST=0; [ "${1:-}" = "--skip-fast" ] && SKIP_FAST=1
PY="${PY:-python}"; WS="$ROOT/.ai_workspace"; LOG="$WS/signoff_$TAG.log"; : > "$LOG"
say() { echo "$*" | tee -a "$LOG"; }
declare -a NAMES RES TIMES
record() { NAMES+=("$1"); RES+=("$2"); TIMES+=("$3"); say "  -> $2 ($3 s) $1"; }

T0=$(date +%s)
say "== signoff $TAG  $(date '+%F %T')  $(git rev-parse --short HEAD)$(git diff --quiet || echo ' +dirty')"
if [ "$SKIP_FAST" -eq 0 ]; then
    say "== 1 fast_regress"; t=$(date +%s)
    if bash scripts/fast_regress.sh 2>&1 | tee -a "$LOG" | grep -E "^  (PASS|FAIL)|total"; [ "${PIPESTATUS[0]}" -eq 0 ]; then r=PASS; else r=FAIL; fi
    record "fast_regress" $r $(( $(date +%s) - t ))
    [ "$r" = FAIL ] && { say "fast_regress failed -> stop before the heavy steps"; exit 1; }
fi

say "== 2 Quartus compile + Questa (side by side)"; t=$(date +%s)
bash scripts/questa_suite.sh "signoff_$TAG" > "$WS/signoff_${TAG}_questa.txt" 2>&1 &
QPID=$!
( cd fpga && quartus_sh --flow compile pid_uav_soc > "$WS/quartus_$TAG.log" 2>&1 ); qrc=$?
tail -4 "$WS/quartus_$TAG.log" | tee -a "$LOG"
[ $qrc -eq 0 ] && r=PASS || r=FAIL; record "Quartus compile" $r $(( $(date +%s) - t ))
wait $QPID; qs=$?
tee -a "$LOG" < "$WS/signoff_${TAG}_questa.txt"
[ $qs -eq 0 ] && r=PASS || r=FAIL; record "Questa suite" $r $(( $(date +%s) - t ))

say "== 3 pytest model/ (fresh reports)"; t=$(date +%s)
"$PY" model/parse_quartus.py pid_uav_soc --dir fpga/output_files 2>&1 | tee -a "$LOG" | grep -E "alms|registers|dsp|fmax|slack" || true
if "$PY" -m pytest model -q 2>&1 | tee -a "$LOG" | tail -3; [ "${PIPESTATUS[0]}" -eq 0 ]; then r=PASS; else r=FAIL; fi
record "pytest model/" $r $(( $(date +%s) - t ))

say ""; say "== signoff $TAG summary"; fail=0
for i in "${!NAMES[@]}"; do
    say "$(printf '  %-6s %5s s  %s' "${RES[$i]}" "${TIMES[$i]}" "${NAMES[$i]}")"
    [ "${RES[$i]}" = FAIL ] && fail=1
done
say "  total $(( $(date +%s) - T0 )) s"
[ $fail -eq 0 ] && say "[PASS] signoff $TAG" || say "[FAIL] signoff $TAG"
exit $fail
