#!/usr/bin/env bash
#==============================================================================
# lint_verilator.sh — Verilator lint of the whole SoC (soc_top + PID engine). OWNER: Opus.
#   From Git Bash / PowerShell (Verilator lives in WSL Ubuntu):
#     MSYS_NO_PATHCONV=1 wsl.exe -d Ubuntu -- bash /mnt/d/Pre-thesis/Week1/pid-uav-soc/scripts/lint_verilator.sh [--strict f1.v,f2.v]
# Exit 1 on any %Error or a GATED warning in rtl/ (latch, multidriven, comb loop, mixed assignments, implicit nets).
# --strict: every class except DECLFILENAME/GENUNNAMED/PINCONNECTEMPTY/UNUSED* is gated for the listed basenames.
#==============================================================================
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
STRICT=""
if [ "${1:-}" = "--strict" ]; then STRICT="${2:-}"; fi
LOG=/tmp/lint_verilator_pid.log
SRC=""
for f in "$ROOT"/rtl/{pid,core,periph}/*.v "$ROOT"/rtl/soc_top.v; do SRC="$SRC $f"; done

verilator --version
verilator --lint-only -Wall -Wno-fatal --timescale 1ns/1ps --top-module soc_top \
    +define+PID_MMIO_PRESENT +define+SYNTHESIS \
    -I"$ROOT/rtl/core" -I"$ROOT/rtl/pid" \
    $SRC > "$LOG" 2>&1
GATED='LATCH|MULTIDRIVEN|UNOPTFLAT|COMBDLY|BLKANDNBLK|CASEINCOMPLETE|IMPLICIT|SELRANGE|ALWCOMBORDER|NOLATCH'
fail=0

nerr=$(grep -c '^%Error' "$LOG")
if [ "$nerr" -gt 0 ]; then
    echo "ERRORS ($nerr):"; grep -A2 '^%Error' "$LOG" | head -30; fail=1
fi

# one line per warning: CLASS FILE(relative to repo)
own=$(grep -E '^%Warning-[A-Z0-9_]+: ' "$LOG" | grep "$ROOT/rtl/" |
      sed -E "s#^%Warning-([A-Z0-9_]+): $ROOT/(rtl/[^:]+):([0-9]+).*#\1 \2:\3#")

g=$(echo "$own" | grep -E "^($GATED) " || true)
if [ -n "$g" ]; then echo "GATED warnings in project RTL:"; echo "$g"; fail=1; fi

if [ -n "$STRICT" ]; then
    for b in ${STRICT//,/ }; do
        s=$(echo "$own" | grep -E " rtl/(.*/)?$b:" | grep -vE '^(DECLFILENAME|GENUNNAMED|PINCONNECTEMPTY|UNUSED[A-Z]*) ' || true)
        if [ -n "$s" ]; then echo "STRICT ($b):"; echo "$s"; fail=1; fi
        u=$(grep -E "^%Warning-UNUSED[A-Z]*: $ROOT/rtl/(.*/)?$b:" "$LOG" | sed -E "s#^%Warning-##; s#$ROOT/##" || true)
        if [ -n "$u" ]; then echo "review ($b, not gated):"; echo "$u"; fi
    done
fi

echo "Baseline warnings in project RTL (not gated), by class and file:"
echo "$own" | grep -vE "^($GATED) " | sed -E 's/:[0-9]+$//' | sort | uniq -c | sort -rn
if [ "$fail" -eq 0 ]; then echo "[PASS] lint_verilator"; else echo "[FAIL] lint_verilator (log: $LOG)"; fi
exit $fail
