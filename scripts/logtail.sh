#!/usr/bin/env bash
# logtail.sh — the part of a long tool log worth reading (OWNER: Opus). Saves tokens on Questa/Quartus/HIL logs.
#     bash scripts/logtail.sh <log> [N=30]
# Prints: up to 40 distinct error/failure lines (with line numbers), then the last N lines.
set -u
LOG="${1:?usage: logtail.sh <log> [N]}"; N="${2:-30}"
[ -f "$LOG" ] || { echo "no such log: $LOG"; exit 1; }
PAT='\[FAIL\]|\*\* (Error|Fatal)|^Error|Error \(|Critical Warning|FAILED|Traceback|Assertion|mismatch [1-9]|%Error|LỖI'
hits=$(grep -nE "$PAT" "$LOG" | awk -F: '!seen[substr($0, index($0,$2))]++' | head -40)
echo "== $LOG: $(wc -l < "$LOG") lines, $(grep -cE "$PAT" "$LOG") error/failure lines"
[ -n "$hits" ] && { echo "-- errors/failures (first 40 distinct)"; echo "$hits" | cut -c1-300; }
echo "-- last $N lines"
tail -n "$N" "$LOG" | cut -c1-300
