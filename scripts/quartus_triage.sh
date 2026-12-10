#!/usr/bin/env bash
#==============================================================================
# quartus_triage.sh — the short form of a Quartus run, for the quartus-timing-triage skill (OWNER: Opus).
#     bash scripts/quartus_triage.sh [--paths]      (after `quartus_sh --flow compile pid_uav_soc` in fpga/)
#   1. summary row (model/parse_quartus.py): ALM / reg / DSP / Fmax / setup / hold / latch
#   2. slack per clock and corner (sta.summary)
#   3. entities that own DSP blocks (fit.rpt "Resource Utilization by Entity", DSP column > 0)
#   4. --paths: top 6 setup paths (quartus_sta on the existing db, ~1-2 min; it is a timing job, not a fit,
#      so it may run while no other Quartus job runs) -> fpga/wp.txt, fpga/wp_detail.txt
#==============================================================================
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$ROOT/fpga/output_files"
cd "$ROOT" || exit 1
echo "== 1 summary"
python model/parse_quartus.py pid_uav_soc | grep -E "alms|registers|dsp_blocks|mem_bits|fmax_slow85|slack|latch|multi_driver" | grep -v "^  pid_\|^  core_\|^  qmul_"
python - "$OUT" <<'PY'
import re, sys
from pathlib import Path
out = Path(sys.argv[1])
print("== 2 setup / hold slack per clock and corner")
s = (out / "pid_uav_soc.sta.summary").read_text(encoding="utf-8", errors="replace")
for t, sl, tns in re.findall(r"Type\s*:\s*(.+?)\s*\nSlack\s*:\s*(-?[\d.]+)\s*\nTNS\s*:\s*(-?[\d.]+)", s):
    if "Setup" in t or "Hold" in t:
        print(f"  {float(sl):8.3f}  TNS {float(tns):7.3f}  {t.replace(' Model', '')}")
print("== 3 DSP blocks by entity (leaf owners, non-zero)")
lines = (out / "pid_uav_soc.fit.rpt").read_text(encoding="utf-8", errors="replace").splitlines()
st = next(i for i, l in enumerate(lines) if l.startswith("; Fitter Resource Utilization by Entity"))
head = [c.strip() for c in lines[st + 2].split(";")]
col = next(i for i, c in enumerate(head) if c.startswith("DSP Blocks"))
full = next(i for i, c in enumerate(head) if c.startswith("Full Hierarchy Name"))
rows = []
for l in lines[st + 3:]:
    f = l.split(";")
    if l.startswith("; Note") or (l.startswith(";") and "|" not in l and l.strip() != ";"):
        break
    if len(f) > full and f[col].strip().isdigit() and int(f[col]) > 0:
        rows.append((int(f[col]), f[full].strip()))
for n, name in rows:                       # print entities whose children do not account for all their DSPs
    kids = sum(m for m, x in rows if x.startswith(name + "|") and x.count("|") == name.count("|") + 1)
    if kids < n:
        print(f"  {n - kids:3d}  {name.replace('|de10_standard_top|', '')}")
PY
if [ "${1:-}" = "--paths" ]; then
    echo "== 4 top setup paths"
    ( cd fpga && quartus_sta -t ../scripts/sta_worst_paths.tcl > /dev/null 2>&1 && quartus_sta -t ../scripts/sta_path_detail.tcl > /dev/null 2>&1 )
    grep -E "^; +-?[0-9]" fpga/wp.txt | head -6 | tr -s ' ' | cut -c1-260
    echo "  (full path of the worst one: fpga/wp_detail.txt)"
fi
