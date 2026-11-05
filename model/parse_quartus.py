"""parse_quartus.py — tóm tắt kết quả Quartus (tài nguyên, DSP, fmax, slack) thành CSV.

    python model/parse_quartus.py q_mul_synth            # tìm fpga/qmul/output_files/q_mul_synth.*
    python model/parse_quartus.py pid_uav_soc            # tìm fpga/output_files/pid_uav_soc.*
    python model/parse_quartus.py <rev> --dir <thư mục output_files>

Ra results/synth_<rev>.csv (một dòng) và in bảng. Dùng cho REQ-03 (DSP) và REQ-04 (fmax ≥ 50 MHz) ở Tuần 5, 7, 8.
"""
from __future__ import annotations

import sys as _sys
for _s in (_sys.stdout, _sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

import argparse
import csv
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SEARCH = (ROOT / "fpga" / "output_files", ROOT / "fpga" / "qmul" / "output_files")


def find_dir(rev: str) -> Path:
    for d in SEARCH:
        if (d / f"{rev}.fit.summary").exists():
            return d
    for p in (ROOT / "fpga").rglob(f"{rev}.fit.summary"):
        return p.parent
    raise SystemExit(f"Không thấy {rev}.fit.summary trong fpga/ — đã chạy quartus_sh --flow compile {rev} chưa?")


def num(s: str) -> str:
    return s.replace(",", "").strip()


def parse(d: Path, rev: str) -> dict:
    fit = (d / f"{rev}.fit.summary").read_text(encoding="utf-8", errors="replace")
    sta_rpt = (d / f"{rev}.sta.rpt").read_text(encoding="utf-8", errors="replace")
    sta_sum = (d / f"{rev}.sta.summary").read_text(encoding="utf-8", errors="replace")
    row: dict = {"revision": rev}

    def field(pat, key, group=1):
        m = re.search(pat, fit)
        row[key] = num(m.group(group)) if m else ""
    field(r"Fitter Status : (\w+)", "fitter_status")
    field(r"Quartus Prime Version : (.+)", "quartus")
    field(r"Logic utilization \(in ALMs\) : ([\d,]+) /", "alms")
    field(r"Total registers : ([\d,]+)", "registers")
    field(r"Total DSP Blocks : ([\d,]+) / ([\d,]+)", "dsp_blocks")
    field(r"Total DSP Blocks : ([\d,]+) / ([\d,]+)", "dsp_available", 2)
    field(r"Total block memory bits : ([\d,]+) /", "mem_bits")

    # Fmax: mỗi model một bảng "; <model> Model Fmax Summary ;" rồi dòng "; 63.35 MHz ; 63.35 MHz ; clk ;"
    for model, key in (("Slow 1100mV 85C", "fmax_slow85_mhz"), ("Slow 1100mV 0C", "fmax_slow0_mhz")):
        m = re.search(re.escape(model) + r" Model Fmax Summary\s*;.*?\n(?:.*\n){3}; ([\d.]+) MHz ; ([\d.]+) MHz",
                      sta_rpt)
        row[key] = m.group(1) if m else ""
        row[key.replace("fmax", "rfmax")] = m.group(2) if m else ""

    # slack nhỏ nhất của setup / hold trên mọi model
    for kind in ("Setup", "Hold"):
        s = [float(x) for x in re.findall(rf"Model {kind} '[^']*'\s*\nSlack : (-?[\d.]+)", sta_sum)]
        row[f"worst_{kind.lower()}_slack_ns"] = f"{min(s):.3f}" if s else ""
    req = 50.0
    f = float(row["fmax_slow85_mhz"]) if row["fmax_slow85_mhz"] else 0.0
    row["req04_fmax_ok"] = int(f >= req and row["worst_setup_slack_ns"] != "" and float(row["worst_setup_slack_ns"]) >= 0)
    row["req03_dsp_ok"] = int(row["dsp_blocks"] != "" and int(row["dsp_blocks"]) <= 3)
    return row


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("rev")
    ap.add_argument("--dir", type=Path)
    a = ap.parse_args()
    d = a.dir or find_dir(a.rev)
    row = parse(d, a.rev)
    for k, v in row.items():
        print(f"  {k:<22} {v}")
    out = ROOT / "results" / f"synth_{a.rev}.csv"
    with open(out, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(row))
        w.writeheader()
        w.writerow(row)
    print(f"→ {out.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
