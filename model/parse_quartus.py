"""parse_quartus.py — tóm tắt kết quả Quartus (tài nguyên, DSP, fmax, slack) thành CSV.

    python model/parse_quartus.py q_mul_synth            # tìm fpga/qmul/output_files/q_mul_synth.*
    python model/parse_quartus.py pid_uav_soc            # tìm fpga/output_files/pid_uav_soc.*
    python model/parse_quartus.py <rev> --dir <thư mục output_files>

    python model/parse_quartus.py pid_uav_soc --compare results/w7_synth_baseline_nopid.csv   # Tuần 7

Ra results/synth_<rev>.csv (một dòng) và in bảng. Dùng cho REQ-03 (DSP) và REQ-04 (fmax ≥ 50 MHz) ở Tuần 5, 7, 8.
Từ Tuần 7 còn đọc <rev>.map.rpt (latch suy ra, multiple driver — tiêu chí F8) và bảng "Fitter Resource Utilization
by Entity" của <rev>.fit.rpt (ALM / register / DSP riêng của pid_mmio, pid_core, q_mul).
--compare: ghi thêm results/w7_synth_compare.csv (chênh lệch so với bản build không có PID engine).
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

    # F8: không latch, không multiple driver (Analysis & Synthesis)
    mp = d / f"{rev}.map.rpt"
    if mp.exists():
        m = mp.read_text(encoding="utf-8", errors="replace")
        real, loopvar = latch_warnings(m)
        row["latch_warnings"] = real              # tiêu chí F8 (cảnh báo 10240 trên tín hiệu thật)
        row["latch_loopvar_warnings"] = loopvar   # biến vòng for trong nhánh reset: không sinh phần cứng
        row["inferred_latches"] = inferred_latch_rows(m)
        row["multi_driver_msgs"] = len(re.findall(r"multiple (?:constant )?drivers", m, flags=re.I))
        row["map_warnings"] = len(re.findall(r"^Warning \(\d+\)", m, flags=re.M))
    # tài nguyên theo entity (Fitter)
    fr = d / f"{rev}.fit.rpt"
    if fr.exists():
        row.update(entity_resources(fr.read_text(encoding="utf-8", errors="replace")))
    return row


def latch_warnings(m: str) -> tuple[int, int]:
    """Warning 10240 'inferring latch(es) for variable "x"': loại các biến là chỉ số vòng for trong file đó."""
    real = loop = 0
    for w in re.finditer(r'inferring latch\(es\) for variable "(\w+)".*?File: (\S+)', m):
        var, fname = w.group(1), Path(w.group(2).replace("\\", "/")).name
        src = next(ROOT.joinpath("rtl").rglob(fname), None) if fname.endswith(".v") else None
        txt = src.read_text(encoding="utf-8", errors="replace") if src else ""
        if re.search(rf"\bfor\s*\(\s*{var}\s*=", txt) and re.search(rf"\binteger\b[^;]*\b{var}\b", txt):
            loop += 1
        else:
            real += 1
    return real, loop


def inferred_latch_rows(m: str) -> int:
    """Số dòng của bảng 'User-Specified and Inferred Latches' (không có bảng = 0 latch)."""
    i = m.find("; User-Specified and Inferred Latches")
    if i < 0:
        return 0
    rows = 0
    for ln in m[i:].splitlines()[4:]:
        if ln.startswith("+"):
            break
        if ln.startswith(";") and "Number of user-specified" not in ln:
            rows += 1
    return rows


ENTITIES = (("pid_mmio:u_pid", "pid"), ("pid_core:u_core", "core"), ("q_mul:u_mul", "qmul"))


def entity_resources(rpt: str) -> dict:
    """Bảng '; Fitter Resource Utilization by Entity ;': lấy cột ALMs needed, Dedicated Logic Registers, DSP Blocks."""
    out: dict = {}
    i = rpt.find("; Fitter Resource Utilization by Entity")   # bỏ dòng mục lục (không có dấu ;)
    if i < 0:
        return out
    lines = rpt[i:].splitlines()
    head = next((l for l in lines[:8] if "Compilation Hierarchy Node" in l), None)
    if head is None:
        return out
    cols = [c.strip() for c in head.strip().strip(";").split(";")]

    def col(pat):
        return next((k for k, c in enumerate(cols) if re.search(pat, c, flags=re.I)), None)
    ia, ir, idsp = col(r"^ALMs needed"), col(r"Dedicated Logic Registers"), col(r"^DSP Blocks")
    for name, key in ENTITIES:
        ln = next((l for l in lines if re.search(rf"\|{re.escape(name)}\|?\s*;", l)), None)
        if ln is None:
            continue
        cells = [c.strip() for c in ln.strip().strip(";").split(";")]
        for idx, k in ((ia, "alms"), (ir, "regs"), (idsp, "dsp")):
            if idx is not None and idx < len(cells):
                out[f"{key}_{k}"] = re.match(r"[\d.,]*", cells[idx]).group(0).replace(",", "")
    return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("rev")
    ap.add_argument("--dir", type=Path)
    ap.add_argument("--compare", type=Path, help="CSV của một build khác (vd. bản không có PID engine)")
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
    if a.compare:
        with open(a.compare, newline="", encoding="utf-8") as fh:
            base = next(csv.DictReader(fh))
        rows = []
        for k in ("alms", "registers", "dsp_blocks", "mem_bits", "fmax_slow85_mhz", "fmax_slow0_mhz",
                  "worst_setup_slack_ns", "worst_hold_slack_ns"):
            b, n = base.get(k, ""), row.get(k, "")
            try:
                dlt = f"{float(n) - float(b):+.2f}"
            except ValueError:
                dlt = ""
            rows.append({"metric": k, "baseline": b, "with_pid": n, "delta": dlt})
            print(f"  {k:<22} {b:>10} -> {n:>10}  ({dlt})")
        cmp_out = ROOT / "results" / "w7_synth_compare.csv"
        with open(cmp_out, "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=["metric", "baseline", "with_pid", "delta"])
            w.writeheader()
            w.writerows(rows)
        print(f"→ {cmp_out.relative_to(ROOT)}")
    ok = row.get("req03_dsp_ok") == 1 and row.get("req04_fmax_ok") == 1 \
        and row.get("latch_warnings", 0) == 0 and row.get("inferred_latches", 0) == 0 \
        and row.get("multi_driver_msgs", 0) == 0
    print("F8:", "ĐẠT" if ok else "CHƯA ĐẠT (xem các cột req03 / req04 / latch / multi_driver)")


if __name__ == "__main__":
    main()
