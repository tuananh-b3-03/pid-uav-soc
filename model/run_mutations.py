"""run_mutations.py — hồi quy đột biến cho RTL PID Engine (vplan, mục "Quy trình hồi quy"; Tuần 6).

    python model/run_mutations.py              # chạy baseline + mọi đột biến bằng ModelSim (vsim trong PATH)
    python model/run_mutations.py --dry-run    # chỉ kiểm mỗi đột biến áp được vào nguồn hiện tại
    python model/run_mutations.py M3 M4        # chỉ chạy vài đột biến

Mỗi đột biến sửa đúng một chỗ trong một file RTL, ghi bản sửa vào tb/mut/<id>/ (không đụng rtl/), biên dịch vào thư
viện riêng tb/mut/<id>/work rồi chạy tb_pid_mmio và tb_pid_core. Đột biến "bị giết" khi ít nhất một testbench FAIL.
Baseline M0 (không sửa) phải PASS, nếu không kết quả đột biến vô nghĩa.

Ra: results/w6_mutations.csv và bảng tóm tắt. Thoát mã 1 nếu baseline fail hoặc có đột biến sống sót.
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
import shutil
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RTL = ROOT / "rtl" / "pid"
TB = ROOT / "tb"
SOURCES = ("q_mul", "sat_addsub", "clamp_cmp", "pid_core", "pid_mmio")
TBS = ("tb_pid_mmio", "tb_pid_core")


@dataclass(frozen=True)
class Mutation:
    mid: str
    file: str
    desc: str
    edits: tuple[tuple[str, str], ...]     # (chuỗi gốc, chuỗi thay) — mỗi chuỗi gốc phải xuất hiện đúng 1 lần


MUTATIONS = (
    Mutation("M0", "", "baseline (không sửa) — phải PASS", ()),
    Mutation("M1", "q_mul", "bỏ số hạng làm tròn +2^(sh-1) của bộ nhân",
             (("wire [63:0] r     = p_q + rnd;", "wire [63:0] r     = p_q;"),)),
    Mutation("M2", "pid_core", "đảo thứ tự cộng: pd = P + I_c, v = pd + D (thay vì pd = P + D, v = pd + I_c)",
             (("a_a = w_P;   a_b = w_D;", "a_a = w_P;   a_b = w_Ic;"),
              ("a_a = w_pd;  a_b = w_Ic;", "a_a = w_pd;  a_b = w_D; "))),
    Mutation("M3", "pid_core", "bỏ điều kiện e > 0 của frz (đóng băng mọi khi v > OUT_MAX)",
             (("((k_gt & e_pos) | (k_lt & e_neg))", "(k_gt | (k_lt & e_neg))"),)),
    Mutation("M4", "pid_core", "mất bypass ở s4: D đọc w_tdb (giá trị cũ) thay vì q_y",
             (("a_a = w_tda; a_b = q_y;", "a_a = w_tda; a_b = w_tdb;"),)),
    Mutation("M5", "pid_core", "OVF không tính tràn của bộ nhân",
             (("| (q_valid & q_ovf);", ";"),)),
    Mutation("M6", "pid_mmio", "ghi khi BUSY không bật WERR",
             (("werr <= 1'b1;                                   // dropped", "werr <= 1'b0;"),)),
)


def mutated_source(m: Mutation) -> str:
    s = (RTL / f"{m.file}.v").read_text(encoding="utf-8")
    for old, new in m.edits:
        n = s.count(old)
        if n != 1:
            raise SystemExit(f"{m.mid}: chuỗi gốc xuất hiện {n} lần trong {m.file}.v (cần đúng 1): {old!r}")
        s = s.replace(old, new)
    return s


def write_do(m: Mutation) -> Path:
    d = TB / "mut" / m.mid
    d.mkdir(parents=True, exist_ok=True)
    files = []
    for name in SOURCES:
        if name == m.file:
            (d / f"{name}.v").write_text(mutated_source(m), encoding="utf-8", newline="\n")
            files.append(f"mut/{m.mid}/{name}.v")
        else:
            files.append(f"../rtl/pid/{name}.v")
    lib = f"mut/{m.mid}/work"
    lines = [f"if {{[file exists {lib}]}} {{ vdel -lib {lib} -all }}", f"vlib {lib}",
             f"vlog -work {lib} +incdir+../rtl/pid " + " ".join(files + [f"{t}.v" for t in TBS])]
    for t in TBS:
        lines += [f"vsim -c -onfinish stop -lib {lib} {t}", "run -all", "quit -sim"]
    lines.append("quit -f")
    do = d / "run.do"
    do.write_text("\n".join(lines) + "\n", encoding="ascii", newline="\n")
    return do


def run(m: Mutation, vsim: str) -> dict:
    do = write_do(m)
    log = TB / "mut" / m.mid / "sim.log"
    try:
        subprocess.run([vsim, "-c", "-do", f"mut/{m.mid}/run.do", "-l", f"mut/{m.mid}/sim.log"], cwd=TB,
                       stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, timeout=900, check=False)
    except subprocess.TimeoutExpired:
        pass
    text = log.read_text(encoding="utf-8", errors="replace") if log.exists() else ""
    row = {"id": m.mid, "file": m.file or "-", "mutation": m.desc}
    for t in TBS:
        st = re.search(rf"\[(PASS|FAIL)\] {t}\b", text)
        row[t] = st.group(1) if st else "NO_RESULT"
        r = re.search(rf"RESULT {t} (.*)", text)
        if r:
            nz = [f"{k}={v}" for k, v in re.findall(r"(\w+)=(-?\d+)", r.group(1))
                  if (k.endswith("_err") or k in ("failed", "bad_status")) and v != "0"]
            row[f"{t}_errors"] = " ".join(nz)
    n_cerr = len(re.findall(r"\*\* Error", text))
    if n_cerr:
        row["compile_errors"] = n_cerr
    fails = [t for t in TBS if row[t] != "PASS"]
    if m.mid == "M0":
        row["verdict"] = "OK" if not fails else "BASELINE FAIL"
    elif n_cerr or not text:
        row["verdict"] = "LỖI CHẠY"          # đột biến làm hỏng biên dịch: không tính là bị giết
    else:
        row["verdict"] = "BỊ GIẾT" if fails else "SỐNG SÓT"
    return row


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("ids", nargs="*", help="M1 M2 ... (mặc định: tất cả)")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()
    sel = [m for m in MUTATIONS if not a.ids or m.mid in a.ids or m.mid == "M0"]

    for m in sel:
        if m.file:
            mutated_source(m)
    if a.dry_run:
        for m in sel:
            write_do(m)
            print(f"{m.mid}: áp được ({m.file or '-'}) — {m.desc}")
        print(f"→ tb/mut/<id>/run.do; chạy thật: python model/run_mutations.py")
        return 0

    vsim = shutil.which("vsim")
    if not vsim:
        raise SystemExit("Không thấy vsim trong PATH (thêm ...\\modelsim_ase\\win32aloem)")
    rows = []
    for m in sel:
        print(f"{m.mid} ...", end=" ", flush=True)
        r = run(m, vsim)
        rows.append(r)
        print(f"{r['verdict']:<14} mmio={r['tb_pid_mmio']:<5} core={r['tb_pid_core']:<5} "
              f"{r.get('tb_pid_core_errors', '')} {r.get('tb_pid_mmio_errors', '')}")

    out = ROOT / "results" / "w6_mutations.csv"
    keys = ["id", "file", "mutation", "verdict", "tb_pid_mmio", "tb_pid_core", "tb_pid_mmio_errors",
            "tb_pid_core_errors", "compile_errors"]
    with open(out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    base_ok = all(r["verdict"] == "OK" for r in rows if r["id"] == "M0")
    muts = [r for r in rows if r["id"] != "M0"]
    killed = sum(r["verdict"] == "BỊ GIẾT" for r in muts)
    print(f"→ {out.relative_to(ROOT)}")
    print(f"baseline {'PASS' if base_ok else 'FAIL'}; đột biến bị giết {killed}/{len(muts)}")
    return 0 if base_ok and killed == len(muts) else 1


if __name__ == "__main__":
    sys.exit(main())
