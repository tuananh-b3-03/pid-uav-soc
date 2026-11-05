"""parse_pid_log.py — transcript ModelSim của tb/run_pid.do → results/w6_pid_tests.csv.

    python model/parse_pid_log.py tb/transcript

Đọc các dòng "RESULT tb_xxx key=value ..." và "[PASS]/[FAIL] tb_xxx". Thoát mã 1 nếu thiếu testbench nào
hoặc có FAIL, để dùng được trong make.
"""
from __future__ import annotations

import sys as _sys
for _s in (_sys.stdout, _sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

import csv
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EXPECTED = ("tb_pid_mmio", "tb_pid_core")


def main() -> int:
    log = Path(sys.argv[1] if len(sys.argv) > 1 else ROOT / "tb" / "transcript")
    text = log.read_text(encoding="utf-8", errors="replace")
    rows: dict[str, dict] = {}
    for m in re.finditer(r"RESULT (\w+) (.*)", text):
        kv = dict(re.findall(r"(\w+)=(-?\d+)", m.group(2)))
        rows[m.group(1)] = {"testbench": m.group(1), **kv}
    for m in re.finditer(r"\[(PASS|FAIL)\] (\w+)", text):
        rows.setdefault(m.group(2), {"testbench": m.group(2)})["status"] = m.group(1)
    errs = re.findall(r"\*\* Error.*", text)

    ok = True
    for tb in EXPECTED:
        r = rows.get(tb)
        st = r.get("status", "MISSING") if r else "MISSING"
        ok &= st == "PASS"
        print(f"{tb:<14} {st:<8} " + (" ".join(f"{k}={v}" for k, v in r.items() if k not in ("testbench", "status"))
                                       if r else ""))
    if errs:
        ok = False
        print(f"{len(errs)} dòng '** Error' trong transcript, ví dụ: {errs[0]}")

    keys = ["testbench", "status", "cases", "failed", "checks", "f4_steps", "f5_steps", "out_err", "flag_err",
            "work_err", "fsm_err", "cyc_err", "order_err", "mask_err", "commits", "cyc_min", "cyc_max", "bad_status"]
    out = ROOT / "results" / "w6_pid_tests.csv"
    with open(out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        for tb in EXPECTED:
            w.writerow(rows.get(tb, {"testbench": tb, "status": "MISSING"}))
    print(f"→ {out.relative_to(ROOT)}")
    print("TẤT CẢ PASS" if ok else "CÓ LỖI")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
