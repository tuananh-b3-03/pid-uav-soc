"""parse_bench_log.py — đổi transcript ModelSim (hoặc log UART từ board) của firmware bench
thành results/w3_sw_baseline.csv.

  python3 model/parse_bench_log.py tb/transcript --source modelsim
  python3 model/parse_bench_log.py uart_log.txt   --source board

Cần có các dòng "NAME,min,mean,max,n,err" do bench_main.c in ra. Tiền tố "# " của ModelSim
và ký tự CR được bỏ tự động.
"""
import sys as _sys
for _s in (_sys.stdout, _sys.stderr):
    try: _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception: pass
import argparse
import csv
import os

META = {
    "MUL_I64":  ("Q16.16 int64 (__muldi3)", "1 phép nhân"),
    "MUL_SA":   ("Q16.16 shift-add", "1 phép nhân"),
    "PID1_I64": ("Q16.16 int64 (__muldi3)", "1 kênh"),
    "PID3_I64": ("Q16.16 int64 (__muldi3)", "3 kênh"),
    "PID1_SA":  ("Q16.16 shift-add", "1 kênh"),
    "PID3_SA":  ("Q16.16 shift-add", "3 kênh"),
    "PID1_F32": ("float soft-float", "1 kênh"),
    "PID3_F32": ("float soft-float", "3 kênh"),
}
F_CLK = 50e6
LOOP_HZ = 1000


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--source", default="modelsim")
    ap.add_argument("-o", default=os.path.join(os.path.dirname(__file__), "..", "results",
                                               "w3_sw_baseline.csv"))
    a = ap.parse_args()
    rows = []
    for line in open(a.log, encoding="utf-8", errors="replace"):
        line = line.strip()
        if line.startswith("#"):
            line = line[1:].strip()
        parts = line.split(",")
        if parts and parts[0] in META and len(parts) >= 6:
            name = parts[0]
            mn, mean, mx, n, err = map(int, parts[1:6])
            if n == 0:   # biến thể không được build (vd. -DNO_F32): bỏ qua, không ghi số rác
                print(f"bỏ qua {name}: n = 0 (không đo)")
                continue
            variant, scope = META[name]
            if name.endswith("_F32"):
                err = ""   # float không so bit với Golden (khác định dạng số): cột err của firmware không có nghĩa
            load = mx / (F_CLK / LOOP_HZ) * 100 if scope == "3 kênh" else ""
            rows.append(dict(bench=name, variant=variant, scope=scope, cycles_min=mn,
                             cycles_mean=mean, cycles_max=mx, n=n, selfcheck_err=err,
                             time_max_us=round(mx / F_CLK * 1e6, 2),
                             cpu_load_pct_at_1kHz=round(load, 3) if load != "" else "",
                             source=a.source))
    if not rows:
        raise SystemExit("không thấy dòng kết quả nào trong log")
    with open(a.o, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} dòng -> {os.path.abspath(a.o)}")
    bad = [r["bench"] for r in rows if r["selfcheck_err"]]
    if bad:
        print("CẢNH BÁO: self-check lỗi ở", bad)


if __name__ == "__main__":
    main()
