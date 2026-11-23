"""parse_hw_log.py — transcript ModelSim của firmware F7 (sw/pid_test.c) → bảng/hình Tuần 8.

    python model/parse_hw_log.py tb/transcript                 # mặc định source = modelsim
    python model/parse_hw_log.py uart_log.txt --source board   # log UART từ board (Tuần 10)
        → mặc định với --source board: tiền tố w10_board, baseline results/w10_board_sw_baseline.csv nếu có
    tùy chọn: --prefix TÊN (thay "w8"), --baseline CSV (thay results/w3_sw_baseline.csv)

Đọc các dòng "HW3,min,mean,max,n,err" ... "PIDTEST PASS|FAIL" do pid_test.c in ra (tiền tố "# " của
ModelSim và CR được bỏ), ghép với SW baseline Tuần 3 (results/w3_sw_baseline.csv), ghi:
  results/w8_hw_loop.csv   số chu kỳ end-to-end mỗi vòng của engine (1 và 3 kênh, tách pha)
  results/w8_speedup.csv   tăng tốc so với từng biến thể SW, CPU load @ 1 kHz (REQ-05)
  results/plots/w8_speedup.png
Thoát mã 1 nếu F7 không đạt (self-check, STATUS, CYCLE_LAST) hoặc thiếu dòng kết quả.
"""
from __future__ import annotations

import sys as _sys
import regmap as RM  # noqa: E402
for _s in (_sys.stdout, _sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

import argparse
import csv
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RES = ROOT / "results"
F_CLK = 50e6
LOOP_HZ = 1000
BUDGET = F_CLK / LOOP_HZ                 # chu kỳ có trong một chu kỳ điều khiển 1 kHz
REQ05_PCT = 1.0
NAMES = ("HW3", "HW1", "HW3_WR", "HW3_WAIT", "HW3_RD")
KV = ("status_err", "cycle_last_3ch", "cycle_last_1ch", "cycle_last_bad", "overhead_pair")


def load_pct(cyc: float) -> float:
    return cyc / BUDGET * 100.0


def parse_log(path: Path) -> tuple[dict, dict, str | None]:
    rows, kv, verdict = {}, {}, None
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if line.startswith("#"):
            line = line[1:].strip()
        p = line.split(",")
        if p[0] in NAMES and len(p) >= 6:
            try:
                mn, mean, mx, n, err = map(int, p[1:6])
            except ValueError:
                continue
            rows[p[0]] = dict(min=mn, mean=mean, max=mx, n=n, err=err)
        elif p[0] in KV and len(p) == 2 and p[1].isdigit():
            kv[p[0]] = int(p[1])
        elif line.startswith("PIDTEST PASS"):
            verdict = "PASS"
        elif line.startswith("PIDTEST FAIL"):
            verdict = "FAIL"
    return rows, kv, verdict


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("log", nargs="?", default=str(ROOT / "tb" / "transcript"))
    ap.add_argument("--source", default="modelsim")
    ap.add_argument("--prefix", help="tiền tố file kết quả (mặc định w8; w10_board khi --source board)")
    ap.add_argument("--baseline", help="CSV SW baseline (mặc định results/w3_sw_baseline.csv; với --source board "
                                       "dùng results/w10_board_sw_baseline.csv nếu đã đo trên board)")
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args()

    board = a.source == "board"
    pre = a.prefix or ("w10_board" if board else "w8")
    if a.baseline:
        base_p = Path(a.baseline)
    elif board and (RES / "w10_board_sw_baseline.csv").exists():
        base_p = RES / "w10_board_sw_baseline.csv"
    else:
        base_p = RES / "w3_sw_baseline.csv"
    rows, kv, verdict = parse_log(Path(a.log))
    missing = [n for n in NAMES if n not in rows]
    if missing or verdict is None:
        print(f"Thiếu kết quả trong log: {missing or ''} {'(không có dòng PIDTEST)' if verdict is None else ''}")
        print("Firmware có chạy đủ lâu chưa? (set CYC 2000000)")
        return 1

    # ---------------------------------------------------------------- w8_hw_loop.csv
    scope = {"HW3": "3 kênh", "HW1": "1 kênh", "HW3_WR": "3 kênh: ghi input + START",
             "HW3_WAIT": "3 kênh: chờ DONE", "HW3_RD": "3 kênh: đọc OUT"}
    hw_rows = []
    for n in NAMES:
        r = rows[n]
        hw_rows.append(dict(bench=n, scope=scope[n], cycles_min=r["min"], cycles_mean=r["mean"],
                            cycles_max=r["max"], n=r["n"], selfcheck_err=r["err"],
                            time_max_us=round(r["max"] / F_CLK * 1e6, 3),
                            cpu_load_pct_at_1kHz=round(load_pct(r["max"]), 4) if n in ("HW3", "HW1") else "",
                            source=a.source))
    RES.mkdir(exist_ok=True)
    with open(RES / f"{pre}_hw_loop.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(hw_rows[0]))
        w.writeheader()
        w.writerows(hw_rows)

    # ---------------------------------------------------------------- w8_speedup.csv
    sw_path = base_p
    sw = {}
    if sw_path.exists():
        with open(sw_path, newline="", encoding="utf-8") as f:
            sw = {r["bench"]: r for r in csv.DictReader(f)}
    sp_rows = []
    for hw, sc, prefix in (("HW3", "3 kênh", "PID3_"), ("HW1", "1 kênh", "PID1_")):
        h = rows[hw]
        for var in ("F32", "I64", "SA"):
            s = sw.get(prefix + var)
            if not s:
                continue
            smean, smax = float(s["cycles_mean"]), float(s["cycles_max"])
            sp_rows.append(dict(scope=sc, sw_bench=prefix + var, sw_variant=s["variant"],
                                sw_cycles_mean=int(smean), sw_cycles_max=int(smax),
                                hw_cycles_mean=h["mean"], hw_cycles_max=h["max"],
                                speedup_mean=round(smean / h["mean"], 1),
                                speedup_worst=round(smax / h["max"], 1),
                                sw_load_pct_at_1kHz=round(load_pct(smax), 3),
                                hw_load_pct_at_1kHz=round(load_pct(h["max"]), 4)))
    if sp_rows:
        with open(RES / f"{pre}_speedup.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(sp_rows[0]))
            w.writeheader()
            w.writerows(sp_rows)

    # ---------------------------------------------------------------- in tóm tắt
    print(f"{'bench':<9} {'min':>6} {'mean':>6} {'max':>6} {'n':>4} {'err':>4}")
    for n in NAMES:
        r = rows[n]
        print(f"{n:<9} {r['min']:>6} {r['mean']:>6} {r['max']:>6} {r['n']:>4} {r['err']:>4}")
    for k in KV:
        print(f"{k:<16} {kv.get(k, '-')}")
    if sp_rows:
        print("\nTăng tốc (SW mean / HW mean, SW max / HW max):")
        for r in sp_rows:
            print(f"  {r['scope']:<7} {r['sw_bench']:<9} {r['sw_cycles_mean']:>6} -> {r['hw_cycles_mean']:>4}  "
                  f"×{r['speedup_mean']:<6} worst ×{r['speedup_worst']:<6} load {r['sw_load_pct_at_1kHz']}% -> "
                  f"{r['hw_load_pct_at_1kHz']}%")
    else:
        print(f"(không thấy {sw_path}: bỏ qua bảng tăng tốc)")

    hw3 = rows["HW3"]
    req05 = load_pct(hw3["max"])
    f7_ok = verdict == "PASS" and all(rows[n]["err"] == 0 for n in NAMES) and kv.get("status_err", 1) == 0 \
        and kv.get("cycle_last_bad", 1) == 0 and kv.get("cycle_last_3ch") == 3 * RM.CYC_PER_CH and kv.get("cycle_last_1ch") == RM.CYC_PER_CH \
        and all(rows[n]["n"] == 64 for n in NAMES)
    print(f"\nF7 (64 bước × 3 kênh, bit-exact, STATUS sạch, CYCLE_LAST {3 * RM.CYC_PER_CH}/{RM.CYC_PER_CH}): {'ĐẠT' if f7_ok else 'KHÔNG ĐẠT'}")
    print(f"REQ-05 CPU load @ 1 kHz (HW3 max {hw3['max']} chu kỳ / {int(BUDGET)}): {req05:.3f} % "
          f"{'≤' if req05 <= REQ05_PCT else '>'} {REQ05_PCT} % → {'ĐẠT' if req05 <= REQ05_PCT else 'KHÔNG ĐẠT'}")
    print(f"→ results/{pre}_hw_loop.csv" + (f", results/{pre}_speedup.csv (baseline {sw_path.name})" if sp_rows else ""))

    if not a.no_plot and sp_rows:
        plot(rows, sp_rows, kv, pre)
    return 0 if f7_ok else 1


def plot(rows: dict, sp_rows: list[dict], kv: dict, pre: str = "w8") -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("(không có matplotlib: bỏ qua hình)")
        return
    ink, muted, grid = "#1f2328", "#6e7781", "#d0d7de"
    c_sw, c_hw = "#8c959f", "#0969da"
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10, 3.8), gridspec_kw={"width_ratios": [1.5, 1]})

    # (a) chu kỳ / vòng 3 kênh, thang log
    three = [r for r in sp_rows if r["scope"] == "3 kênh"]
    label = {"PID3_F32": "SW float\n(soft-float)", "PID3_I64": "SW Q16.16\n(int64)", "PID3_SA": "SW Q16.16\n(shift-add)"}
    names = [label.get(r["sw_bench"], r["sw_bench"]) for r in three] + ["PID Engine\n(MMIO)"]
    mean = [r["sw_cycles_mean"] for r in three] + [rows["HW3"]["mean"]]
    mx = [r["sw_cycles_max"] for r in three] + [rows["HW3"]["max"]]
    cols = [c_sw] * len(three) + [c_hw]
    x = range(len(names))
    ax1.bar(x, mean, color=cols, width=0.6, zorder=2)
    ax1.scatter(x, mx, marker="_", s=300, color=ink, zorder=3, label="max")
    for i, m in enumerate(mean):
        inside = m > 300
        ax1.annotate(f"{m}", (i, m), textcoords="offset points", xytext=(0, -14 if inside else 10), ha="center",
                     fontsize=8, color="white" if inside else ink)
    ax1.set_yscale("log")
    ax1.set_ylim(20, max(mx) * 2.5)
    ax1.set_xticks(list(x))
    ax1.set_xticklabels(names, fontsize=8, color=ink)
    ax1.set_ylabel("chu kỳ CPU / vòng 3 kênh (log)", fontsize=9, color=ink)
    ax1.set_title("(a) Một vòng điều khiển 3 trục, 64 bước", fontsize=10, color=ink, loc="left")
    ax1.grid(axis="y", color=grid, linewidth=0.6, zorder=0)
    ax1.legend(frameon=False, fontsize=8, loc="upper right")
    best = max(three, key=lambda r: r["speedup_mean"]) if three else None
    worst = min(three, key=lambda r: r["speedup_mean"]) if three else None
    if best:
        ax1.text(len(three), mx[-1] * 3.0, f"×{worst['speedup_mean']}–×{best['speedup_mean']}",
                 ha="center", fontsize=9, color=c_hw, fontweight="bold")

    # (b) tách pha của vòng HW3
    parts = [("ghi 6 input\n+ START", rows["HW3_WR"]["mean"]), ("chờ DONE\n(poll)", rows["HW3_WAIT"]["mean"]),
             ("đọc 3 OUT", rows["HW3_RD"]["mean"])]
    y = range(len(parts))
    ax2.barh(list(y), [p[1] for p in parts], color=c_hw, height=0.55, zorder=2)
    for i, (_, v) in enumerate(parts):
        ax2.annotate(f"{v}", (v, i), xytext=(4, 0), textcoords="offset points", va="center", fontsize=8, color=ink)
    cl = kv.get("cycle_last_3ch", 3 * RM.CYC_PER_CH)
    ax2.axvline(cl, color=muted, linestyle="--", linewidth=1, zorder=1)
    ax2.set_yticks(list(y))
    ax2.set_yticklabels([p[0] for p in parts], fontsize=8, color=ink)
    ax2.set_ylim(len(parts) - 0.5, -1.0)                 # trục đảo, chừa một hàng trên cùng cho nhãn
    ax2.text(cl, -0.75, f" engine: {cl} chu kỳ", fontsize=8, color=muted, va="center")
    ax2.set_xlim(0, max(p[1] for p in parts) * 1.25)
    ax2.set_xlabel("chu kỳ CPU (trung bình)", fontsize=9, color=ink)
    ax2.set_title("(b) Tách pha một vòng PID Engine", fontsize=10, color=ink, loc="left")
    ax2.grid(axis="x", color=grid, linewidth=0.6, zorder=0)
    for ax in (ax1, ax2):
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        ax.tick_params(colors=muted, labelsize=8)
    fig.tight_layout()
    out = RES / "plots" / f"{pre}_speedup.png"
    out.parent.mkdir(exist_ok=True)
    fig.savefig(out, dpi=200)
    fig.savefig(out.with_suffix(".pdf"))
    print(f"→ {out.relative_to(ROOT)} (+ .pdf)")


if __name__ == "__main__":
    sys.exit(main())
