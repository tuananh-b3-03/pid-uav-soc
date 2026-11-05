"""report/scripts/make_tables.py — một nguồn sự thật cho số liệu báo cáo.

Đọc results/*.csv, sinh report/tables/*.tex (\\input trong các chương) và chép hình từ
results/plots/ và docs/figures/ vào report/figures/. Chạy lại mỗi khi kết quả đổi:

    python report/scripts/make_tables.py

Overleaf: chạy script trên máy rồi upload thư mục report/ (gồm tables/ và figures/).
"""
import csv
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RES = ROOT / "results"
REP = ROOT / "report"
TAB = REP / "tables"
FIG = REP / "figures"


def esc(s):
    s = str(s)
    for a, b in [("\\", r"\textbackslash{}"), ("&", r"\&"), ("%", r"\%"), ("_", r"\_"),
                 ("#", r"\#"), ("$", r"\$"), (">", r"$>$"), ("<", r"$<$")]:
        s = s.replace(a, b)
    return s


def read(name):
    with open(RES / name, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def table(name, caption, label, header, rows, spec):
    lines = [r"% SINH TỰ ĐỘNG bởi report/scripts/make_tables.py — không sửa tay",
             r"\begin{table}[ht]", r"\centering", r"\small",
             rf"\caption{{{caption}}}", rf"\label{{{label}}}",
             r"\begin{adjustbox}{max width=\linewidth}", rf"\begin{{tabular}}{{{spec}}}", r"\toprule",
             " & ".join(header) + r" \\", r"\midrule"]
    lines += [" & ".join(esc(c) for c in r) + r" \\" for r in rows]
    lines += [r"\bottomrule", r"\end{tabular}", r"\end{adjustbox}", r"\end{table}", ""]
    (TAB / f"{name}.tex").write_text("\n".join(lines), encoding="utf-8", newline="\n")
    print(f"tables/{name}.tex  ({len(rows)} dòng)")


def fnum(x, nd=1):
    try:
        return f"{float(x):.{nd}f}"
    except ValueError:
        return x


def main():
    TAB.mkdir(parents=True, exist_ok=True)
    FIG.mkdir(parents=True, exist_ok=True)

    rows = [r for r in read("w3_sw_baseline.csv") if r.get("n") not in ("0", "")]
    table("sw_baseline",
          r"SW baseline trên lõi RV32I (ModelSim, 64 bước vòng kín, chu kỳ đồng hồ; tải CPU ở 1~kHz, 50~MHz)",
          "tab:sw-baseline",
          ["Biến thể", "Phạm vi", "min", "mean", "max", r"max (\si{\micro\second})", r"Tải CPU (\%)", "Lỗi"],
          [[r["variant"], r["scope"], r["cycles_min"], r["cycles_mean"], r["cycles_max"],
            r["time_max_us"], fnum(r["cpu_load_pct_at_1kHz"]) if r["cpu_load_pct_at_1kHz"] else "--",
            r["selfcheck_err"] or "--"] for r in rows],
          "llrrrrrr")

    rows = read("w1_metrics.csv")
    table("w1_metrics", "Đáp ứng bậc của PID float trên plant tham chiếu (có nhiễu gyro)", "tab:w1-metrics",
          ["Trục", "Rise (ms)", r"Overshoot (\%)", "Settle (ms)", "Sai lệch xác lập (deg/s)", "Kết quả"],
          [[r["axis"], fnum(r["rise_ms"], 0), fnum(r["overshoot_pct"]), fnum(r["settle_ms"], 0),
            fnum(r["ss_err_dps"], 2), r["pass"]] for r in rows],
          "lrrrrl")

    rows = read("w3_antiwindup.csv")
    table("antiwindup", "So sánh các phương pháp chống bão hòa tích phân (roll, nhiễu ngược chiều 120~\\%)",
          "tab:antiwindup",
          ["Phương pháp", "Hiện thực", "Thoát bão hòa (ms)", r"Overshoot (\%)", r"Vào $\pm$2~\% (ms)",
           r"$\max|\Delta\omega|$ (deg/s)"],
          [[r["method"], r["impl"], fnum(r["t_exit_sat_ms"], 0), fnum(r["overshoot_pct"]),
            r["t_settle_2pct_ms"], r["max_abs_dw_vs_float_dps"] or "--"] for r in rows],
          "llrrrr")

    rows = read("w3_dkick.csv")
    table("dkick", "Derivative kick tại mẫu setpoint nhảy bậc", "tab:dkick",
          ["Trục", r"$\Delta r$ (deg/s)", "D theo", "D tại mẫu nhảy", "u chưa kẹp", "u", "Bão hòa"],
          [[r["axis"], fnum(r["step_dps"], 0), r["d_src"], r["D_at_step"], r["u_unclamped"], r["u_out"], r["sat"]]
           for r in rows],
          "lrlrrrl")

    rows = read("w4_schedule.csv")
    table("w4_schedule", "Microcode một kênh: chu kỳ phát lệnh, khối và chu kỳ kết quả sẵn sàng", "tab:w4-schedule",
          ["Chu kỳ", "Khối", "Op", "Sẵn sàng", "Phép toán"],
          [[r["cycle"], r["unit"], r["op"], r["ready"], r["desc"].replace("∧", "và").replace("∨", "hoặc")] for r in rows], "rlllp{8cm}")

    rows = read("w4_arch_compare.csv")
    table("w4_arch", "So sánh vi kiến trúc (số chu kỳ từ mô hình lập lịch)", "tab:w4-arch",
          ["Kiến trúc", "MUL", "ALU", "CMP", "Trễ nhân", "1 kênh", "3 kênh", "REQ-01", "REQ-03"],
          [[r["desc"], r["n_mul32"], r["n_alu"], r["n_cmp"], r["lat_mul"], r["cycles_1ch"], r["cycles_3ch"],
            "đạt" if r["req01_ok"] == "1" else "không", "đạt" if r["req03_ok"] == "1" else "không"] for r in rows],
          "lrrrrrrll")

    srcs = [ROOT / "docs" / "figures" / "soc_block.pdf"] + sorted((RES / "plots").glob("*.png"))
    for s in srcs:
        if s.exists():
            shutil.copy2(s, FIG / s.name)
            print(f"figures/{s.name}")


if __name__ == "__main__":
    main()
