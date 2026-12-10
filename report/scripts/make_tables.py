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


_ESC = {"\\": r"\textbackslash{}", "&": r"\&", "%": r"\%", "_": r"\_", "#": r"\#", "$": r"\$",
        "{": r"\{", "}": r"\}", "^": r"\textasciicircum{}", "~": r"\textasciitilde{}", ">": r"$>$", "<": r"$<$"}


def esc(s):
    """Thoát ký tự đặc biệt LaTeX trong một lượt (không thoát lặp phần đã thay)."""
    return "".join(_ESC.get(ch, ch) for ch in str(s))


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

    # ---------------------------------------------------------------- Tuần 5–11
    rows = read("w5_unit_tests.csv")
    extra = {"tb_q_mul": lambda r: f"{r['bubbles']} chu kỳ trống xen kẽ, lỗi độ trễ {r['latency_err']}",
             "tb_sat_add": lambda r: f"{r['ovf_cases']} ca tràn",
             "tb_clamp_cmp": lambda r: f"{r['lt_cases']} ca dưới, {r['gt_cases']} ca trên"}
    table("w5_unit", "Kiểm thử đơn vị các khối số học (ModelSim, vector từ Golden Model)", "tab:w5-unit",
          ["Testbench", "Vector", "Sai khác", "Ghi chú", "Kết quả"],
          [[r["testbench"], r["vectors"], r["mismatches"], extra.get(r["testbench"], lambda r: "")(r), r["status"]]
           for r in rows], "lrrll")

    rows = {r["testbench"]: r for r in read("w6_pid_tests.csv")}
    c, m = rows["tb_pid_core"], rows["tb_pid_mmio"]
    table("w6_pid", "Kiểm thử RTL PID Engine (F4--F6)", "tab:w6-pid",
          ["Testbench", "Phạm vi", "Số lượng", "Sai khác", "Kết quả"],
          [["tb_pid_core", "F4: vector một kênh", f"{c['f4_steps']} bước", f"out {c['out_err']}, cờ {c['flag_err']}, "
            f"thanh ghi làm việc {c['work_err']}", c["status"]],
           ["tb_pid_core", "F5: 3 kênh, CH_EN 1..7", f"{c['f5_steps']} bước, {c['commits']} commit",
            f"FSM {c['fsm_err']}, chu kỳ {c['cyc_err']} ({c['cyc_min']}--{c['cyc_max']}), thứ tự {c['order_err']}", c["status"]],
           ["tb_pid_mmio", "F6: register map, quyền, BUSY", f"{m['cases']} ca, {m['checks']} kiểm", f"{m['failed']} ca lỗi",
            m["status"]]], "lllll")

    rows = read("w6_mutations.csv")
    table("w6_mut", "Hồi quy đột biến RTL: mỗi đột biến sửa đúng một chỗ, phải bị ít nhất một testbench bắt",
          "tab:w6-mut", ["ID", "File", "Đột biến", "tb\\_pid\\_core", "tb\\_pid\\_mmio", "Kết quả"],
          [[r["id"], r["file"], r["mutation"], r["tb_pid_core"], r["tb_pid_mmio"], r["verdict"]] for r in rows],
          "llp{7.2cm}lll")

    rows = {r["metric"]: r for r in read("w7_synth_compare.csv")}
    q = read("synth_q_mul_synth.csv")[0]
    names = [("alms", "ALM"), ("registers", "Register"), ("dsp_blocks", "Khối DSP"), ("mem_bits", "Bit bộ nhớ"),
             ("fmax_slow85_mhz", "fmax Slow 85 °C (MHz)"), ("fmax_slow0_mhz", "fmax Slow 0 °C (MHz)"),
             ("worst_setup_slack_ns", "Setup slack (ns)"), ("worst_hold_slack_ns", "Hold slack (ns)")]
    qk = {"alms": "alms", "registers": "registers", "dsp_blocks": "dsp_blocks", "mem_bits": "mem_bits",
          "fmax_slow85_mhz": "fmax_slow85_mhz", "fmax_slow0_mhz": "fmax_slow0_mhz",
          "worst_setup_slack_ns": "worst_setup_slack_ns", "worst_hold_slack_ns": "worst_hold_slack_ns"}
    table("w7_synth", "Tổng hợp Quartus Prime Lite 25.1, Cyclone V 5CSXFC6D6F31C6: SoC trước và sau khi gắn PID Engine",
          "tab:w7-synth", ["Chỉ số", "SoC không engine", "SoC có engine", "Chênh lệch", r"\texttt{q\_mul} riêng"],
          [[lbl, rows[k]["baseline"], rows[k]["with_pid"],
            rows[k]["delta"][:-3] if rows[k]["delta"].endswith(".00") else rows[k]["delta"], q.get(qk[k], "")]
           for k, lbl in names],
          "lrrrr")

    rows = read("w8_hw_loop.csv")
    table("w8_hw", "Chu kỳ CPU end-to-end một vòng PID Engine (firmware \\texttt{pid\\_test.c}, 64 bước, 50~MHz)",
          "tab:w8-hw", ["Phép đo", "Phạm vi", "min", "mean", "max", r"max (\si{\micro\second})", r"Tải CPU 1~kHz (\%)", "Lỗi"],
          [[r["bench"], r["scope"], r["cycles_min"], r["cycles_mean"], r["cycles_max"], r["time_max_us"],
            r["cpu_load_pct_at_1kHz"] or "--", r["selfcheck_err"]] for r in rows], "llrrrrrr")

    rows = read("w8_speedup.csv")
    table("w8_speedup", "Tăng tốc của PID Engine so với PID phần mềm trên cùng lõi RV32I", "tab:w8-speedup",
          ["Phạm vi", "Biến thể phần mềm", "SW mean", "SW max", "HW", "Tăng tốc mean", "Tăng tốc ca xấu",
           r"Tải SW (\%)", r"Tải HW (\%)"],
          [[r["scope"], r["sw_variant"], r["sw_cycles_mean"], r["sw_cycles_max"], r["hw_cycles_mean"],
            "×" + r["speedup_mean"], "×" + r["speedup_worst"], fnum(r["sw_load_pct_at_1kHz"]), r["hw_load_pct_at_1kHz"]]
           for r in rows], "llrrrrrrr")

    import json
    rows = read("w9_hil_sim.csv")
    desc = {"E1": "Step 3 trục + nhiễu tải, nhiễu gyro", "E2a": "Bão hòa kéo dài, AW_EN = 1",
            "E2b": "Bão hòa kéo dài, AW_EN = 0", "E3a": "Setpoint nhảy bậc, D_SRC = 1",
            "E3b": "Setpoint nhảy bậc, D_SRC = 0"}

    def hil_note(r):
        m = json.loads(r["metrics"])
        if r["scenario"] == "E1":
            return "; ".join(f"{a} {m[a].split(' -> ')[0]}" for a in ("roll", "pitch", "yaw"))
        if r["scenario"].startswith("E2"):
            return f"thoát bão hòa {m['t_exit_ms']:.0f} ms, vọt lố {m['overshoot_pct']} %"
        if r["scenario"].startswith("E3"):
            return f"roll: u tại bước setpoint {m['roll']['u_step']}, SAT {m['roll']['sat_step']}"
        return ""

    lines = [r"% SINH TỰ ĐỘNG bởi report/scripts/make_tables.py — không sửa tay", r"\begin{table}[ht]", r"\centering",
             r"\small", r"\caption{HIL vòng kín trên RTL SoC (ModelSim, phát lại lock-step, so từng khung với Golden)}",
             r"\label{tab:w9-hil}", r"\begin{adjustbox}{max width=\linewidth}", r"\begin{tabular}{llrrrp{7cm}}",
             r"\toprule", r"Kịch bản & Nội dung & Bước & Mismatch & CYC & Kết quả điều khiển \\", r"\midrule"]
    for r in rows:
        lines.append(" & ".join(esc(c) for c in [r["scenario"], desc.get(r["scenario"], ""), r["steps"], r["mismatch"],
                                                 r["cyc_mean"], hil_note(r)]) + r" \\")
    lines += [r"\bottomrule", r"\end{tabular}", r"\end{adjustbox}", r"\end{table}", ""]
    (TAB / "w9_hil.tex").write_text("\n".join(lines), encoding="utf-8", newline="\n")
    print(f"tables/w9_hil.tex  ({len(rows)} dòng)")

    if (RES / "w10_hil_board.csv").exists():
        rows = read("w10_hil_board.csv")
        desc.update({"E4": "Đổi gain giữa chuyến bay (CFG_LIVE)", "E5": "Bay dài 30 s, nhiễu ngẫu nhiên"})
        out = [[r["scenario"], desc.get(r["scenario"], ""), r["steps"], r["mismatch"], r["errors"], r["cyc_mean"],
                f'{float(r["wall_s"]):.1f}'] for r in rows]
        out.append(["Tổng", "", str(sum(int(r["steps"]) for r in rows)), str(sum(int(r["mismatch"]) for r in rows)),
                    str(sum(int(r["errors"]) for r in rows)), "", f'{sum(float(r["wall_s"]) for r in rows):.1f}'])
        table("w10_hil_board", "HIL trên board DE10-Standard (115\\,200 baud, lock-step, so từng khung với Golden)",
              "tab:w10-hil-board", ["Kịch bản", "Nội dung", "Bước", "Mismatch", "Lỗi", "CYC/bước", "Thời gian (s)"],
              out, "llrrrrr")

    rows = read("w11_sweep_hil_golden.csv")
    out = []
    for a in ("roll", "pitch", "yaw"):
        rs = [r for r in rows if r["axis"] == a]

        def dmax(k):
            v = [abs(float(r[f"{k}_fixed"]) - float(r[f"{k}_float"])) for r in rs
                 if "inf" not in (r[f"{k}_fixed"], r[f"{k}_float"])]
            return f"{max(v):.1f}"
        out.append([a, str(len(rs)), str(sum(r["gains"] != "nominal" for r in rs)),
                    str(sum(r["pass_fixed"] == "PASS" for r in rs)), str(sum(r["pass_fixed"] == r["pass_float"] for r in rs)),
                    dmax("rise_ms"), dmax("overshoot_pct"), dmax("settle_ms"),
                    str(sum(int(r["ovf_steps"]) for r in rs)), f"{max(float(r['peak_u']) for r in rs):.0f}"])
    table("w11_sweep", "HIL fixed-point trên 81 plant ($J$, $\\tau_m$, $k_u$ × 0.5 / 1 / 1.5), gain nạp qua thanh ghi",
          "tab:w11-sweep",
          ["Trục", "Plant", "Gain tune lại", "Đạt chỉ tiêu", "Trùng kết luận float", r"$\max|\Delta|$ rise (ms)",
           r"$\max|\Delta|$ vọt lố (\%)", r"$\max|\Delta|$ settle (ms)", "Bước OVF", r"$\max|u|$"],
          out, "lrrrrrrrrr")

    rows = {r["scenario"]: r for r in read("w11_hil_golden.csv")}
    if "E4" in rows:
        m = json.loads(rows["E4"]["metrics"])
        rr = []
        for k, v in m.items():
            if k.startswith("Δu"):
                continue
            ax, rest = k.split(" @", 1)
            t0, lbl = rest.split(" ms (", 1)
            rr.append([ax, t0, lbl[:-1] if lbl.endswith(")") else lbl, str(v["rise_ms"]), str(v["overshoot_pct"]), str(v["settle_ms"])])
        table("w11_e4", "E4: đáp ứng bậc trên plant nặng trước và sau khi đổi gain qua \\texttt{CFG\\_LIVE} (không reset)",
              "tab:w11-e4", ["Trục", "Bước tại (ms)", "Cấu hình", "Rise (ms)", r"Vọt lố (\%)", "Settle (ms)"], rr,
              "lrlrrr")
    if "E5" in rows:
        m = json.loads(rows["E5"]["metrics"])
        table("w11_e5", "E5: bay 30~s với setpoint và nhiễu tải ngẫu nhiên (30\\,000 bước)", "tab:w11-e5",
              ["Trục", "RMS sai lệch (deg/s)", r"$\max|u|$", r"Bão hòa (\% thời gian)", "Bước AWF", "Bước OVF"],
              [[a, str(m[a]["rms_err_dps"]), str(m[a]["max_abs_u"]), str(m[a]["sat_pct"]), str(m[a]["awf_steps"]),
                str(m[a]["ovf_steps"])] for a in ("roll", "pitch", "yaw")], "lrrrrr")

    srcs = [ROOT / "docs" / "figures" / "soc_block.pdf"] + sorted((RES / "plots").glob("*.png"))
    for s in srcs:
        if s.exists():
            shutil.copy2(s, FIG / s.name)
            print(f"figures/{s.name}")


if __name__ == "__main__":
    main()
