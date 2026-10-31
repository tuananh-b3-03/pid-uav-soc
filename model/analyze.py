"""Tuần 2 — phân tích lượng tử hóa: Golden Model fixed-point (pid_fixed.py) so với PID float (pid_float.py).

Chạy:   python model/analyze.py            (mọi phân tích)
        python model/analyze.py --quick    (bỏ sweep định dạng × Ts)
Ra (results/):
  w2_coef_quant.csv         bảng lượng tử hóa hệ số: thực -> mã -> sai số -> số bit có nghĩa
  w2_float_vs_fixed.csv     metric float vs fixed, kịch bản Tuần 1 (có nhiễu) + giữ setpoint dài (limit cycle)
  w2_format_ts.csv          sweep: hệ số toàn Q16.16 vs phối hợp Q16.16/Q1.31, Ts = 0.5 / 1 / 2 ms
  w2_range.csv              range analysis kịch bản xấu nhất (ω ±2000 deg/s, u bão hòa)
  w2_closed_loop_fixed.csv  chuỗi (r, y, u, I, D, flags) dạng hex của vòng kín fixed — đầu vào gen_vectors.py Tuần 3
  plots/w2_float_vs_fixed.png, plots/w2_format_ts.png
Thoát với mã 1 nếu không đạt tiêu chí xong của Tuần 2 (RMS Δu < 1 PWM, không limit cycle, không tràn ngoài dự kiến).

Hai cách đo sai số fixed - float:
  closed  mỗi bộ điều khiển chạy với plant của riêng nó (cùng seed nhiễu) — sai số "nhìn thấy được" ở ω và u.
  replay  đưa đúng chuỗi (r, y) của vòng float vào Golden Model — chỉ còn sai số số học thuần túy.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path
from typing import Callable

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plant as plant_mod  # noqa: E402
import run_w1_step as w1  # noqa: E402
from fixed import FRAC16, FRAC31, from_q, quant_report, to_hex32  # noqa: E402
from pid_fixed import OVF_OPS, PidFixed  # noqa: E402
from pid_float import PidCoeffs, PidFloat, PidGains  # noqa: E402

ROOT = w1.ROOT
RES = ROOT / "results"
Q16_MAX = 32768.0
TS_LIST = (0.5e-3, 1e-3, 2e-3)
FORMATS = {"q16_q31": (FRAC31, FRAC31), "q16_only": (FRAC16, FRAC16)}   # (ki_frac, ad_frac)

# Tiêu chí xong Tuần 2 (kế hoạch, mục 3 — ngưỡng tự chỉnh)
CRIT_RMS_DU = 1.0          # PWM
CRIT_LC_DPS = 0.5          # p2p ω khi giữ setpoint, không nhiễu: lớn hơn float quá mức này -> limit cycle do fixed

T_HOLD_END = 3.0           # kịch bản giữ setpoint dài để soi limit cycle
LC_WINDOW = 1.0            # s cuối dùng để đo p2p

GYRO_MAX = 2000.0          # MPU-6050 ±2000 dps


# ---------------------------------------------------------------- vòng kín chung
Ctrl = Callable[[], object]


def closed_loop(axis: str, make_ctrl: Ctrl, ts: float = w1.TS, noise: bool = True, seed: int = 1,
                t_end: float = w1.T_END, r_fn: Callable[[float], float] | None = None,
                t_dist: float | None = w1.T_DIST, w0_dps: float = 0.0,
                params: plant_mod.AxisParams | None = None) -> dict[str, np.ndarray]:
    """Đúng vòng lặp của run_w1_step.simulate(), thêm tham số Ts / setpoint / plant / bộ điều khiển.

    Với make_ctrl = PidFloat(GAINS, TS) và mặc định còn lại, kết quả trùng từng bit với w1.simulate()
    (test_pid_fixed.py kiểm điều này) — nên metric Tuần 2 so được trực tiếp với Tuần 1.
    """
    plant = plant_mod.RateAxis(params or plant_mod.DEFAULT_AXES[axis], np.random.default_rng(seed))
    plant.reset(w0_dps)
    pid = make_ctrl()
    if r_fn is None:
        amp = w1.STEP_DPS[axis]
        r_fn = lambda t: amp if t >= w1.T_STEP else 0.0  # noqa: E731
    n = int(round(t_end / ts))
    keys = ("t", "r", "y", "w", "u", "P", "I", "D", "v", "aw", "ovf")
    out = {k: np.zeros(n) for k in keys}
    raw = []
    for k in range(n):
        t = k * ts
        r = r_fn(t)
        y = plant.measure(noise)
        u, tr = pid.step(r, y)
        out["t"][k], out["r"][k], out["y"][k] = t, r, y
        out["w"][k], out["u"][k] = plant.omega_dps, u
        out["P"][k], out["I"][k], out["D"][k], out["v"][k] = tr["P"], tr["I"], tr["D"], tr["v"]
        out["aw"][k] = tr["aw_freeze"]
        out["ovf"][k] = tr.get("ovf", False)
        if "raw" in tr:
            raw.append((tr["r_q"], tr["y_q"], tr["raw"]))
        dist = w1.DIST_NM[axis] if (t_dist is not None and t >= t_dist) else 0.0
        plant.step(u, ts, dist)
    out["raw"] = raw
    return out


def replay(pid: PidFixed, s: dict[str, np.ndarray]) -> np.ndarray:
    """Chạy Golden Model trên đúng chuỗi (r, y) của một lần chạy float. Trả u_fixed."""
    return np.array([pid.step(r, y)[0] for r, y in zip(s["r"], s["y"])])


def p2p_tail(x: np.ndarray, t: np.ndarray, window: float) -> float:
    m = t >= t[-1] - window
    return float(x[m].max() - x[m].min())


def float_ctrl(axis: str, ts: float) -> Ctrl:
    return lambda: PidFloat(w1.GAINS[axis], ts)


def fixed_ctrl(axis: str, ts: float, fmt: str = "q16_q31", gains: PidGains | None = None) -> Ctrl:
    kf, af = FORMATS[fmt]
    return lambda: PidFixed(gains or w1.GAINS[axis], ts, ki_frac=kf, ad_frac=af)


def compare(axis: str, ts: float, fmt: str, noise: bool) -> tuple[dict, dict, dict, np.ndarray]:
    """Kịch bản Tuần 1 (step + nhiễu tải) + kịch bản giữ dài; trả (metrics, s_float, s_fixed, u_replay)."""
    sf = closed_loop(axis, float_ctrl(axis, ts), ts, noise)
    sx = closed_loop(axis, fixed_ctrl(axis, ts, fmt), ts, noise)
    ur = replay(fixed_ctrl(axis, ts, fmt)(), sf)
    du, dr = sx["u"] - sf["u"], ur - sf["u"]
    mf, mx = w1.step_metrics(sf, w1.STEP_DPS[axis]), w1.step_metrics(sx, w1.STEP_DPS[axis])
    # giữ setpoint 3 s, không nhiễu, không nhiễu tải: soi limit cycle và sai lệch xác lập thật
    hf = closed_loop(axis, float_ctrl(axis, ts), ts, False, t_end=T_HOLD_END, t_dist=None)
    hx = closed_loop(axis, fixed_ctrl(axis, ts, fmt), ts, False, t_end=T_HOLD_END, t_dist=None)
    amp = w1.STEP_DPS[axis]
    tail = hf["t"] >= T_HOLD_END - 0.1
    m = {
        "axis": axis, "Ts_ms": ts * 1e3, "format": fmt, "noise": int(noise),
        "rms_du_closed": float(np.sqrt(np.mean(du ** 2))), "max_du_closed": float(np.abs(du).max()),
        "rms_du_replay": float(np.sqrt(np.mean(dr ** 2))), "max_du_replay": float(np.abs(dr).max()),
        "max_dw_dps": float(np.abs(sx["w"] - sf["w"]).max()),
        "rise_float_ms": mf["rise_ms"], "rise_fixed_ms": mx["rise_ms"],
        "os_float_pct": mf["overshoot_pct"], "os_fixed_pct": mx["overshoot_pct"],
        "settle_float_ms": mf["settle_ms"], "settle_fixed_ms": mx["settle_ms"],
        "ss_err_float_dps": float(np.mean(amp - hf["w"][tail])),
        "ss_err_fixed_dps": float(np.mean(amp - hx["w"][tail])),
        "lc_p2p_w_float": p2p_tail(hf["w"], hf["t"], LC_WINDOW),
        "lc_p2p_w_fixed": p2p_tail(hx["w"], hx["t"], LC_WINDOW),
        "lc_p2p_u_float": p2p_tail(hf["u"], hf["t"], LC_WINDOW),
        "lc_p2p_u_fixed": p2p_tail(hx["u"], hx["t"], LC_WINDOW),
        "ovf_steps": int(sx["ovf"].sum() + hx["ovf"].sum()),
    }
    m["limit_cycle"] = int(m["lc_p2p_w_fixed"] > m["lc_p2p_w_float"] + CRIT_LC_DPS)
    return m, sf, sx, ur


# ---------------------------------------------------------------- 1. bảng lượng tử hóa hệ số
def coef_table() -> list[dict]:
    rows = []
    sets = {f"nominal_{a}": (a, w1.GAINS[a]) for a in w1.GAINS}
    # thêm các bộ gain cực trị từ sweep_plant.csv (Tuần 1) nếu có: Ki nhỏ nhất là ca khó nhất cho Ki·Ts
    sweep = RES / "sweep_plant.csv"
    if sweep.exists():
        with open(sweep) as f:
            sw = list(csv.DictReader(f))
        for axis in w1.GAINS:
            ax_rows = [r for r in sw if r["axis"] == axis and float(r["ki"]) > 0]
            lo = min(ax_rows, key=lambda r: float(r["ki"]))
            hi = max(ax_rows, key=lambda r: float(r["kp"]))
            for tag, r in (("sweep_min_ki", lo), ("sweep_max_kp", hi)):
                sets[f"{tag}_{axis}"] = (axis, PidGains(kp=float(r["kp"]), ki=float(r["ki"]),
                                                        kd=float(r["kd"]), tf=0.008))
    for set_name, (axis, g) in sets.items():
        for ts in TS_LIST:
            c = PidCoeffs.from_gains(g, ts)
            for coef, val, fmts in (("KP", c.kp, (16,)), ("KI_TS", c.ki_ts, (16, 31)),
                                    ("KD_A", c.a_d, (16, 31)), ("KD_B", c.b_d, (16,))):
                for frac in fmts:
                    q = quant_report(coef, val, frac)
                    row = {"gain_set": set_name, "axis": axis, "Ts_ms": ts * 1e3, "coef": coef,
                           "format": "Q1.31" if frac == 31 else "Q16.16", **q}
                    row.pop("name")
                    # vùng chết tích phân: |e| nhỏ nhất làm t_i = mul(Ki', e) khác 0 (đơn vị deg/s)
                    if coef == "KI_TS" and q["code"] > 0:
                        e_codes = math.ceil((1 << (frac - 1)) / q["code"])
                        row["int_deadzone_dps"] = from_q(e_codes)
                    rows.append(row)
    # ví dụ trong kế hoạch: Ki·Ts = 0.002
    for frac in (16, 31):
        q = quant_report("KI_TS", 0.002, frac)
        q.pop("name")
        rows.append({"gain_set": "plan_example", "axis": "-", "Ts_ms": 1.0, "coef": "KI_TS",
                     "format": "Q1.31" if frac == 31 else "Q16.16", **q,
                     "int_deadzone_dps": from_q(math.ceil((1 << (frac - 1)) / q["code"]))})
    return rows


# ---------------------------------------------------------------- 4. range analysis
def max_sweep_gains(axis: str) -> PidGains | None:
    """Bộ gain có Kp, Ki, Kd lớn nhất (lấy max từng thành phần) trong sweep — ca xấu nhất về dải."""
    p = RES / "sweep_plant.csv"
    if not p.exists():
        return None
    with open(p) as f:
        rows = [r for r in csv.DictReader(f) if r["axis"] == axis]
    return PidGains(kp=max(float(r["kp"]) for r in rows), ki=max(float(r["ki"]) for r in rows),
                    kd=max(float(r["kd"]) for r in rows), tf=0.008)


def worst_case(axis: str, gains: PidGains, tag: str) -> dict:
    """ω bắt đầu ở -2000 deg/s, r = +2000 rồi đảo -2000 tại 0.6 s; có nhiễu gyro và nhiễu tải.

    u bão hòa phần lớn thời gian; e chạm ±4000 deg/s (giới hạn tuyệt đối do dải gyro và setpoint).
    """
    r_fn = lambda t: GYRO_MAX if t < 0.6 else -GYRO_MAX  # noqa: E731
    kw = dict(ts=w1.TS, noise=True, t_end=1.2, r_fn=r_fn, t_dist=0.3, w0_dps=-GYRO_MAX)
    sf = closed_loop(axis, lambda: PidFloat(gains, w1.TS), **kw)
    sx = closed_loop(axis, lambda: PidFixed(gains, w1.TS), **kw)
    ur = replay(PidFixed(gains, w1.TS), sf)
    pk = {k: 0 for k in ("e", "dy", "P", "D", "I_c", "pd", "v", "u")}
    ovf_ops = {op: 0 for op in OVF_OPS}
    for _, _, tr in sx["raw"]:
        for k in pk:
            pk[k] = max(pk[k], abs(tr[k]))
        for i, op in enumerate(OVF_OPS):
            ovf_ops[op] += bool(tr["ovf_ops"] >> i & 1)
    row = {"axis": axis, "gains": tag, "kp": gains.kp, "ki": gains.ki, "kd": gains.kd,
           **{f"peak_{k}": round(from_q(v), 3) for k, v in pk.items()},
           "margin_x": round(Q16_MAX / max(from_q(v) for k, v in pk.items() if k != "u"), 2),
           # cận lý thuyết: |e| <= 4000 deg/s -> |P| <= Kp·4000
           "bound_P": round(gains.kp * 2 * GYRO_MAX, 1),
           "ovf_steps": int(sx["ovf"].sum()),
           **{f"ovf_op_{op}": n for op, n in ovf_ops.items() if n},
           "max_du_replay": round(float(np.abs(ur - sf["u"]).max()), 4),
           "max_w_dps": round(float(np.abs(sx["w"]).max()), 1)}
    return row


# ---------------------------------------------------------------- xuất trace vòng kín cho Tuần 3
def dump_trace(path: Path, traces: dict[str, list]) -> None:
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["axis", "k", "r", "y", "u", "I", "D", "flags"])
        for axis, raw in traces.items():
            for k, (rq, yq, tr) in enumerate(raw):
                w.writerow([axis, k, to_hex32(rq), to_hex32(yq), to_hex32(tr["u"]),
                            to_hex32(tr["I_new"]), to_hex32(tr["D"]), tr["flags"]])


# ---------------------------------------------------------------- đồ thị
INK, INK2, GRID, SURF = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"
C_FLOAT, C_FIXED = "#2a78d6", "#eb6834"


def _style():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK,
                         "xtick.color": INK2, "ytick.color": INK2, "axes.facecolor": SURF,
                         "figure.facecolor": "white"})
    return plt


def _clean(a):
    a.grid(True, color=GRID, lw=0.6)
    for sp in ("top", "right"):
        a.spines[sp].set_visible(False)


def plot_float_vs_fixed(runs: dict, path: Path) -> None:
    plt = _style()
    fig, axs = plt.subplots(3, 4, figsize=(16, 7.5), sharex=True)
    box = dict(boxstyle="round,pad=0.3", fc="white", ec=GRID, lw=0.6)
    for row, (axis, (m, sf, sx, ur)) in enumerate(runs.items()):
        t = sf["t"] * 1e3
        a0, a1, a2, a3 = axs[row]
        a0.plot(t, sf["r"], color=INK2, lw=1.0, ls="--", label="r")
        a0.plot(t, sf["w"], color=C_FLOAT, lw=1.8, label="float")
        a0.plot(t, sx["w"], color=C_FIXED, lw=1.2, ls=(0, (4, 2)), label="fixed Q16.16/Q1.31")
        a0.set_ylabel(f"{axis}\nω [deg/s]")
        a1.plot(t, sf["u"], color=C_FLOAT, lw=1.8, label="float")
        a1.plot(t, sx["u"], color=C_FIXED, lw=1.2, ls=(0, (4, 2)), label="fixed")
        a1.set_ylabel("u [PWM]")
        a2.plot(t, sx["u"] - sf["u"], color=C_FIXED, lw=1.0)
        a2.set_ylabel("Δu closed [PWM]")
        lsb = (w1.GAINS[axis].kp + w1.GAINS[axis].kd / (w1.GAINS[axis].tf + w1.TS)) / 16.4
        a2.text(0.98, 0.04, f"RMS {m['rms_du_closed']:.3f}\n1 LSB gyro·(Kp+b_d) = {lsb:.2f}",
                transform=a2.transAxes, ha="right", va="bottom", fontsize=8, color=INK2, bbox=box)
        a3.plot(t, ur - sf["u"], color=INK, lw=0.8)
        a3.set_ylabel("Δu replay [PWM]")
        a3.text(0.98, 0.04, f"max |Δu| {m['max_du_replay']:.1e}", transform=a3.transAxes,
                ha="right", va="bottom", fontsize=8, color=INK2, bbox=box)
        for a in (a0, a1, a2, a3):
            a.axvline(w1.T_DIST * 1e3, color=GRID, lw=1.0)
            _clean(a)
        if row == 0:
            a0.legend(frameon=False, loc="lower right", fontsize=8)
            a0.set_title("Rate ω: float và fixed chồng khít", loc="left", color=INK)
            a1.set_title("Lệnh u", loc="left", color=INK)
            a2.set_title("Δu vòng kín (mỗi bên plant riêng)", loc="left", color=INK)
            a3.set_title("Δu replay (cùng chuỗi r, y)", loc="left", color=INK)
    for a in axs[-1]:
        a.set_xlabel("t [ms]")
    fig.suptitle("Tuần 2 — Golden Model Q16.16/Q1.31 so với PID float, plant 3DR Iris, Ts = 1 ms, có nhiễu gyro",
                 x=0.01, ha="left", fontsize=11, color=INK, fontweight="bold")
    fig.tight_layout()
    fig.savefig(path, dpi=150)


def plot_format_ts(rows: list[dict], path: Path) -> None:
    plt = _style()
    axes = list(w1.GAINS)
    fig, axs = plt.subplots(1, 3, figsize=(12, 3.6), sharey=True)
    width = 0.38
    for a, axis in zip(axs, axes):
        x = np.arange(len(TS_LIST))
        for i, (fmt, col, lab) in enumerate((("q16_only", C_FLOAT, "hệ số toàn Q16.16"),
                                             ("q16_q31", C_FIXED, "Ki·Ts, a_d ở Q1.31"))):
            vals = [next(r["rms_du_replay"] for r in rows
                         if r["axis"] == axis and r["format"] == fmt and abs(r["Ts_ms"] - ts * 1e3) < 1e-9)
                    for ts in TS_LIST]
            a.bar(x + (i - 0.5) * width, vals, width * 0.92, color=col, label=lab)
        a.set_yscale("log")
        a.set_xticks(x, [f"{ts * 1e3:g} ms" for ts in TS_LIST])
        a.set_title(axis, loc="left", color=INK)
        a.set_xlabel("Ts")
        _clean(a)
    axs[0].set_ylabel("RMS Δu replay [PWM] (log)")
    axs[0].legend(frameon=False, fontsize=8)
    fig.suptitle("Sai số số học thuần (replay) theo định dạng hệ số và Ts — thấp hơn là tốt",
                 x=0.01, ha="left", fontsize=11, color=INK, fontweight="bold")
    fig.tight_layout()
    fig.savefig(path, dpi=150)


# ---------------------------------------------------------------- main
def write_csv(path: Path, rows: list[dict]) -> None:
    keys: list[str] = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: (float(f"{v:.7g}") if isinstance(v, float) else v) for k, v in r.items()})


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true", help="bỏ sweep định dạng × Ts")
    args = ap.parse_args()
    (RES / "plots").mkdir(parents=True, exist_ok=True)
    ok = True

    # 1. hệ số
    coef = coef_table()
    write_csv(RES / "w2_coef_quant.csv", coef)
    print("1) Lượng tử hóa hệ số (Ts = 1 ms, gain danh định):")
    for r in coef:
        if r["gain_set"].startswith("nominal") and r["Ts_ms"] == 1.0:
            dz = f"  vùng chết I = {r['int_deadzone_dps']:.2e} deg/s" if "int_deadzone_dps" in r else ""
            print(f"   {r['axis']:5} {r['coef']:6} {r['format']:6} {r['value']:>11.6g} -> 0x{r['hex']}"
                  f"  rel_err {r['rel_err']:.1e}  {r['sig_bits']:4.1f} bit{dz}")

    # 2. float vs fixed, kịch bản Tuần 1
    runs, cmp_rows, traces = {}, [], {}
    for axis in w1.GAINS:
        m, sf, sx, ur = compare(axis, w1.TS, "q16_q31", noise=True)
        runs[axis] = (m, sf, sx, ur)
        cmp_rows.append(m)
        traces[axis] = sx["raw"]
        cmp_rows.append(compare(axis, w1.TS, "q16_q31", noise=False)[0])
    write_csv(RES / "w2_float_vs_fixed.csv", cmp_rows)
    dump_trace(RES / "w2_closed_loop_fixed.csv", traces)
    plot_float_vs_fixed(runs, RES / "plots" / "w2_float_vs_fixed.png")
    print("2) Float vs fixed (Ts = 1 ms, Q16.16/Q1.31):")
    print(f"   {'axis':5} {'nhiễu':>5} {'RMSΔu':>8} {'maxΔu':>8} {'replay max':>10} {'maxΔω':>8} "
          f"{'ss float':>9} {'ss fixed':>9} {'LC p2p ω f/x':>14}  kết quả")
    for m in cmp_rows:
        good = m["rms_du_closed"] < CRIT_RMS_DU and not m["limit_cycle"] and m["ovf_steps"] == 0
        ok &= good
        print(f"   {m['axis']:5} {m['noise']:5d} {m['rms_du_closed']:8.4f} {m['max_du_closed']:8.4f} "
              f"{m['max_du_replay']:10.2e} {m['max_dw_dps']:8.4f} {m['ss_err_float_dps']:9.4f} "
              f"{m['ss_err_fixed_dps']:9.4f} {m['lc_p2p_w_float']:6.3f}/{m['lc_p2p_w_fixed']:<6.3f}  "
              f"{'PASS' if good else 'FAIL'}")

    # 3. sweep định dạng × Ts
    if not args.quick:
        sw_rows = []
        for axis in w1.GAINS:
            for ts in TS_LIST:
                for fmt in FORMATS:
                    sw_rows.append(compare(axis, ts, fmt, noise=False)[0])
        write_csv(RES / "w2_format_ts.csv", sw_rows)
        plot_format_ts(sw_rows, RES / "plots" / "w2_format_ts.png")
        print("3) Sweep định dạng × Ts (không nhiễu): RMS Δu replay [PWM] / closed")
        for axis in w1.GAINS:
            cells = []
            for ts in TS_LIST:
                for fmt in FORMATS:
                    r = next(x for x in sw_rows if x["axis"] == axis and x["format"] == fmt
                             and abs(x["Ts_ms"] - ts * 1e3) < 1e-9)
                    cells.append(f"{ts * 1e3:g}ms {fmt}: {r['rms_du_replay']:.1e}/{r['rms_du_closed']:.1e}")
            print(f"   {axis:5} " + " | ".join(cells))

    # 4. range analysis
    rng_rows = []
    for axis in w1.GAINS:
        rng_rows.append(worst_case(axis, w1.GAINS[axis], "nominal"))
        g = max_sweep_gains(axis)
        if g is not None:
            rng_rows.append(worst_case(axis, g, "sweep_max"))
    write_csv(RES / "w2_range.csv", rng_rows)
    print("4) Range analysis, kịch bản xấu nhất (ω -2000 -> r ±2000 deg/s, u bão hòa):")
    for r in rng_rows:
        extra = "  " + " ".join(f"{k}={v}" for k, v in r.items() if k.startswith("ovf_op_")) \
            if r["ovf_steps"] else ""
        print(f"   {r['axis']:5} {r['gains']:9} |e|={r['peak_e']:7.1f} |P|={r['peak_P']:8.1f} "
              f"|D|={r['peak_D']:6.1f} |I_c|={r["peak_I_c"]:6.1f} |v|={r['peak_v']:8.1f}  "
              f"Kp·4000={r['bound_P']:8.1f}  ovf={r['ovf_steps']:3d}  max Δu replay={r['max_du_replay']:.3g}{extra}")
        # Tràn trong ca xấu nhất là chấp nhận được CHỈ KHI u vẫn đúng (bão hòa đúng chiều): Δu replay nhỏ.
        ok &= r["max_du_replay"] < CRIT_RMS_DU

    print("Kết luận Tuần 2:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
