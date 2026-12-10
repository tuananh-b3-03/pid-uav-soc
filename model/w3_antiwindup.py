"""w3_antiwindup.py — Tuần 3: so sánh anti-windup và định lượng derivative kick.

Dùng plant tham chiếu (plant.py, Iris) và gain danh định (GAINS trong run_w1_step.py).
Sinh:
  results/plots/w3_antiwindup.png, results/w3_antiwindup.csv
  results/plots/w3_dkick.png,      results/w3_dkick.csv

Kịch bản anti-windup (trục roll, mặc định):
  t = 0.05 s : setpoint 0 -> +100 deg/s, đồng thời có mô-men nhiễu NGƯỢC chiều bằng
               DIST_HI × mô-men tối đa của actuator (k_u·U_max) -> u bão hòa ở +500
  t = 0.65 s : nhiễu giảm còn DIST_LO × mô-men tối đa -> bộ điều khiển phải thoát bão hòa
Metric (tính từ lúc nhiễu giảm): thời gian thoát bão hòa, overshoot, thời gian vào dải ±2 %.

Phương pháp: none / limit / clamp (= HW) bằng PidFloat; backcalc bằng lớp PidFloatBC ở đây
(cần phép nhân thứ 5, không đưa vào HW). Bản fixed-point của none/limit/clamp chạy bằng
PidFixed (Golden) để đo sai lệch so với float trên đúng kịch bản này.
"""
from __future__ import annotations
import sys as _sys
for _s in (_sys.stdout, _sys.stderr):
    try: _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception: pass

import csv
import math
import sys
from dataclasses import replace
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fixed import INT32_MAX, from_q  # noqa: E402
from pid_fixed import FLAG_AWF, FLAG_SAT, PidFixed  # noqa: E402
from pid_float import PidFloat, PidGains, _clamp  # noqa: E402
from plant import DEFAULT_AXES, RateAxis  # noqa: E402
from run_w1_step import GAINS, STEP_DPS  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
PLOTS = ROOT / "results" / "plots"
TS = 1e-3

AXIS = "roll"
R_AW = 100.0          # deg/s, step lớn hơn spec (50) để ép bão hòa
DIST_HI, DIST_LO = 1.2, 0.3
T_STEP, T_REL, T_END = 0.05, 0.65, 2.5
SETTLE_BAND = 0.02

COL = {"none": "#2a78d6", "limit": "#eb6834", "clamp": "#1baf7a", "backcalc": "#6250d6"}
LBL = {"none": "Không anti-windup", "limit": "Chỉ giới hạn I",
       "clamp": "Clamping (chọn cho HW)", "backcalc": "Back-calculation"}
STY = {"none": "-", "limit": "--", "clamp": "-", "backcalc": ":"}

plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.color": "#e4e4e0", "grid.linewidth": 0.6,
                     "axes.edgecolor": "#8a8a85", "axes.labelcolor": "#2b2b29",
                     "xtick.color": "#5c5c58", "ytick.color": "#5c5c58"})


class PidFloatBC(PidFloat):
    """Back-calculation: I[n] = I[n-1] + Ki'·e + Kb·(sat(v) − v), Kb = Ts/Tt, Tt = sqrt(Ti·Td)."""

    def __init__(self, g: PidGains, Ts: float):
        super().__init__(g, Ts, d_on_meas=True, aw_en=False)
        ti = g.kp / g.ki
        td = g.kd / g.kp
        self.kb = Ts / math.sqrt(ti * td)

    def step(self, r: float, y: float):
        c, g = self.c, self.g
        e = r - y
        dx = 0.0 if self.first else -(y - self.y_prev)
        P = c.kp * e
        I_c = self.I + c.ki_ts * e
        D = c.a_d * self.D + c.b_d * dx
        v = P + I_c + D
        I_new = _clamp(I_c + self.kb * (_clamp(v, g.out_min, g.out_max) - v), g.i_min, g.i_max)
        u = _clamp(P + D + I_new, g.out_min, g.out_max)
        self.I, self.D, self.y_prev, self.e_prev, self.first = I_new, D, y, e, False
        return u, {"sat": u != P + D + I_new}


def make_ctrl(mode: str, impl: str, axis: str):
    g = GAINS[axis]
    if impl == "float":
        if mode == "backcalc":
            return PidFloatBC(g, TS)
        if mode == "none":
            return PidFloat(replace(g, i_min=-3.0e4, i_max=3.0e4), TS, aw_en=False)
        if mode == "limit":
            return PidFloat(g, TS, aw_en=False)
        return PidFloat(g, TS, aw_en=True)
    if mode == "none":
        return PidFixed(replace(g, i_min=-3.0e4, i_max=3.0e4), TS, aw_en=False)
    if mode == "limit":
        return PidFixed(g, TS, aw_en=False)
    return PidFixed(g, TS, aw_en=True)


def run(ctrl, axis: str, r_amp: float, t_end: float = T_END, dist_hi=DIST_HI, dist_lo=DIST_LO):
    """Vòng kín không nhiễu gyro (để so sánh phương pháp sạch). Trả mảng [t, r, w, u, sat]."""
    p = DEFAULT_AXES[axis]
    plant = RateAxis(p, np.random.default_rng(1))
    auth = p.k_u * 500.0                                    # mô-men tối đa N·m
    rows = []
    for k in range(int(round(t_end / TS))):
        t = k * TS
        r = r_amp if t >= T_STEP else 0.0
        y = plant.measure(noise=False)
        u, tr = ctrl.step(r, y)
        sat = tr["sat"] if isinstance(tr, dict) and "sat" in tr else False
        rows.append((t, r, plant.omega_dps, u, float(sat)))
        d = 0.0
        if T_STEP <= t < T_REL:
            d = -dist_hi * auth * math.copysign(1.0, r_amp)
        elif t >= T_REL:
            d = -dist_lo * auth * math.copysign(1.0, r_amp)
        plant.step(u, TS, d)
    return np.array(rows)


def aw_metrics(a: np.ndarray, r_amp: float):
    t, w, u = a[:, 0], a[:, 2], a[:, 3]
    rel = int(round(T_REL / TS))
    sat = np.abs(u) >= 500.0 - 1e-9
    after = np.where(~sat[rel:])[0]
    t_exit = float(after[0]) * TS if len(after) else float("nan")
    post = w[rel:]
    os_pct = max(0.0, (post.max() - r_amp) / r_amp * 100.0)
    bad = np.where(np.abs(post - r_amp) > SETTLE_BAND * r_amp)[0]
    if len(bad) and bad[-1] == len(post) - 1:
        t_set = float("inf")
    else:
        t_set = (bad[-1] + 1) * TS if len(bad) else 0.0
    return t_exit, os_pct, t_set


def fmt_ms(t: float):
    if t != t:
        return "n/a"
    return f">{(T_END - T_REL) * 1e3:.0f} (chưa ổn định)" if t == float("inf") else round(t * 1e3, 1)


def plot_aw():
    res, fx, rows = {}, {}, []
    for m in ("none", "limit", "clamp", "backcalc"):
        res[m] = run(make_ctrl(m, "float", AXIS), AXIS, R_AW)
        te, op, ts = aw_metrics(res[m], R_AW)
        rows.append(dict(method=m, impl="float", t_exit_sat_ms=round(te * 1e3, 1),
                         overshoot_pct=round(op, 1), t_settle_2pct_ms=fmt_ms(ts)))
    for m in ("none", "limit", "clamp"):
        fx[m] = run(make_ctrl(m, "fixed", AXIS), AXIS, R_AW)
        te, op, ts = aw_metrics(fx[m], R_AW)
        rows.append(dict(method=m, impl="fixed_Q16.16", t_exit_sat_ms=round(te * 1e3, 1),
                         overshoot_pct=round(op, 1), t_settle_2pct_ms=fmt_ms(ts),
                         max_abs_dw_vs_float_dps=round(float(np.max(np.abs(fx[m][:, 2] - res[m][:, 2]))), 4)))

    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8.5, 6.4), sharex=True,
                                 gridspec_kw=dict(height_ratios=[3, 2]))
    for ax in (a1, a2):
        ax.axvspan(T_STEP, T_REL, color="#f1f0ec", zorder=0)
    a1.plot(res["clamp"][:, 0], res["clamp"][:, 1], color="#5c5c58", lw=1.2, ls=(0, (4, 3)),
            label="Setpoint r")
    for m in ("none", "limit", "clamp", "backcalc"):
        a1.plot(res[m][:, 0], res[m][:, 2], color=COL[m], lw=2, ls=STY[m], label=LBL[m])
        a2.plot(res[m][:, 0], res[m][:, 3], color=COL[m], lw=2, ls=STY[m])
    a1.plot(fx["clamp"][:, 0], fx["clamp"][:, 2], color="#2b2b29", lw=0, marker="o", ms=3,
            markevery=40, label="Clamping, fixed-point (Golden)")
    a1.set_ylabel(f"ω {AXIS} (deg/s)")
    a1.set_title(f"Anti-windup: u bão hòa {T_REL - T_STEP:.1f} s do nhiễu {DIST_HI:.0%} mô-men tối đa",
                 loc="left", fontsize=11, color="#2b2b29")
    a1.legend(loc="lower right", fontsize=8.5, frameon=False, ncol=2)
    a2.axhline(500, color="#8a8a85", lw=0.8)
    a2.axhline(-500, color="#8a8a85", lw=0.8)
    a2.set_ylabel("u (PWM)")
    a2.set_xlabel("t (s)")
    a2.set_ylim(-560, 560)
    fig.tight_layout()
    PLOTS.mkdir(parents=True, exist_ok=True)
    fig.savefig(PLOTS / "w3_antiwindup.png", dpi=160)
    plt.close(fig)
    write_csv("w3_antiwindup.csv", rows)
    return rows


def dkick_row(axis: str, d_on_meas: bool):
    g, r_amp = GAINS[axis], STEP_DPS[axis]
    pid = PidFixed(g, TS, d_on_meas=d_on_meas)
    pid.step(0.0, 0.0)
    _, o = pid.step(r_amp, 0.0)                      # setpoint nhảy bậc, y chưa đổi
    raw = o["raw"]
    u_pre = from_q(raw["pd"]) + from_q(raw["I_new"])
    return dict(axis=axis, step_dps=r_amp, d_src="measurement" if d_on_meas else "error",
                D_at_step=round(from_q(raw["D"]), 2), u_unclamped=round(u_pre, 1),
                u_out=round(from_q(raw["u"]), 1), sat=bool(raw["flags"] & FLAG_SAT))


def plot_dkick():
    rows = [dkick_row(a, m) for a in ("roll", "pitch", "yaw") for m in (False, True)]
    for a in ("roll", "pitch", "yaw"):
        g = GAINS[a]
        rows.append(dict(axis=a, step_dps=STEP_DPS[a], d_src="analytic b_d·Δr",
                         D_at_step=round(g.kd / (g.tf + TS) * STEP_DPS[a], 2)))

    axis = "roll"
    out = {}
    for name, dom in (("error", False), ("measurement", True)):
        pid = PidFixed(GAINS[axis], TS, d_on_meas=dom)
        plant = RateAxis(DEFAULT_AXES[axis], np.random.default_rng(1))
        seq, upre = [], []
        for k in range(300):
            t = k * TS
            r = STEP_DPS[axis] if t >= 0.1 else 0.0
            y = plant.measure(noise=False)
            u, o = pid.step(r, y)
            seq.append((t, r, plant.omega_dps, u))
            upre.append(from_q(o["raw"]["pd"]) + from_q(o["raw"]["I_new"]))
            plant.step(u, TS)
        out[name] = (np.array(seq), np.array(upre))
    bd = GAINS[axis].kd / (GAINS[axis].tf + TS)

    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8.5, 5.8), sharex=True)
    for name, c, ls in (("error", "#eb6834", "--"), ("measurement", "#2a78d6", "-")):
        s, up = out[name]
        a1.plot(s[:, 0], s[:, 2], color=c, lw=2, ls=ls, label=f"D trên {name}")
        a2.plot(s[:, 0], s[:, 3], color=c, lw=2, ls=ls, drawstyle="steps-post",
                label=f"u sau kẹp, D trên {name}")
    a2.plot(out["error"][0][:, 0], out["error"][1], color="#eb6834", lw=1, alpha=0.6,
            drawstyle="steps-post", label="u trước kẹp, D trên error")
    a1.plot(out["error"][0][:, 0], out["error"][0][:, 1], color="#5c5c58", lw=1.2,
            ls=(0, (4, 3)), label="Setpoint r")
    a1.set_ylabel(f"ω {axis} (deg/s)")
    a1.set_title(f"Derivative kick ({axis}): b_d·Δr = {bd:.2f} × {STEP_DPS[axis]:.0f} = "
                 f"{bd * STEP_DPS[axis]:.0f} PWM thêm vào u", loc="left", fontsize=11, color="#2b2b29")
    a1.legend(loc="lower right", fontsize=9, frameon=False)
    a2.axhline(500, color="#8a8a85", lw=0.8)
    a2.set_ylabel("u (PWM)")
    a2.set_xlabel("t (s)")
    a2.set_xlim(0.09, 0.2)
    a2.legend(loc="upper right", fontsize=8.5, frameon=False)
    fig.tight_layout()
    fig.savefig(PLOTS / "w3_dkick.png", dpi=160)
    plt.close(fig)
    write_csv("w3_dkick.csv", rows)
    return rows


def write_csv(name: str, rows: list[dict]) -> None:
    keys: list[str] = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with open(ROOT / "results" / name, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    for r in plot_aw():
        print(r)
    for r in plot_dkick():
        print(r)
