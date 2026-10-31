"""Tuần 1 — step response vòng kín 3 trục với PID float (tham chiếu "lý tưởng").

Chạy:   python model/run_w1_step.py            (có nhiễu gyro)
        python model/run_w1_step.py --no-noise
Ra:     results/plots/w1_step_float.png, results/w1_step_float.csv, results/w1_metrics.csv

Kịch bản mỗi trục: r nhảy 0 -> STEP_DPS tại T_STEP; nhiễu tải (torque step) tại T_DIST.
"""
from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from pid_float import PidFloat, PidGains  # noqa: E402
from plant import DEFAULT_AXES, RateAxis  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
TS = 1e-3            # 1 kHz rate loop
T_END = 0.80
T_STEP = 0.05
T_DIST = 0.45

# Gain đã tune cho PLANT THAM CHIẾU (3DR Iris, PX4 SITL) trong plant.py. Đổi plant -> phải tune lại.
# Kp: đơn vị PWM per deg/s; Ki: 1/s; Kd: s; Tf: s
# Chọn từ `python model/tune_w1.py <axis>`: không lấy bộ Kp nhỏ nhất (OS ≈ 9.9 %, sát ngưỡng)
# mà lấy bộ có dư biên cả rise/OS/settle để chịu được plant lệch ±50 % (model/sweep_plant.py), làm tròn.
GAINS = {
    "roll":  PidGains(kp=5.2, ki=10.4, kd=0.078, tf=0.008),
    "pitch": PidGains(kp=8.8, ki=17.6, kd=0.13, tf=0.008),
    "yaw":   PidGains(kp=18.3, ki=36.6, kd=0.27, tf=0.008),
}
# Biên độ nhỏ để vòng kín chạy trong vùng tuyến tính (u ít bão hòa); thử bão hòa/windup để ở Tuần 3.
STEP_DPS = {"roll": 50.0, "pitch": 50.0, "yaw": 30.0}
# Nhiễu tải (N·m) chọn để độ lệch đỉnh ≈ 4 deg/s như kịch bản gốc; ≈ 4–9 % mô-men tối đa k_u·500 của trục
DIST_NM = {"roll": -0.15, "pitch": -0.15, "yaw": -0.1}

# Chỉ tiêu trong docs/spec.md mục 4
TARGET = {
    "roll":  {"rise_ms": 60, "overshoot_pct": 10, "settle_ms": 200},
    "pitch": {"rise_ms": 60, "overshoot_pct": 10, "settle_ms": 200},
    "yaw":   {"rise_ms": 120, "overshoot_pct": 10, "settle_ms": 400},
}


def simulate(axis: str, noise: bool, seed: int = 1) -> dict[str, np.ndarray]:
    plant = RateAxis(DEFAULT_AXES[axis], np.random.default_rng(seed))
    pid = PidFloat(GAINS[axis], TS)
    n = int(round(T_END / TS))
    out = {k: np.zeros(n) for k in ("t", "r", "y", "w", "u", "P", "I", "D", "aw")}
    for k in range(n):
        t = k * TS
        r = STEP_DPS[axis] if t >= T_STEP else 0.0
        y = plant.measure(noise)                      # lấy mẫu gyro
        u, tr = pid.step(r, y)                        # tính PID (giả định trễ tính = 0)
        out["t"][k], out["r"][k], out["y"][k] = t, r, y
        out["w"][k], out["u"][k] = plant.omega_dps, u
        out["P"][k], out["I"][k], out["D"][k] = tr["P"], tr["I"], tr["D"]
        out["aw"][k] = tr["aw_freeze"]
        dist = DIST_NM[axis] if t >= T_DIST else 0.0
        plant.step(u, TS, dist)                       # ZOH u trong Ts
    return out


def step_metrics(s: dict[str, np.ndarray], amp: float) -> dict[str, float]:
    t, w = s["t"], s["w"]
    win = (t >= T_STEP) & (t < T_DIST)
    tw, ww = t[win] - T_STEP, w[win]
    inf = float("inf")

    def first_cross(level: float) -> float:
        idx = np.nonzero(ww >= level)[0]
        return tw[idx[0]] if idx.size else inf

    rise = first_cross(0.9 * amp) - first_cross(0.1 * amp)
    out_idx = np.nonzero(np.abs(ww - amp) > 0.05 * amp)[0]
    settle = 0.0 if not out_idx.size else (tw[out_idx[-1] + 1] if out_idx[-1] + 1 < tw.size else inf)
    tail = (t >= T_DIST - 0.05) & (t < T_DIST)
    dwin = t >= T_DIST
    dev = np.abs(w[dwin] - amp)
    rec_idx = np.nonzero(dev > 0.05 * amp)[0]
    if not rec_idx.size:
        recover = 0.0
    elif rec_idx[-1] + 1 < dev.size:
        recover = t[dwin][rec_idx[-1] + 1] - T_DIST
    else:
        recover = inf
    return {
        "rise_ms": 1e3 * rise if np.isfinite(rise) else inf,
        "overshoot_pct": 100 * max(0.0, ww.max() - amp) / amp,
        "settle_ms": 1e3 * settle,
        "ss_err_dps": float(np.mean(amp - w[tail])),
        "dist_peak_dps": float(dev.max()),
        "dist_recover_ms": 1e3 * recover,
        "u_sat_ms": 1e3 * TS * float(np.sum(np.abs(s["u"]) >= 499.999)),
    }


def plot(results: dict[str, dict[str, np.ndarray]], path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ink, ink2, grid, surf = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"
    c_w, c_u = "#2a78d6", "#eb6834"
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": ink2, "axes.labelcolor": ink,
                         "xtick.color": ink2, "ytick.color": ink2, "axes.facecolor": surf,
                         "figure.facecolor": "white"})
    fig, axs = plt.subplots(3, 2, figsize=(10, 7.5), sharex=True)
    for row, (axis, s) in enumerate(results.items()):
        t = s["t"] * 1e3
        a0, a1 = axs[row]
        a0.plot(t, s["r"], color=ink2, lw=1.2, ls="--", label="r (setpoint)")
        a0.plot(t, s["w"], color=c_w, lw=1.6, label="ω (thật)")
        a0.set_ylabel(f"{axis}\nω [deg/s]")
        a1.plot(t, s["u"], color=c_u, lw=1.4)
        a1.axhline(500, color=ink2, lw=0.8, ls=":")
        a1.axhline(-500, color=ink2, lw=0.8, ls=":")
        a1.set_ylabel("u [PWM]")
        for a in (a0, a1):
            a.axvline(T_DIST * 1e3, color=grid, lw=1.0)
            a.grid(True, color=grid, lw=0.6)
            for sp in ("top", "right"):
                a.spines[sp].set_visible(False)
        if row == 0:
            a0.legend(frameon=False, loc="lower right")
            a0.set_title("Rate ω bám setpoint (đường dọc: nhiễu tải)", loc="left", color=ink)
            a1.set_title("Lệnh điều khiển u (chấm: giới hạn ±500)", loc="left", color=ink)
    for a in axs[-1]:
        a.set_xlabel("t [ms]")
    fig.suptitle("Tuần 1 — PID float, plant tham chiếu 3DR Iris (PX4 SITL), Ts = 1 ms", x=0.01, ha="left",
                 fontsize=11, color=ink, fontweight="bold")
    fig.tight_layout()
    fig.savefig(path, dpi=150)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-noise", action="store_true")
    args = ap.parse_args()
    (ROOT / "results" / "plots").mkdir(parents=True, exist_ok=True)

    results, rows, ok_all = {}, [], True
    for axis in GAINS:
        s = simulate(axis, noise=not args.no_noise)
        results[axis] = s
        m = step_metrics(s, STEP_DPS[axis])
        tgt = TARGET[axis]
        ok = all(m[k] <= v for k, v in tgt.items())
        ok_all &= ok
        rows.append({"axis": axis, **{k: round(v, 3) for k, v in m.items()},
                     "pass": "PASS" if ok else "FAIL"})

    with open(ROOT / "results" / "w1_metrics.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    with open(ROOT / "results" / "w1_step_float.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["axis", "t", "r", "y", "w", "u", "P", "I", "D", "aw_freeze"])
        for axis, s in results.items():
            for k in range(len(s["t"])):
                w.writerow([axis] + [f"{s[c][k]:.6g}" for c in ("t", "r", "y", "w", "u", "P", "I", "D", "aw")])
    plot(results, ROOT / "results" / "plots" / "w1_step_float.png")

    hdr = f"{'axis':6} {'rise':>7} {'OS%':>6} {'settle':>8} {'ss_err':>8} {'dist_pk':>8} {'recov':>7}  kết quả"
    print(hdr)
    for r in rows:
        print(f"{r['axis']:6} {r['rise_ms']:6.1f}m {r['overshoot_pct']:6.1f} {r['settle_ms']:7.1f}m "
              f"{r['ss_err_dps']:8.2f} {r['dist_peak_dps']:8.1f} {r['dist_recover_ms']:6.1f}m  {r['pass']}")
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
