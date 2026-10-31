"""Quét plant: chứng minh PID engine dùng được cho nhiều khung drone (chỉ đổi gain, không đổi phần cứng).

Chạy:   python model/sweep_plant.py               (lưới 3x3x3 = 27 plant mỗi trục, không nhiễu)
        python model/sweep_plant.py --retune      (plant nào FAIL với gain danh định -> tune lại)
Ra:     results/sweep_plant.csv

Mỗi trục: J, tau_m, k_u nhân với hệ số {0.5, 1.0, 1.5} quanh plant tham chiếu (3DR Iris, plant.py).
  1) Chạy kịch bản step + nhiễu tải của run_w1_step.py với GAIN DANH ĐỊNH -> đo độ bền (robustness).
  2) --retune: plant nào FAIL thì dò lại gain bằng lưới của tune_w1.py -> có tồn tại bộ gain đạt chỉ tiêu
     nghĩa là cùng một engine (cùng phương trình, cùng phần cứng) vẫn điều khiển được khung đó.
Cột peak_* = |giá trị lớn nhất| của e, P, I, D, u trong mọi lần chạy: dùng để kiểm dải Q16.16 (±32768).
"""
from __future__ import annotations

import argparse
import csv
import dataclasses
import itertools
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plant as plant_mod  # noqa: E402
import run_w1_step as w1  # noqa: E402
import tune_w1  # noqa: E402
from pid_float import PidFloat, PidGains  # noqa: E402

FACTORS = (0.5, 1.0, 1.5)
Q16_MAX = 32768.0


def run_case(axis: str, gains: PidGains) -> tuple[dict[str, float], dict[str, float]]:
    """Mô phỏng kịch bản w1 với gain cho trước; trả (metrics, peak |e,P,I,D,u|)."""
    saved = w1.GAINS[axis]
    w1.GAINS[axis] = gains
    try:
        s = w1.simulate(axis, noise=False)
    finally:
        w1.GAINS[axis] = saved
    m = w1.step_metrics(s, w1.STEP_DPS[axis])
    e = s["r"] - s["y"]
    peaks = {"e": np.abs(e).max(), "P": np.abs(s["P"]).max(), "I": np.abs(s["I"]).max(),
             "D": np.abs(s["D"]).max(), "u": np.abs(s["u"]).max()}
    return m, {k: float(v) for k, v in peaks.items()}


def passes(axis: str, m: dict[str, float]) -> bool:
    return all(m[k] <= v for k, v in w1.TARGET[axis].items())


def retune(axis: str) -> PidGains | None:
    """Lưới giống tune_w1.py; trả bộ Kp nhỏ nhất đạt chỉ tiêu (rồi ITAE nhỏ nhất)."""
    best = None
    for kp in np.geomspace(*tune_w1.KP_RANGE[axis], 16):
        for r_i, r_d in itertools.product(tune_w1.GRID["ki_over_kp"], tune_w1.GRID["kd_over_kp"]):
            g = PidGains(kp=float(kp), ki=float(kp * r_i), kd=float(kp * r_d), tf=tune_w1.TF)
            m, _ = run_case(axis, g)
            if passes(axis, m):
                saved = w1.GAINS[axis]
                w1.GAINS[axis] = g
                j = tune_w1.itae(w1.simulate(axis, noise=False), w1.STEP_DPS[axis])
                w1.GAINS[axis] = saved
                if best is None or j < best[0]:
                    best = (j, g)
        if best is not None:
            return best[1]          # Kp nhỏ nhất có nghiệm
    return None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--retune", action="store_true", help="tune lại các plant FAIL với gain danh định")
    args = ap.parse_args()
    out = w1.ROOT / "results"
    out.mkdir(parents=True, exist_ok=True)

    nominal = dict(plant_mod.DEFAULT_AXES)
    rows, peak_all = [], {k: 0.0 for k in ("e", "P", "I", "D", "u")}
    for axis in w1.GAINS:
        base = nominal[axis]
        n_ok = n_retuned = n_total = 0
        for fj, ft, fk in itertools.product(FACTORS, FACTORS, FACTORS):
            p = dataclasses.replace(base, J=base.J * fj, tau_m=base.tau_m * ft, k_u=base.k_u * fk)
            plant_mod.DEFAULT_AXES[axis] = p          # run_w1_step dùng chung dict này
            g = w1.GAINS[axis]
            m, pk = run_case(axis, g)
            ok = passes(axis, m)
            mode = "nominal"
            if not ok and args.retune:
                g2 = retune(axis)
                if g2 is not None:
                    g, mode = g2, "retuned"
                    m, pk = run_case(axis, g)
                    ok = passes(axis, m)
                    n_retuned += ok
            n_total += 1
            n_ok += ok
            for k in peak_all:
                peak_all[k] = max(peak_all[k], pk[k])
            rows.append({"axis": axis, "J_x": fj, "tau_m_x": ft, "k_u_x": fk,
                         "J": p.J, "tau_m": p.tau_m, "k_u": p.k_u, "gains": mode,
                         "kp": round(g.kp, 4), "ki": round(g.ki, 4), "kd": round(g.kd, 5),
                         **{k: round(v, 3) for k, v in m.items()},
                         **{f"peak_{k}": round(v, 3) for k, v in pk.items()},
                         "pass": "PASS" if ok else "FAIL"})
        plant_mod.DEFAULT_AXES[axis] = base
        extra = f", {n_retuned} nhờ tune lại" if args.retune else ""
        print(f"{axis:6}: {n_ok}/{n_total} plant đạt chỉ tiêu{extra}")
        for r in rows:
            if r["axis"] == axis and r["pass"] == "FAIL":
                print(f"         FAIL  J×{r['J_x']} tau×{r['tau_m_x']} k_u×{r['k_u_x']}  "
                      f"rise={r['rise_ms']:.0f}ms OS={r['overshoot_pct']:.1f}% settle={r['settle_ms']:.0f}ms")

    with open(out / "sweep_plant.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    print("Dải tín hiệu lớn nhất trên mọi plant (so với giới hạn Q16.16 ±32768):")
    print("  " + "  ".join(f"|{k}|max={v:.1f}" for k, v in peak_all.items())
          + f"   -> dư {Q16_MAX / max(peak_all.values()):.0f}x")
    return 0


if __name__ == "__main__":
    sys.exit(main())
