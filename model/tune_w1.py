"""Tuần 1 — dò gain bằng grid search: tối thiểu ITAE, có ràng buộc theo chỉ tiêu trong spec.

Chạy:   python model/tune_w1.py roll        (hoặc pitch / yaw)
Trong các bộ đạt chỉ tiêu, ưu tiên Kp NHỎ NHẤT (ít khuếch đại nhiễu gyro, dư margin hơn), sau đó ITAE.
Tối thiểu ITAE thuần túy luôn đẩy Kp ra mép lưới — đó là lý do không dùng nó làm tiêu chí duy nhất.
Chép bộ đầu tiên vào GAINS trong run_w1_step.py.
Chạy không nhiễu để kết quả tất định. Khi đổi tham số plant -> chạy lại.
"""
from __future__ import annotations

import itertools
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_w1_step as w1  # noqa: E402
from pid_float import PidGains  # noqa: E402

# Dải Kp theo trục (yaw có k_u nhỏ nên cần Kp lớn hơn). Giữ Kp vừa phải để nhiễu gyro không khuếch đại quá.
KP_RANGE = {"roll": (0.5, 25.0), "pitch": (0.5, 25.0), "yaw": (2.0, 80.0)}
GRID = {
    "ki_over_kp": [2.0, 4.0, 6.0, 8.0, 12.0],       # Ki = Kp * (1/Ti)
    "kd_over_kp": [0.0, 0.005, 0.01, 0.015, 0.02],  # Kd = Kp * Td
}
TF = 0.008


def itae(s: dict[str, np.ndarray], amp: float) -> float:
    win = s["t"] >= w1.T_STEP
    tt = s["t"][win] - w1.T_STEP
    return float(np.sum(tt * np.abs(amp - s["w"][win])) * w1.TS)


def main(axis: str) -> None:
    amp, tgt = w1.STEP_DPS[axis], w1.TARGET[axis]
    found = []
    kps = np.geomspace(*KP_RANGE[axis], 16)
    for kp, r_i, r_d in itertools.product(kps, GRID["ki_over_kp"], GRID["kd_over_kp"]):
        w1.GAINS[axis] = PidGains(kp=float(kp), ki=float(kp * r_i), kd=float(kp * r_d), tf=TF)
        s = w1.simulate(axis, noise=False)
        m = w1.step_metrics(s, amp)
        if all(m[k] <= v for k, v in tgt.items()):
            found.append((itae(s, amp), float(kp), float(kp * r_i), float(kp * r_d), m))
    found.sort(key=lambda x: (round(x[1], 6), x[0]))   # Kp nhỏ nhất trước, rồi ITAE
    if not found:
        print("Không bộ gain nào đạt chỉ tiêu — nới GRID hoặc xem lại plant/chỉ tiêu.")
        return
    print(f"{axis}: {len(found)} bộ đạt. 5 bộ Kp nhỏ nhất (ưu tiên):")
    for J, kp, ki, kd, m in found[:5]:
        print(f"  kp={kp:7.3f} ki={ki:8.3f} kd={kd:7.4f} tf={TF}  ITAE={J:8.4f}  "
              f"rise={m['rise_ms']:.0f}ms OS={m['overshoot_pct']:.1f}% settle={m['settle_ms']:.0f}ms")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "roll")
