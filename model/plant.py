"""Mô hình plant cho rate loop: motor/ESC lag bậc 1 + vật rắn 1 trục + gyro.

    tau_m * dT/dt = -T + k_u * u          (T: mô-men, N·m; u: lệnh, đơn vị PWM ±500)
    J     * dw/dt = T + T_dist            (w: rad/s)
    y = deg(w) + nhiễu, lượng tử theo gyro (MPU-6050 ±2000 dps: 16.4 LSB per deg/s)

3 trục coi như độc lập (bỏ ghép gyroscopic) — đủ cho rate loop.

!!! Mọi số trong DEFAULT_AXES là GIÁ TRỊ GIỮ CHỖ để code chạy được.
!!! Tuần 1: thay bằng số có nguồn (paper/datasheet của khung, motor, ESC) và ghi vào docs/spec.md mục 3.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class AxisParams:
    name: str
    J: float                       # kg·m^2
    tau_m: float                   # s
    k_u: float                     # N·m per PWM unit
    gyro_noise_dps: float = 0.05   # RMS sau DLPF, deg/s
    gyro_lsb_per_dps: float = 16.4
    gyro_range_dps: float = 2000.0


# GIÁ TRỊ GIỮ CHỖ — xem docstring.
DEFAULT_AXES = {
    "roll":  AxisParams("roll",  J=0.010, tau_m=0.030, k_u=1.2e-3),
    "pitch": AxisParams("pitch", J=0.011, tau_m=0.030, k_u=1.2e-3),
    "yaw":   AxisParams("yaw",   J=0.018, tau_m=0.030, k_u=4.0e-4),
}


class RateAxis:
    """Một trục. State x = [T (N·m), w (rad/s)]."""

    def __init__(self, p: AxisParams, rng: np.random.Generator | None = None):
        self.p = p
        self.rng = rng or np.random.default_rng(0)
        self.x = np.zeros(2)

    def reset(self, w0_dps: float = 0.0) -> None:
        self.x = np.array([0.0, math.radians(w0_dps)])

    def _f(self, x: np.ndarray, u: float, t_dist: float) -> np.ndarray:
        T, _w = x
        return np.array([(-T + self.p.k_u * u) / self.p.tau_m,
                         (T + t_dist) / self.p.J])

    def step(self, u: float, Ts: float, t_dist: float = 0.0, substeps: int = 10) -> None:
        """Giữ u không đổi (ZOH) trong Ts, tích phân RK4 với Ts/substeps."""
        h = Ts / substeps
        x = self.x
        for _ in range(substeps):
            k1 = self._f(x, u, t_dist)
            k2 = self._f(x + 0.5 * h * k1, u, t_dist)
            k3 = self._f(x + 0.5 * h * k2, u, t_dist)
            k4 = self._f(x + h * k3, u, t_dist)
            x = x + (h / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)
        self.x = x

    @property
    def omega_dps(self) -> float:
        return math.degrees(self.x[1])

    def measure(self, noise: bool = True) -> float:
        """Giá trị gyro trả về (deg/s), đã cộng nhiễu, lượng tử và kẹp dải đo."""
        w = self.omega_dps
        if noise and self.p.gyro_noise_dps > 0:
            w += self.rng.normal(0.0, self.p.gyro_noise_dps)
        counts = round(w * self.p.gyro_lsb_per_dps)
        lim = round(self.p.gyro_range_dps * self.p.gyro_lsb_per_dps)
        counts = max(-lim - 1, min(lim, counts))
        return counts / self.p.gyro_lsb_per_dps
