"""Mô hình plant cho rate loop: motor/ESC lag bậc 1 + vật rắn 1 trục + gyro.

    tau_m * dT/dt = -T + k_u * u          (T: mô-men, N·m; u: lệnh, đơn vị PWM ±500)
    J     * dw/dt = T + T_dist            (w: rad/s)
    y = deg(w) + nhiễu, lượng tử theo gyro (MPU-6050 ±2000 dps: 16.4 LSB per deg/s)

3 trục coi như độc lập (bỏ ghép gyroscopic) — đủ cho rate loop.

PLANT THAM CHIẾU (giả định để kiểm chứng, KHÔNG phải số đo của một drone cụ thể):
quad 3DR Iris trong PX4 SITL Gazebo — PX4/PX4-SITL_gazebo-classic, models/iris/iris.sdf.jinja
(commit ab7dbc5). PID engine không phụ thuộc plant; plant chỉ dùng để chọn gain, kiểm tra
dải fixed-point và đóng vòng kín. Xem docs/spec.md mục 3 và model/sweep_plant.py.

Số gốc từ iris.sdf.jinja:
  m = 1.5 (base) + 0.015 (imu) + 4*0.005 (rotor) = 1.535 kg
  Ixx = Iyy = 0.029125, Izz = 0.055225 kg·m²
  motorConstant k_F = 5.84e-6 N/(rad/s)², momentConstant k_M = 0.06 m
  timeConstantUp/Down = 0.0125 / 0.025 s ; input_scaling = 1000 rad/s cho toàn dải lệnh
  rotor (x, y) = (±0.13, ±0.22) và (±0.13, ±0.20) m

Suy ra (tuyến tính hóa quanh hover, giả định mixer cộng ±u µs vào PWM của mỗi motor,
toàn dải PWM 1000 µs ↔ 0…1000 rad/s):
  F_hover = m·g/4 = 3.765 N,  ω_hover = sqrt(F_hover/k_F) = 802.9 rad/s
  dF/du   = 2·k_F·ω_hover·(1 rad/s per µs) = 9.378e-3 N/µs (mỗi motor)
  k_u roll  = Σ|y_i|·dF/du = 0.84 m · dF/du = 7.877e-3 N·m/µs
  k_u pitch = Σ|x_i|·dF/du = 0.52 m · dF/du = 4.876e-3 N·m/µs
  k_u yaw   = 4·k_M·dF/du                   = 2.251e-3 N·m/µs
  tau_m     = 0.025 s (lấy timeConstantDown, chậm hơn -> bảo thủ cho độ ổn định)
  gyro_noise_dps = 0.05 (MPU-6050 datasheet, Total RMS Noise, DLPF 100 Hz)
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


# PLANT THAM CHIẾU: 3DR Iris (PX4 SITL Gazebo) — nguồn và cách suy ra ở docstring.
DEFAULT_AXES = {
    "roll":  AxisParams("roll",  J=0.029125, tau_m=0.025, k_u=7.877e-3),
    "pitch": AxisParams("pitch", J=0.029125, tau_m=0.025, k_u=4.876e-3),
    "yaw":   AxisParams("yaw",   J=0.055225, tau_m=0.025, k_u=2.251e-3),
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
