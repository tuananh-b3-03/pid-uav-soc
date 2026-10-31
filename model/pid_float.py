"""PID tham chiếu float64 — ĐÚNG phương trình sẽ đưa vào phần cứng (mục "Phương trình PID rời rạc").

    e   = r - y
    P   = Kp*e
    I_c = I[n-1] + Ki'*e                       Ki' = Ki*Ts
    D   = a_d*D[n-1] + b_d*dx                  a_d = Tf/(Tf+Ts), b_d = Kd/(Tf+Ts)
          dx = -(y - y_prev)   nếu d_on_meas   (chống derivative kick)
          dx =  (e - e_prev)   nếu không        (để trình diễn D-kick ở E3)
    v   = P + I_c + D
    I   = I[n-1]                       nếu aw_en và ((v>Umax và e>0) hoặc (v<Umin và e<0))
          clamp(I_c, Imin, Imax)       ngược lại
    u   = clamp(P + D + I, Umin, Umax)

Thứ tự phép toán ở đây cũng là thứ tự pid_fixed.py (Tuần 2) và FSM (Tuần 4) phải theo.
Lưu ý phần cứng: chế độ D trên error cần lưu e_prev (hoặc r_prev) — một thanh ghi kênh nữa, ví dụ +0x3C.
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class PidGains:
    kp: float
    ki: float          # 1/s
    kd: float          # s
    tf: float          # hằng số thời gian lọc D, s
    out_min: float = -500.0
    out_max: float = 500.0
    i_min: float = -250.0
    i_max: float = 250.0


@dataclass
class PidCoeffs:
    """Hệ số đã tính sẵn — đúng những gì CPU sẽ ghi vào thanh ghi."""
    kp: float
    ki_ts: float
    a_d: float
    b_d: float

    @classmethod
    def from_gains(cls, g: PidGains, Ts: float) -> "PidCoeffs":
        return cls(kp=g.kp, ki_ts=g.ki * Ts, a_d=g.tf / (g.tf + Ts), b_d=g.kd / (g.tf + Ts))


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


class PidFloat:
    def __init__(self, g: PidGains, Ts: float, d_on_meas: bool = True, aw_en: bool = True):
        if g.out_min > g.out_max or g.i_min > g.i_max:
            raise ValueError("min > max (phần cứng sẽ báo CFG_ERR)")
        self.g, self.Ts = g, Ts
        self.c = PidCoeffs.from_gains(g, Ts)
        self.d_on_meas, self.aw_en = d_on_meas, aw_en
        self.reset()

    def reset(self, i0: float = 0.0) -> None:
        """Tương đương CTRL.SOFT_RST + preset I_STATE (bumpless)."""
        self.I, self.D = i0, 0.0
        self.y_prev, self.e_prev = 0.0, 0.0
        self.first = True

    def step(self, r: float, y: float) -> tuple[float, dict]:
        c, g = self.c, self.g
        e = r - y
        if self.first:
            dx = 0.0
        else:
            dx = -(y - self.y_prev) if self.d_on_meas else (e - self.e_prev)
        P = c.kp * e
        I_c = self.I + c.ki_ts * e
        D = c.a_d * self.D + c.b_d * dx
        v = P + I_c + D
        freeze = self.aw_en and ((v > g.out_max and e > 0) or (v < g.out_min and e < 0))
        I_new = self.I if freeze else _clamp(I_c, g.i_min, g.i_max)
        u = _clamp(P + D + I_new, g.out_min, g.out_max)

        self.I, self.D, self.y_prev, self.e_prev, self.first = I_new, D, y, e, False
        trace = {"e": e, "P": P, "I_c": I_c, "D": D, "v": v, "I": I_new, "u": u,
                 "sat": u != P + D + I_new, "aw_freeze": freeze}
        return u, trace
