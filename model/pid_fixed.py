"""Golden Model v0.9 — PID bit-accurate Q16.16 / Q1.31 (Tuần 2).

Đây là ĐẶC TẢ CHUẨN của PID Engine: C reference (Tuần 3) và RTL (Tuần 5–6) lệch 1 bit là lỗi.
Cùng phương trình với model/pid_float.py; chỉ khác là mọi phép toán đi qua model/fixed.py.

Thứ tự phép toán (FSM Tuần 4 phải theo ĐÚNG thứ tự này — cộng bão hòa không có tính kết hợp):
  a. e  = r - y                    dy = y - y_prev          (FIRST: dy = 0)
  b. P  = mul(Kp, e, 16)           t_i  = mul(Ki', e, 31)
     t_da = mul(a_d, D_prev, 31)   t_db = mul(b_d, dy, 16)
  c. D  = t_da - t_db              I_c  = I_prev + t_i
     pd = P + D                    v    = pd + I_c
  d. freeze = AW_EN và ((v > U_max và e > 0) hoặc (v < U_min và e < 0))
     I_new = I_prev nếu freeze, ngược lại clamp(I_c, I_min, I_max)
     u  = clamp(pd + I_new, U_min, U_max)
     y_prev = y; D_prev = D; I_prev = I_new; FIRST = 0
Mọi +, -, * đều bão hòa 32-bit và bật cờ OVF nếu tràn. So sánh v với U_max/U_min và e với 0 là so sánh có dấu.

Định dạng hệ số (thanh ghi kênh, xem kế hoạch mục Register Map):
  KP     Q16.16   Kp
  KI_TS  Q1.31    Ki·Ts            (biến thể phân tích: Q16.16, xem analyze.py — phần cứng KHÔNG hỗ trợ)
  KD_A   Q1.31    a_d = Tf/(Tf+Ts)
  KD_B   Q16.16   b_d = Kd/(Tf+Ts)
  OUT_MAX/OUT_MIN/I_MAX/I_MIN  Q16.16
State/I-O: SP, MEAS, OUT, I_STATE, D_STATE, Y_PREV, P_DBG đều Q16.16.

D_SRC (preview cho Tuần 3): d_on_meas=False dùng dy = e_prev - e, nên D = a_d·D - b_d·dy vẫn đúng
một datapath; phần cứng chỉ cần mux nguồn của dy (và thêm thanh ghi e_prev).
"""
from __future__ import annotations

from dataclasses import dataclass, field

from fixed import FRAC16, FRAC31, clamp, from_q, q_add, q_mul, q_sub, to_hex32, to_q
from pid_float import PidCoeffs, PidGains

VERSION = "0.9"

# Thứ tự cột trong trace = thứ tự thanh ghi làm việc của FSM (Tuần 4) và vec_trace (Tuần 3/6).
TRACE_KEYS = ("e", "dy", "P", "t_i", "t_da", "t_db", "D", "I_c", "pd", "v", "I_new", "u")

# Bit cờ trong trace["flags"]; khớp từng kênh của STATUS.SAT / AWF / OVF.
FLAG_SAT = 1 << 0
FLAG_AWF = 1 << 1
FLAG_OVF = 1 << 2

# Bit trong trace["ovf_ops"]: phép toán nào tràn (chỉ để debug; phần cứng gộp thành 1 cờ OVF).
OVF_OPS = ("e", "dy", "P", "t_i", "t_da", "t_db", "D", "I_c", "pd", "v", "u_sum")


@dataclass
class PidFixedCfg:
    """Đúng nội dung các thanh ghi cấu hình của một kênh (số nguyên, two's complement)."""
    kp: int
    ki_ts: int
    kd_a: int
    kd_b: int
    out_max: int
    out_min: int
    i_max: int
    i_min: int
    ki_frac: int = FRAC31      # shift của Ki' — 31 là định dạng phần cứng
    ad_frac: int = FRAC31      # shift của a_d — 31 là định dạng phần cứng

    @classmethod
    def from_gains(cls, g: PidGains, Ts: float, ki_frac: int = FRAC31,
                   ad_frac: int = FRAC31) -> "PidFixedCfg":
        """Lượng tử hóa hệ số giống hệt cách firmware sẽ tính rồi ghi vào thanh ghi."""
        c = PidCoeffs.from_gains(g, Ts)
        for name, val, frac in (("Ki*Ts", c.ki_ts, ki_frac), ("a_d", c.a_d, ad_frac)):
            if frac == FRAC31 and not (0.0 <= val < 1.0):
                raise ValueError(f"{name} = {val:.6g} ngoài miền Q1.31 [0, 1) — giảm Ts hoặc gain")
        return cls(kp=to_q(c.kp), ki_ts=to_q(c.ki_ts, ki_frac), kd_a=to_q(c.a_d, ad_frac),
                   kd_b=to_q(c.b_d), out_max=to_q(g.out_max), out_min=to_q(g.out_min),
                   i_max=to_q(g.i_max), i_min=to_q(g.i_min), ki_frac=ki_frac, ad_frac=ad_frac)

    def cfg_err(self) -> bool:
        """STATUS.CFG_ERR: min > max."""
        return self.out_min > self.out_max or self.i_min > self.i_max

    def regs(self) -> dict[str, str]:
        """Giá trị hex ghi vào thanh ghi (tên theo register map)."""
        return {"KP": to_hex32(self.kp), "KI_TS": to_hex32(self.ki_ts), "KD_A": to_hex32(self.kd_a),
                "KD_B": to_hex32(self.kd_b), "OUT_MAX": to_hex32(self.out_max),
                "OUT_MIN": to_hex32(self.out_min), "I_MAX": to_hex32(self.i_max),
                "I_MIN": to_hex32(self.i_min)}


@dataclass
class PidFixedChannel:
    """Một kênh PID. State giữ dạng số nguyên đúng như thanh ghi I_STATE / D_STATE / Y_PREV."""
    cfg: PidFixedCfg
    d_on_meas: bool = True      # CTRL.D_SRC
    aw_en: bool = True          # CTRL.AW_EN
    I: int = 0
    D: int = 0
    y_prev: int = 0
    e_prev: int = 0
    first: bool = True
    last: dict = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.cfg.cfg_err():
            raise ValueError("min > max (phần cứng sẽ báo CFG_ERR và không tính)")

    def reset(self, i0: int = 0) -> None:
        """CTRL.SOFT_RST (I, D về 0; FIRST ← 1), tùy chọn preset I_STATE (bumpless)."""
        self.I, self.D, self.y_prev, self.e_prev, self.first = i0, 0, 0, 0, True

    def step(self, r: int, y: int) -> tuple[int, dict]:
        """Một lần tính. r, y: mã Q16.16. Trả (u, trace) với trace chứa mọi giá trị trung gian."""
        c = self.cfg
        ovf = 0

        def chk(res: tuple[int, bool], op: str) -> int:
            nonlocal ovf
            val, o = res
            if o:
                ovf |= 1 << OVF_OPS.index(op)
            return val

        # a. sai lệch và vi phân
        e = chk(q_sub(r, y), "e")
        if self.first:
            dy = 0
        elif self.d_on_meas:
            dy = chk(q_sub(y, self.y_prev), "dy")
        else:
            dy = chk(q_sub(self.e_prev, e), "dy")
        # b. bốn phép nhân, thứ tự cố định (bộ nhân chia sẻ)
        P = chk(q_mul(c.kp, e, FRAC16), "P")
        t_i = chk(q_mul(c.ki_ts, e, c.ki_frac), "t_i")
        t_da = chk(q_mul(c.kd_a, self.D, c.ad_frac), "t_da")
        t_db = chk(q_mul(c.kd_b, dy, FRAC16), "t_db")
        # c. cộng/trừ
        D = chk(q_sub(t_da, t_db), "D")
        I_c = chk(q_add(self.I, t_i), "I_c")
        pd = chk(q_add(P, D), "pd")
        v = chk(q_add(pd, I_c), "v")
        # d. anti-windup (clamping / conditional integration) và giới hạn đầu ra
        freeze = self.aw_en and ((v > c.out_max and e > 0) or (v < c.out_min and e < 0))
        I_new = self.I if freeze else clamp(I_c, c.i_min, c.i_max)
        u_sum = chk(q_add(pd, I_new), "u_sum")
        u = clamp(u_sum, c.out_min, c.out_max)

        flags = (FLAG_SAT if u != u_sum else 0) | (FLAG_AWF if freeze else 0) | (FLAG_OVF if ovf else 0)
        trace = {"e": e, "dy": dy, "P": P, "t_i": t_i, "t_da": t_da, "t_db": t_db, "D": D,
                 "I_c": I_c, "pd": pd, "v": v, "I_new": I_new, "u": u,
                 "flags": flags, "ovf_ops": ovf, "first": self.first}
        self.I, self.D, self.y_prev, self.e_prev, self.first = I_new, D, y, e, False
        self.last = trace
        return u, trace


class PidFixed:
    """Bọc PidFixedChannel với giao diện số thực giống PidFloat — dùng cho mô phỏng vòng kín.

    Biên lượng tử hóa đầu vào/ra chính là biên MMIO: CPU ghi SP/MEAS dạng Q16.16, đọc OUT dạng Q16.16.
    """

    def __init__(self, g: PidGains, Ts: float, d_on_meas: bool = True, aw_en: bool = True,
                 ki_frac: int = FRAC31, ad_frac: int = FRAC31):
        self.g, self.Ts = g, Ts
        self.cfg = PidFixedCfg.from_gains(g, Ts, ki_frac=ki_frac, ad_frac=ad_frac)
        self.ch = PidFixedChannel(self.cfg, d_on_meas=d_on_meas, aw_en=aw_en)

    def reset(self, i0: float = 0.0) -> None:
        self.ch.reset(to_q(i0))

    def step(self, r: float, y: float) -> tuple[float, dict]:
        rq, yq = to_q(r), to_q(y)
        uq, tr = self.ch.step(rq, yq)
        out = {k: from_q(tr[k]) for k in ("e", "P", "I_c", "D", "v", "u")}
        out.update(I=from_q(tr["I_new"]), sat=bool(tr["flags"] & FLAG_SAT),
                   aw_freeze=bool(tr["flags"] & FLAG_AWF), ovf=bool(tr["flags"] & FLAG_OVF),
                   r_q=rq, y_q=yq, raw=tr)
        return from_q(uq), out
