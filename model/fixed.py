"""Bit-accurate Q-format arithmetic — the single source of truth for Python, C and RTL.

Mọi hàm trả về số nguyên Python biểu diễn word 32-bit two's complement.
Quy ước (xem mục "Quy ước kỹ thuật dùng chung" trong kế hoạch):
  - Q16.16 cho state và I/O; Q1.31 cho Ki*Ts và a_d.
  - Nhân: tích 64-bit, cộng 0.5 LSB (round-half-up), arithmetic shift, bão hòa 32-bit.
  - Cộng/trừ: bão hòa 32-bit.
Int của Python không bao giờ tràn, nên MỌI phép toán phải đi qua sat32().
"""
from __future__ import annotations

import math

FRAC16 = 16
FRAC31 = 31
INT32_MIN = -(1 << 31)
INT32_MAX = (1 << 31) - 1


def sat32(x: int) -> int:
    """Kẹp một số nguyên về miền int32."""
    if x < INT32_MIN:
        return INT32_MIN
    if x > INT32_MAX:
        return INT32_MAX
    return x


def to_q(x: float, frac: int = FRAC16) -> int:
    """Số thực -> mã Q. Dùng floor(x*2^frac + 0.5), KHÔNG dùng round() (banker's rounding)."""
    return sat32(math.floor(x * (1 << frac) + 0.5))


def from_q(q: int, frac: int = FRAC16) -> float:
    """Mã Q -> số thực."""
    return q / (1 << frac)


def q_mul(a: int, b: int, sh: int = FRAC16) -> tuple[int, bool]:
    """Nhân Q: (a*b + 2^(sh-1)) >> sh, bão hòa. Trả (kết quả, cờ overflow).

    sh=16: Q16.16 x Q16.16 -> Q16.16
    sh=31: Q1.31  x Q16.16 -> Q16.16
    `>>` của Python là floor division theo lũy thừa 2 = arithmetic shift của Verilog (>>>) trên signed.
    """
    r = (a * b + (1 << (sh - 1))) >> sh
    y = sat32(r)
    return y, y != r


def q_add(a: int, b: int) -> tuple[int, bool]:
    """Cộng bão hòa 32-bit. Trả (kết quả, cờ overflow)."""
    s = a + b
    y = sat32(s)
    return y, y != s


def q_sub(a: int, b: int) -> tuple[int, bool]:
    """Trừ bão hòa 32-bit. Trả (kết quả, cờ overflow)."""
    s = a - b
    y = sat32(s)
    return y, y != s


def clamp(v: int, lo: int, hi: int) -> int:
    """Kẹp có dấu; yêu cầu lo <= hi (phần cứng báo CFG_ERR nếu vi phạm)."""
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def to_hex32(x: int) -> str:
    """Word 32-bit two's complement dạng 8 ký tự hex — định dạng file vector cho $readmemh."""
    return format(x & 0xFFFFFFFF, "08x")


def from_hex32(s: str) -> int:
    """Ngược lại của to_hex32."""
    v = int(s, 16)
    return v - (1 << 32) if v & 0x80000000 else v


def quant_report(name: str, x: float, frac: int) -> dict:
    """Một dòng của bảng lượng tử hóa hệ số (Tuần 2)."""
    q = to_q(x, frac)
    back = from_q(q, frac)
    rel = abs(back - x) / abs(x) if x != 0 else 0.0
    bits = math.log2(abs(q)) if q != 0 else 0.0
    return {"name": name, "value": x, "frac": frac, "code": q, "hex": to_hex32(q),
            "back": back, "rel_err": rel, "sig_bits": bits}
