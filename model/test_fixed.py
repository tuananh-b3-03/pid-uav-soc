"""pytest cho fixed.py — chạy: python -m pytest model -q

Các ca biên ở đây chính là directed vector cho tb_q_mul.v / tb_sat_add.v ở Tuần 5.
"""
import random

import pytest

from fixed import (INT32_MAX, INT32_MIN, clamp, from_hex32, from_q, q_add, q_mul,
                   q_sub, sat32, to_hex32, to_q)

ONE = 1 << 16


def test_to_q_basic():
    assert to_q(1.0) == ONE
    assert to_q(-1.0) == -ONE
    assert to_q(0.5) == 1 << 15
    assert to_q(2 ** -16) == 1


def test_to_q_tie_rounds_up_not_bankers():
    # 0.5 LSB và 2.5 LSB: banker's rounding sẽ ra 0 và 2; round-half-up ra 1 và 3
    assert to_q(0.5 * 2 ** -16) == 1
    assert to_q(2.5 * 2 ** -16) == 3
    assert to_q(-0.5 * 2 ** -16) == 0      # floor(-0.5 + 0.5) = 0
    assert to_q(-1.5 * 2 ** -16) == -1


def test_to_q_saturates():
    assert to_q(1e9) == INT32_MAX
    assert to_q(-1e9) == INT32_MIN


def test_mul_identity_and_sign():
    for x in (0, 1, -1, 12345, -98765, INT32_MAX, INT32_MIN + 1):
        assert q_mul(x, ONE) == (x, False)
    assert q_mul(-ONE, -ONE) == (ONE, False)
    assert q_mul(to_q(1.5), to_q(-2.0)) == (to_q(-3.0), False)


def test_mul_overflow_corners():
    # 0x8000_0000 x 0x8000_0000 = (+2^62) -> tràn dương
    assert q_mul(INT32_MIN, INT32_MIN) == (INT32_MAX, True)
    assert q_mul(INT32_MAX, INT32_MAX) == (INT32_MAX, True)
    assert q_mul(INT32_MAX, INT32_MIN) == (INT32_MIN, True)
    # sát biên: 181.0^2 = 32761 vừa đủ, 182.0^2 = 33124 tràn
    assert q_mul(to_q(181.0), to_q(181.0)) == (to_q(32761.0), False)
    assert q_mul(to_q(182.0), to_q(182.0))[1] is True


def test_mul_rounding_tie_positive_and_negative():
    # tích có 16 bit thấp đúng bằng 0x8000 (tie)
    a, b = 3, 1 << 15          # 3 * 2^15 = 98304 = 0x18000 -> 1.5 LSB -> làm tròn lên 2
    assert q_mul(a, b) == (2, False)
    assert q_mul(-a, b) == (-1, False)   # -1.5 LSB -> floor(-1.5 + 0.5) = -1


def test_mul_sh31():
    ki_ts = to_q(0.002, 31)
    e = to_q(100.0)
    y, ov = q_mul(ki_ts, e, 31)
    assert not ov
    assert abs(from_q(y) - 0.2) < 2 ** -16
    # a_d gần 1 nhân giá trị lớn
    assert q_mul(to_q(0.999, 31), to_q(30000.0), 31)[1] is False


def test_mul_matches_float_random():
    rng = random.Random(1)
    for _ in range(20000):
        a = rng.randint(-(1 << 24), 1 << 24)
        b = rng.randint(-(1 << 24), 1 << 24)
        y, ov = q_mul(a, b)
        exact = a * b / 2 ** 32
        if not ov:
            assert abs(from_q(y) - exact) <= 0.5 * 2 ** -16 + 1e-12


def test_add_sub_saturation():
    assert q_add(INT32_MAX, 1) == (INT32_MAX, True)
    assert q_add(INT32_MIN, -1) == (INT32_MIN, True)
    assert q_sub(INT32_MIN, 1) == (INT32_MIN, True)
    assert q_sub(0, INT32_MIN) == (INT32_MAX, True)   # -(-2^31) không biểu diễn được
    assert q_add(5, -7) == (-2, False)


def test_clamp():
    assert clamp(10, -5, 5) == 5
    assert clamp(-10, -5, 5) == -5
    assert clamp(3, -5, 5) == 3


def test_hex_roundtrip():
    for x in (0, 1, -1, INT32_MAX, INT32_MIN, 0x12345678, -0x12345678):
        assert from_hex32(to_hex32(x)) == x
    assert to_hex32(-1) == "ffffffff"
    assert to_hex32(INT32_MIN) == "80000000"


@pytest.mark.parametrize("x", [INT32_MIN - 5, INT32_MAX + 5, 0])
def test_sat32(x):
    assert INT32_MIN <= sat32(x) <= INT32_MAX
