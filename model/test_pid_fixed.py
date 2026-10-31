"""pytest cho Golden Model pid_fixed.py — chạy: python -m pytest model -q

Nhóm test:
  1. Quy ước số học mà RTL sẽ hiện thực (bit rule overflow, >> = >>>).
  2. Tuân thủ đặc tả: mọi giá trị trong trace tính lại được đúng thứ tự a–d.
  3. Cơ chế: FIRST, anti-windup hai chiều, clamp I, bão hòa u, tràn P, CFG_ERR, D_SRC.
  4. Tích hợp với Tuần 1: vòng kín analyze.py trùng bit với run_w1_step.simulate; fixed bám float.
"""
import random

import numpy as np
import pytest

import analyze
import run_w1_step as w1
from fixed import (FRAC16, FRAC31, INT32_MAX, INT32_MIN, clamp, from_q, q_add, q_mul,
                   q_sub, to_q)
from pid_fixed import (FLAG_AWF, FLAG_OVF, FLAG_SAT, TRACE_KEYS, PidFixed, PidFixedCfg,
                       PidFixedChannel)
from pid_float import PidFloat, PidGains

ONE = 1 << 16
G_ROLL = w1.GAINS["roll"]


def cfg(**kw) -> PidFixedCfg:
    base = dict(kp=ONE, ki_ts=0, kd_a=0, kd_b=0, out_max=to_q(500.0), out_min=to_q(-500.0),
                i_max=to_q(250.0), i_min=to_q(-250.0))
    base.update(kw)
    return PidFixedCfg(**base)


# ------------------------------------------------------------------ 1. quy ước cho RTL
def _word(x: int, bits: int) -> int:
    return x & ((1 << bits) - 1)


def _ashr_bits(x: int, n: int, bits: int) -> int:
    """Arithmetic shift phải mô phỏng trên word two's complement — đúng như >>> của Verilog."""
    w = _word(x, bits)
    sign = w >> (bits - 1)
    for _ in range(n):
        w = (w >> 1) | (sign << (bits - 1))
    return w - (1 << bits) if sign else w


def test_python_shift_equals_verilog_ashr():
    rng = random.Random(7)
    vals = [-1, -2, -3, -(1 << 15), -(1 << 15) - 1, INT32_MIN, -(1 << 62)]
    vals += [rng.randint(-(1 << 62), 1 << 62) for _ in range(2000)]
    for x in vals:
        for n in (1, 15, 16, 31):
            assert x >> n == _ashr_bits(x, n, 64)


def _ovf_bit_rule(a: int, b: int, sh: int) -> bool:
    """Luật phát hiện tràn RTL dùng: các bit [63 : 31+sh] của (P64 + 2^(sh-1)) phải đồng nhất.

    sh = 16 -> bit [63:47]; sh = 31 -> bit [63:62] (kế hoạch, mục Quy ước).
    """
    s = _word(a * b + (1 << (sh - 1)), 64)
    top = s >> (31 + sh)
    return top not in (0, (1 << (33 - sh)) - 1)


@pytest.mark.parametrize("sh", [FRAC16, FRAC31])
def test_overflow_bit_rule_matches_q_mul(sh):
    rng = random.Random(sh)
    corners = [0, 1, -1, ONE, -ONE, INT32_MAX, INT32_MIN, INT32_MIN + 1, 1 << 30, -(1 << 30),
               (1 << 31) - (1 << 15), 181 << 16, 182 << 16]
    pairs = [(a, b) for a in corners for b in corners]
    pairs += [(rng.randint(INT32_MIN, INT32_MAX), rng.randint(INT32_MIN, INT32_MAX)) for _ in range(20000)]
    pairs += [(rng.randint(-(1 << 20), 1 << 20), rng.randint(-(1 << 26), 1 << 26)) for _ in range(20000)]
    for a, b in pairs:
        assert q_mul(a, b, sh)[1] == _ovf_bit_rule(a, b, sh), (hex(a), hex(b), sh)


# ------------------------------------------------------------------ 2. tuân thủ đặc tả
def _reference_step(c: PidFixedCfg, st: dict, r: int, y: int, d_on_meas=True, aw_en=True) -> dict:
    """Viết lại đặc tả a–d độc lập với pid_fixed.py, từng dòng một."""
    e = q_sub(r, y)[0]
    if st["first"]:
        dy = 0
    elif d_on_meas:
        dy = q_sub(y, st["y_prev"])[0]
    else:
        dy = q_sub(st["e_prev"], e)[0]
    P = q_mul(c.kp, e, 16)[0]
    t_i = q_mul(c.ki_ts, e, c.ki_frac)[0]
    t_da = q_mul(c.kd_a, st["D"], c.ad_frac)[0]
    t_db = q_mul(c.kd_b, dy, 16)[0]
    D = q_sub(t_da, t_db)[0]
    I_c = q_add(st["I"], t_i)[0]
    pd = q_add(P, D)[0]
    v = q_add(pd, I_c)[0]
    frz = aw_en and ((v > c.out_max and e > 0) or (v < c.out_min and e < 0))
    I_new = st["I"] if frz else clamp(I_c, c.i_min, c.i_max)
    u = clamp(q_add(pd, I_new)[0], c.out_min, c.out_max)
    st.update(I=I_new, D=D, y_prev=y, e_prev=e, first=False)
    return dict(e=e, dy=dy, P=P, t_i=t_i, t_da=t_da, t_db=t_db, D=D, I_c=I_c, pd=pd, v=v,
                I_new=I_new, u=u)


@pytest.mark.parametrize("d_on_meas", [True, False])
def test_trace_matches_independent_spec(d_on_meas):
    rng = random.Random(42)
    c = PidFixedCfg.from_gains(PidGains(kp=8.8, ki=17.6, kd=0.13, tf=0.008), 1e-3)
    ch = PidFixedChannel(c, d_on_meas=d_on_meas)
    st = dict(I=0, D=0, y_prev=0, e_prev=0, first=True)
    for k in range(5000):
        # 5 % mẫu cực trị để ép tràn và bão hòa
        if rng.random() < 0.05:
            r, y = rng.choice([INT32_MIN, INT32_MAX, 0]), rng.choice([INT32_MIN, INT32_MAX, 0])
        else:
            r, y = to_q(rng.uniform(-300, 300)), to_q(rng.uniform(-300, 300))
        _, tr = ch.step(r, y)
        ref = _reference_step(c, st, r, y, d_on_meas)
        assert {k_: tr[k_] for k_ in TRACE_KEYS} == ref, k


def test_trace_values_always_int32():
    rng = random.Random(3)
    c = cfg(kp=to_q(30.0), ki_ts=to_q(0.09, 31), kd_a=to_q(0.95, 31), kd_b=to_q(60.0))
    ch = PidFixedChannel(c)
    for _ in range(5000):
        _, tr = ch.step(rng.randint(INT32_MIN, INT32_MAX), rng.randint(INT32_MIN, INT32_MAX))
        for k in TRACE_KEYS:
            assert INT32_MIN <= tr[k] <= INT32_MAX


def test_hand_computed_step():
    """Một bước tính tay: Kp = 2, Ki' = 0.25, a_d = 0.5, b_d = 4; r = 10, y = 4 sau y_prev = 3."""
    c = cfg(kp=to_q(2.0), ki_ts=to_q(0.25, 31), kd_a=to_q(0.5, 31), kd_b=to_q(4.0))
    ch = PidFixedChannel(c)
    ch.step(to_q(10.0), to_q(3.0))                   # FIRST: dy = 0, D = 0; I = 0.25·7 = 1.75
    _, tr = ch.step(to_q(10.0), to_q(4.0))
    assert tr["e"] == to_q(6.0)
    assert tr["dy"] == to_q(1.0)
    assert tr["P"] == to_q(12.0)
    assert tr["t_i"] == to_q(1.5)
    assert tr["D"] == to_q(-4.0)                     # 0.5·0 − 4·1
    assert tr["I_new"] == to_q(1.75 + 1.5)
    assert tr["u"] == to_q(12.0 - 4.0 + 3.25)
    assert tr["flags"] == 0


# ------------------------------------------------------------------ 3. cơ chế
def test_first_run_has_no_derivative_kick():
    c = PidFixedCfg.from_gains(G_ROLL, 1e-3)
    ch = PidFixedChannel(c)
    _, tr = ch.step(0, to_q(100.0))
    assert tr["first"] and tr["dy"] == 0 and tr["D"] == 0
    _, tr = ch.step(0, to_q(100.0))
    assert not tr["first"] and tr["dy"] == 0


def test_soft_reset_and_bumpless_preset():
    ch = PidFixedChannel(PidFixedCfg.from_gains(G_ROLL, 1e-3))
    for _ in range(20):
        ch.step(to_q(50.0), 0)
    ch.reset(i0=to_q(42.0))
    assert (ch.I, ch.D, ch.first) == (to_q(42.0), 0, True)
    _, tr = ch.step(0, 0)                            # e = 0: u = I preset
    assert tr["u"] == to_q(42.0)


@pytest.mark.parametrize("sign", [1, -1])
def test_anti_windup_freezes_both_directions(sign):
    c = cfg(kp=to_q(20.0), ki_ts=to_q(0.05, 31))
    ch = PidFixedChannel(c)
    ch.step(0, 0)
    _, tr = ch.step(to_q(sign * 100.0), 0)           # P = ±2000 >> U_max
    assert tr["flags"] & FLAG_AWF and tr["flags"] & FLAG_SAT
    assert tr["I_new"] == 0                          # giữ I[n-1]
    assert tr["u"] == (c.out_max if sign > 0 else c.out_min)
    ch_off = PidFixedChannel(c, aw_en=False)
    ch_off.step(0, 0)
    _, tr = ch_off.step(to_q(sign * 100.0), 0)
    assert tr["I_new"] == to_q(sign * 5.0) and not tr["flags"] & FLAG_AWF


def test_no_freeze_when_error_drives_out_of_saturation():
    """v > U_max nhưng e < 0: tích phân phải được chạy (đang kéo u về)."""
    c = cfg(kp=to_q(1.0), ki_ts=to_q(0.5, 31), kd_a=to_q(0.99, 31))
    ch = PidFixedChannel(c, I=to_q(240.0))
    ch.first = False
    ch.D = to_q(400.0)                               # a_d·D ≈ 396 đẩy v > U_max
    _, tr = ch.step(to_q(-1.0), 0)                   # e = −1
    assert tr["v"] > c.out_max and tr["e"] < 0
    assert not tr["flags"] & FLAG_AWF
    assert tr["I_new"] == to_q(240.0 - 0.5)


def test_integrator_clamped_to_limits():
    c = cfg(kp=0, ki_ts=to_q(0.5, 31), i_max=to_q(10.0), i_min=to_q(-10.0))
    ch = PidFixedChannel(c)
    for _ in range(100):
        _, tr = ch.step(to_q(3.0), 0)
    assert tr["I_new"] == to_q(10.0)
    for _ in range(100):
        _, tr = ch.step(to_q(-3.0), 0)
    assert tr["I_new"] == to_q(-10.0)


def test_multiplier_overflow_saturates_and_flags():
    """0x8000_0000 × 0x8000_0000 qua đường Kp·e: kẹp dương, OVF, u = U_max."""
    c = cfg(kp=INT32_MIN)
    ch = PidFixedChannel(c)
    _, tr = ch.step(INT32_MIN, 0)                    # e = −32768
    assert tr["P"] == INT32_MAX
    assert tr["flags"] & FLAG_OVF and tr["ovf_ops"]
    assert tr["u"] == c.out_max


def test_p_overflow_is_transparent_when_u_saturates():
    """Ca xấu nhất của range analysis: Kp·|e| > 32768. u vẫn đúng chiều (bằng float) vì
    32768 − |D| − |I_max| > U_max."""
    g = PidGains(kp=29.91, ki=93.6, kd=0.598, tf=0.008)
    fx, fl = PidFixed(g, 1e-3), PidFloat(g, 1e-3)
    for r, y in [(2000.0, -2000.0)] * 5 + [(-2000.0, 2000.0)] * 5:
        uf, tr = fx.step(r, y)
        ul, _ = fl.step(r, y)
        assert tr["ovf"]
        assert uf == ul


def test_cfg_err_and_q31_range_checks():
    with pytest.raises(ValueError):
        PidFixedChannel(cfg(out_min=to_q(1.0), out_max=to_q(-1.0)))
    with pytest.raises(ValueError):
        PidFixedCfg.from_gains(PidGains(kp=1, ki=1500.0, kd=0, tf=0.008), 1e-3)  # Ki·Ts = 1.5


def test_register_values_for_nominal_roll():
    """Giá trị firmware sẽ ghi — khóa lại để C reference (Tuần 3) so được."""
    regs = PidFixedCfg.from_gains(G_ROLL, 1e-3).regs()
    assert regs["KP"] == "00053333"
    assert regs["KI_TS"] == "0154c986"
    assert regs["KD_A"] == "71c71c72"
    assert regs["KD_B"] == "0008aaab"
    assert regs["OUT_MAX"] == "01f40000" and regs["OUT_MIN"] == "fe0c0000"


# ------------------------------------------------------------------ 4. tích hợp với Tuần 1
def test_analyze_loop_reproduces_week1_simulate_bit_exact():
    for axis in w1.GAINS:
        a = w1.simulate(axis, noise=True)
        b = analyze.closed_loop(axis, analyze.float_ctrl(axis, w1.TS), noise=True)
        for k in ("t", "r", "y", "w", "u", "P", "I", "D"):
            assert np.array_equal(a[k], b[k]), (axis, k)


def test_replay_error_is_tiny_and_bounded():
    """Cùng chuỗi (r, y): sai số chỉ còn lượng tử hóa số học, < 0.01 PWM với gain danh định."""
    for axis in w1.GAINS:
        sf = w1.simulate(axis, noise=True)
        ur = analyze.replay(PidFixed(w1.GAINS[axis], w1.TS), sf)
        assert np.abs(ur - sf["u"]).max() < 1e-2, axis


@pytest.mark.parametrize("axis", list(w1.GAINS))
def test_week2_done_criterion_rms_du(axis):
    """Tiêu chí xong Tuần 2: RMS(u_fixed − u_float) < 1 PWM trong kịch bản Tuần 1, không tràn."""
    sf = analyze.closed_loop(axis, analyze.float_ctrl(axis, w1.TS), noise=True)
    sx = analyze.closed_loop(axis, analyze.fixed_ctrl(axis, w1.TS), noise=True)
    assert np.sqrt(np.mean((sx["u"] - sf["u"]) ** 2)) < analyze.CRIT_RMS_DU
    assert not sx["ovf"].any()
    m = w1.step_metrics(sx, w1.STEP_DPS[axis])
    assert all(m[k] <= v for k, v in w1.TARGET[axis].items())   # fixed vẫn PASS chỉ tiêu Tuần 1


def test_fixed_float_identical_when_exact():
    """Hệ số và tín hiệu biểu diễn chính xác (bội của 2^-k) -> fixed phải trùng float."""
    g = PidGains(kp=2.0, ki=250.0, kd=0.0, tf=0.001)            # Ki·Ts = 0.25, a_d = 0.5
    fx, fl = PidFixed(g, 1e-3), PidFloat(g, 1e-3)
    for r, y in [(10.0, 3.0), (10.0, 4.0), (8.0, 6.5), (-4.25, 1.0)]:
        assert fx.step(r, y)[0] == fl.step(r, y)[0]
    assert from_q(to_q(0.25, 31), 31) == 0.25
