"""Golden v1.1 (P1): tính chất của SPW / FF / SLEW. Ngẫu nhiên có seed, chạy cùng `make test`."""
import random

from fixed import FRAC16, q_mul, to_q
from pid_fixed import FLAG_SLW, PidExt, PidFixedCfg, PidFixedChannel

ONE = 1 << 16


def _cfg(rng):
    om = to_q(rng.uniform(50, 400))
    im = to_q(rng.uniform(10, 300))
    return PidFixedCfg(kp=to_q(rng.uniform(0, 3)), ki_ts=rng.randrange(0, 1 << 28), kd_a=rng.randrange(0, 1 << 31),
                       kd_b=to_q(rng.uniform(0, 2)), out_max=om, out_min=-om, i_max=im, i_min=-im)


def _run(ext, steps=400, seed=1, d_on_meas=True):
    rng = random.Random(seed)
    cfg = _cfg(rng)
    a = PidFixedChannel(cfg, d_on_meas=d_on_meas)                 # v1.0 behaviour
    b = PidFixedChannel(cfg, d_on_meas=d_on_meas, ext=ext)
    out = []
    for _ in range(steps):
        r, y = to_q(rng.uniform(-200, 200)), to_q(rng.uniform(-200, 200))
        if ext.ff_en:
            b.ext.ff = to_q(rng.uniform(-50, 50))
        ua, ta = a.step(r, y)
        ub, tb = b.step(r, y)
        tb["_ff"] = b.ext.ff
        out.append((r, y, ua, ta, ub, tb))
    return cfg, out


def test_all_off_is_v10():
    for seed in range(5):
        for d in (True, False):
            _, out = _run(PidExt(), seed=seed, d_on_meas=d)
            for _, _, ua, ta, ub, tb in out:
                assert ua == ub and ta["flags"] == tb["flags"] and ta["I_new"] == tb["I_new"]


def test_spw_beta_one_is_v10():
    _, out = _run(PidExt(spw_en=True, beta=ONE), seed=3)
    for _, _, ua, ta, ub, tb in out:
        assert ua == ub and ta["P"] == tb["P"]


def test_spw_only_changes_p_input():
    cfg, out = _run(PidExt(spw_en=True, beta=ONE // 2), seed=4)
    for r, y, _, ta, _, tb in out:
        assert tb["rw"] == q_mul(ONE // 2, r, FRAC16)[0]
        assert tb["e"] == ta["e"] and tb["t_i"] == ta["t_i"]           # I path uses e, not e_p
        assert tb["P"] == q_mul(cfg.kp, tb["e_p"], FRAC16)[0]


def test_ff_adds_before_clamp_and_aw():
    cfg, out = _run(PidExt(ff_en=True), seed=5)
    for _, _, _, _, ub, tb in out:
        assert tb["pdf"] == max(-(1 << 31), min((1 << 31) - 1, tb["pd"] + tb["_ff"]))
        assert tb["u_sum"] == max(-(1 << 31), min((1 << 31) - 1, tb["pdf"] + tb["I_new"]))
        assert cfg.out_min <= ub <= cfg.out_max


def test_slew_bounds_and_first_step():
    R = to_q(3.0)
    cfg, out = _run(PidExt(slew_en=True, slew_r=R), seed=6)
    prev = None
    hit = 0
    for k, (_, _, _, _, ub, tb) in enumerate(out):
        assert cfg.out_min <= ub <= cfg.out_max
        if k == 0:
            assert ub == tb["u_c"] and tb["s_lo"] is None               # FIRST: not limited
        else:
            assert abs(ub - prev) <= R
            assert (ub != tb["u_c"]) == bool(tb["flags"] & FLAG_SLW)
            hit += ub != tb["u_c"]
        prev = ub
    assert hit > 0                                                     # random inputs must exercise the limiter


def test_slew_negative_r_is_cfg_err():
    assert PidExt(slew_en=True, slew_r=-1).cfg_err()
    assert not PidExt(slew_en=False, slew_r=-1).cfg_err()
