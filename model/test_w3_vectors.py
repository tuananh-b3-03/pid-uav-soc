"""Chốt chặn hồi quy cho vector Tuần 3: nếu ai đó sửa Golden Model mà quên sinh lại
tb/vectors/, test này fail. Không cần gcc, chạy cùng `make test`."""
from pathlib import Path

import pytest

from fixed import from_hex32
from pid_fixed import PidExt, PidFixedCfg, PidFixedChannel, VERSION

VEC = Path(__file__).resolve().parents[1] / "tb" / "vectors"
CFG_W, IN_W, EXP_W = 10, 2, 5
COMPAT = {"1.0": {"1.0"}, "1.1": {"1.0", "1.1"}}


def _words(name):
    return [from_hex32(x) for x in (VEC / name).read_text(encoding="utf-8").split()]


@pytest.mark.skipif(not (VEC / "vec_exp.hex").exists(), reason="chưa chạy gen_vectors.py")
def test_vectors_replay_matches_golden():
    cfg, inp, exp = _words("vec_cfg.hex"), _words("vec_in.hex"), _words("vec_exp.hex")
    n = len(cfg) // CFG_W
    assert len(inp) == n * IN_W and len(exp) == n * EXP_W and n >= 10000
    meta = dict(l.split()[:2] for l in (VEC / "vec_meta.txt").read_text(encoding="utf-8").splitlines()
                if not l.startswith("section"))
    # v1.1 = v1.0 khi mọi tính năng mở rộng tắt (PidExt mặc định): vector v1.0 vẫn phải khớp bit
    assert meta["golden_version"] in COMPAT[VERSION], "vector sinh bởi phiên bản Golden không tương thích"
    ch = PidFixedChannel(PidFixedCfg(0, 0, 0, 0, 1, 0, 1, 0))
    for k in range(n):
        c, (r, y), e = cfg[k * CFG_W:(k + 1) * CFG_W], inp[k * IN_W:(k + 1) * IN_W], \
            exp[k * EXP_W:(k + 1) * EXP_W]
        ch.cfg = PidFixedCfg(kp=c[1], ki_ts=c[2], kd_a=c[3], kd_b=c[4], out_max=c[5],
                             out_min=c[6], i_max=c[7], i_min=c[8])
        ch.aw_en, ch.d_on_meas = bool(c[0] & 2), bool(c[0] & 4)
        if c[0] & 1:
            ch.reset(0)
        if c[0] & 8:
            ch.I = c[9]
        u, tr = ch.step(r, y)
        assert [u, ch.I, ch.D, tr["P"], tr["flags"]] == e, f"bước {k}"


def test_closed_loop_csv_matches_golden():
    """Golden v1.0 vẫn tái tạo cột u của vòng kín Tuần 2 (không đổi hành vi so với v0.9)."""
    import csv
    from gen_vectors import nominal_cfg
    ch = {}
    root = Path(__file__).resolve().parents[1]
    for row in csv.DictReader(open(root / "results" / "w2_closed_loop_fixed.csv", newline="", encoding="utf-8")):
        a = row["axis"]
        if row["k"] == "0":
            ch[a] = PidFixedChannel(nominal_cfg(a))
        u, _ = ch[a].step(from_hex32(row["r"]), from_hex32(row["y"]))
        assert u == from_hex32(row["u"]), (a, row["k"])


@pytest.mark.skipif(not (VEC / "vecx_exp.hex").exists(), reason="chưa chạy gen_vectors.py")
def test_vecx_replay_matches_golden():
    cfg, inp, exp = _words("vecx_cfg.hex"), _words("vecx_in.hex"), _words("vecx_exp.hex")
    CFGX_W, INX_W, EXPX_W = 14, 2, 6
    n = len(cfg) // CFGX_W
    assert len(inp) == n * INX_W and len(exp) == n * EXPX_W and n >= 8000
    meta = dict(l.split()[:2] for l in (VEC / "vecx_meta.txt").read_text(encoding="utf-8").splitlines()
                if not l.startswith("section"))
    assert meta["golden_version"] == "1.1"
    ch = PidFixedChannel(PidFixedCfg(0, 0, 0, 0, 1, 0, 1, 0))
    for k in range(n):
        c = cfg[k * CFGX_W:(k + 1) * CFGX_W]
        r, y = inp[k * INX_W:(k + 1) * INX_W]
        e = exp[k * EXPX_W:(k + 1) * EXPX_W]
        ch.cfg = PidFixedCfg(kp=c[1], ki_ts=c[2], kd_a=c[3], kd_b=c[4], out_max=c[5],
                             out_min=c[6], i_max=c[7], i_min=c[8])
        ch.aw_en = bool(c[0] & 2)
        ch.d_on_meas = bool(c[0] & 4)
        ch.ext = PidExt(spw_en=bool(c[0] & 16), ff_en=bool(c[0] & 32), slew_en=bool(c[0] & 64),
                        beta=c[10], slew_r=c[11], ff=c[12])
        if c[0] & 1:
            ch.reset(0)
        if c[0] & 8:
            ch.I = c[9]
        if c[0] & 128:
            ch.u_prev = c[13]
        u, tr = ch.step(r, y)
        assert [u, ch.I, ch.D, tr["P"], tr["flags"], ch.u_prev] == e, f"bước {k}"

