"""pytest cho mô hình kiến trúc Tuần 4 (model/pid_arch.py) và register map (model/regmap.py).

Các ca ngữ nghĩa MMIO ở đây là kịch bản cho tb_pid_mmio.v (vplan F6) ở Tuần 6.
"""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pid_arch as PA  # noqa: E402
import regmap as RM  # noqa: E402
from fixed import to_q  # noqa: E402
from pid_fixed import PidFixedCfg, PidFixedChannel  # noqa: E402

DATA = None


def data():
    global DATA
    if DATA is None:
        DATA = PA.load_vectors()
    return DATA


CTRL, STATUS = RM.GL_REG["CTRL"], RM.GL_REG["STATUS"]
SF = RM.STATUS_F


def cfg_nominal(eng: PA.PidEngine, k: int, out=500.0, imax=250.0) -> PidFixedCfg:
    c = PidFixedCfg(kp=to_q(5.2), ki_ts=to_q(0.0104, 31), kd_a=to_q(8 / 9, 31), kd_b=to_q(8.6667),
                    out_max=to_q(out), out_min=to_q(-out), i_max=to_q(imax), i_min=to_q(-imax))
    for nm, attr in zip(PA.CFG_NAMES, ("kp", "ki_ts", "kd_a", "kd_b", "out_max", "out_min", "i_max", "i_min")):
        eng.write(RM.addr(nm, k), getattr(c, attr))
    return c


def start(eng, en=0b111, rst=False):
    eng.write(CTRL, PA.ctrl_word(en, {}, {}, start=True, rst=rst))
    return eng.wait_done()


# ---------------------------------------------------------------- register map
def test_regmap_consistent():
    RM.check()
    assert RM.addr("E_PREV", 0) == 0x7C and RM.addr("E_PREV", 2) == 0xFC
    assert RM.CTRL.reset_value == 0x7770
    assert RM.STATUS.reset_value == 0x70


def test_reset_values_readback():
    e = PA.PidEngine()
    assert e.read(CTRL) == 0x7770
    assert e.read(STATUS) == 0x70
    assert e.read(RM.GL_REG["ID"]) == RM.ID_VALUE
    assert e.read(0x10) == 0                         # dự trữ
    assert all(e.read(RM.addr(r.name, k)) == 0 for k in range(3) for r in RM.CHANNEL)


# ---------------------------------------------------------------- lịch
def test_locked_schedule():
    sched = PA.schedule_rows(PA.CHOSEN)
    expected = [
        (0, "ALU", "e"),
        (0, "MUL", "rw"),
        (1, "ALU", "dy"),
        (1, "MUL", "t_da"),
        (2, "ALU", "e_p"),
        (2, "MUL", "t_db"),
        (3, "ALU", "s_lo"),
        (3, "MUL", "P"),
        (4, "ALU", "D"),
        (4, "MUL", "t_i"),
        (5, "ALU", "pd"),
        (6, "ALU", "I_c"),
        (7, "ALU", "pdf"),
        (8, "ALU", "v"),
        (9, "CMP", "frz"),
        (9, "ALU", "s_hi"),
        (10, "CMP", "I_new"),
        (11, "ALU", "u_sum"),
        (12, "CMP", "u_c"),
        (13, "CMP", "u"),
    ]
    actual = [(r["cycle"], r["unit"], r["op"]) for r in sched]
    assert set(actual) == set(expected) and len(actual) == len(expected)


@pytest.mark.parametrize("L", [1, 2, 3])
@pytest.mark.parametrize("overlap", [False, True])
def test_schedule_respects_deps_and_resources(L, overlap):
    a = PA.Arch("t", lat_mul=L, overlap=overlap)
    slots, n = PA.program(a, (0, 1, 2))
    at = {(s.ch, s.op): s.cycle for s in slots}
    assert len(at) == 3 * len(PA.OPS)
    for s in slots:
        for d in PA.OP[s.op].deps:
            assert at[(s.ch, d)] + a.lat(PA.OP[d].unit) <= s.cycle
    for c in range(n):
        for u in ("MUL", "ALU", "CMP"):
            assert sum(1 for s in slots if s.cycle == c and PA.OP[s.op].unit == u) <= a.count(u)


def test_req01_cycle_budget():
    _, n3 = PA.program(PA.CHOSEN, (0, 1, 2))
    _, n1 = PA.program(PA.CHOSEN, (0,))
    assert n1 == 14 and n3 == 42 <= 100
    assert PA.CHOSEN.n_mul == 1                      # REQ-03: một bộ nhân dùng chung


def test_executor_detects_schedule_hazard(monkeypatch):
    """Lịch lập cho bộ nhân 1 chu kỳ nhưng chạy trên bộ nhân 2 chu kỳ phải bị bắt."""
    fast = PA.Arch("L1", lat_mul=1)
    real = PA.program
    monkeypatch.setattr(PA, "program", lambda a, ch: real(fast, ch))
    e = PA.PidEngine(PA.Arch("L2", lat_mul=2))
    cfg_nominal(e, 0)
    e.write(RM.addr("SP", 0), to_q(10))
    with pytest.raises(PA.HazardError):
        start(e, 0b001)


# ---------------------------------------------------------------- khớp bit với vector Tuần 3
def test_closed_loop_3ch_bit_exact_and_cycles():
    s = PA.run_closed_loop_3ch(data=data())
    assert (s.steps, s.mismatch, s.trace_mismatch) == (2400, 0, 0)
    assert s.cyc_min == s.cyc_max == 42


def test_closed_loop_3ch_overlap_variant_bit_exact():
    s = PA.run_closed_loop_3ch(PA.Arch("B", overlap=True), data=data())
    assert s.mismatch == 0 and s.trace_mismatch == 0 and s.cyc_max < 42


@pytest.mark.parametrize("k", [0, 1, 2])
def test_all_vectors_each_channel(k):
    s = PA.run_single_channel(k, data=data())
    assert s.steps == 12571 and s.mismatch == 0 and s.trace_mismatch == 0, s.first_bad
    assert s.cyc_max == 14


@pytest.mark.parametrize("L", [1, 3])
def test_bit_exact_independent_of_multiplier_latency(L):
    s = PA.run_single_channel(0, PA.Arch("L", lat_mul=L), limit=3000, data=data())
    assert s.mismatch == 0 and s.trace_mismatch == 0


# ---------------------------------------------------------------- ngữ nghĩa MMIO (F6)
def test_write_while_busy_is_dropped_and_sets_werr():
    e = PA.PidEngine()
    cfg_nominal(e, 0)
    e.write(RM.addr("SP", 0), to_q(10))
    e.write(CTRL, PA.ctrl_word(0b111, {}, {}, start=True))
    assert e.busy
    e.write(RM.addr("SP", 0), to_q(99))              # bị bỏ
    e.write(CTRL, PA.ctrl_word(0b111, {}, {}, start=True))
    e.wait_done()
    assert e.read(RM.addr("SP", 0)) == to_q(10)
    st = e.read(STATUS)
    assert st & SF["WERR"].mask and st & SF["DONE"].mask
    e.write(STATUS, SF["WERR"].mask | SF["DONE"].mask)   # W1C
    assert e.read(STATUS) & (SF["WERR"].mask | SF["DONE"].mask) == 0


def test_cfg_err_refuses_start_and_keeps_state():
    e = PA.PidEngine()
    cfg_nominal(e, 0)
    cfg_nominal(e, 1)
    e.write(RM.addr("I_MIN", 1), to_q(300))          # I_MIN > I_MAX ở kênh 1
    st = e.read(STATUS)
    assert st >> SF["CFG_ERR"].lsb & 0b111 == 0b010
    e.write(RM.addr("SP", 0), to_q(10))
    polls = start(e, 0b011)
    st = e.read(STATUS)
    assert polls == 1 and st & SF["START_ERR"].mask and not st & SF["BUSY"].mask
    assert e.read(RM.addr("OUT", 0)) == 0 and e.read(RM.GL_REG["CYCLE_LAST"]) == 0
    assert st >> SF["FIRST"].lsb & 1                 # kênh 0 không được tính
    start(e, 0b001)                                  # chỉ bật kênh 0 → chạy bình thường
    assert e.read(RM.addr("OUT", 0)) != 0 and e.read(RM.GL_REG["CYCLE_LAST"]) == 14


def test_ch_en_subset_and_cycle_last():
    e = PA.PidEngine()
    for k in range(3):
        cfg_nominal(e, k)
        e.write(RM.addr("SP", k), to_q(20))
    start(e, 0b101)
    assert e.read(RM.GL_REG["CYCLE_LAST"]) == 28
    assert e.read(RM.addr("OUT", 1)) == 0 and e.read(STATUS) >> SF["FIRST"].lsb & 0b111 == 0b010
    start(e, 0b000)                                  # không kênh nào: DONE ngay, 0 chu kỳ
    assert e.read(RM.GL_REG["CYCLE_LAST"]) == 0


def test_soft_rst_start_same_write_and_preset_match_golden():
    e = PA.PidEngine()
    c = cfg_nominal(e, 2)
    g = PidFixedChannel(c)
    seq = [(to_q(50), to_q(0)), (to_q(50), to_q(3)), (to_q(50), to_q(9))]
    for r, y in seq:
        e.write(RM.addr("SP", 2), r)
        e.write(RM.addr("MEAS", 2), y)
        start(e, 0b100)
        assert e.read(RM.addr("OUT", 2)) & 0xFFFFFFFF == g.step(r, y)[0] & 0xFFFFFFFF
    # SOFT_RST + START trong cùng một lần ghi = reset rồi tính
    g.reset()
    start(e, 0b100, rst=True)
    u, _ = g.step(*seq[-1])
    assert PA.s32(e.read(RM.addr("OUT", 2))) == u
    d_before = e.read(RM.addr("D_STATE", 2))
    # preset I: chỉ đổi I, không xóa D hay FIRST
    e.write(RM.addr("I_STATE", 2), to_q(42.5))
    assert e.read(RM.addr("I_STATE", 2)) == to_q(42.5) and e.read(RM.addr("D_STATE", 2)) == d_before
    assert not e.read(STATUS) >> (SF["FIRST"].lsb + 2) & 1
    g.I = to_q(42.5)
    start(e, 0b100)
    assert PA.s32(e.read(RM.addr("OUT", 2))) == g.step(*seq[-1])[0]


def test_byte_strobes():
    e = PA.PidEngine()
    e.write(RM.addr("KP", 0), 0x11223344)
    e.write(RM.addr("KP", 0), 0xAABBCCDD, wstrb=0b0100)
    assert e.read(RM.addr("KP", 0)) == 0x11BB3344
    e.write(CTRL, RM.CTRL_F["START"].mask, wstrb=0b0010)   # chỉ ghi byte 1: không START,
    assert not e.busy and e.read(CTRL) == 0x0070             # AW_EN, D_SRC (byte 1) nhận 0


def test_ro_registers_ignore_writes():
    e = PA.PidEngine()
    for nm in ("OUT", "D_STATE", "Y_PREV", "P_DBG", "E_PREV"):
        e.write(RM.addr(nm, 1), 0x1234)
        assert e.read(RM.addr(nm, 1)) == 0
    e.write(RM.GL_REG["ID"], 0)
    assert e.read(RM.GL_REG["ID"]) == RM.ID_VALUE


def test_read_is_registered_done_seen_one_read_later():
    """Lần đọc STATUS ở chu kỳ BUSY cuối thấy DONE = 0 (giá trị trước cạnh), lần đọc kế tiếp thấy 1."""
    e = PA.PidEngine()
    cfg_nominal(e, 0)
    e.write(CTRL, PA.ctrl_word(0b001, {}, {}, start=True))
    seen = [e.read(STATUS) & SF["DONE"].mask for _ in range(15)]
    assert seen[:14] == [0] * 14 and seen[14]


# ---------------------------------------------------------------- v1.1 MMIO & vecx
def test_bank1_read_write_and_reset():
    e = PA.PidEngine()
    e.write(RM.GL_REG["EXT_CTRL"], 1)  # BANK = 1
    for k in range(3):
        assert e.read(RM.ch_base(k) + RM.CHX_REG["BETA"]) == 0x0001_0000
        assert e.read(RM.ch_base(k) + RM.CHX_REG["SLEW_R"]) == 0
        assert e.read(RM.ch_base(k) + RM.CHX_REG["U_PREV"]) == 0
        for w in range(3, 16):
            assert e.read(RM.ch_base(k) + 4 * w) == 0
    e.write(RM.ch_base(0) + RM.CHX_REG["BETA"], 0x0002_0000)
    assert e.read(RM.ch_base(0) + RM.CHX_REG["BETA"]) == 0x0002_0000
    e.write(RM.ch_base(0) + RM.CHX_REG["SLEW_R"], 0x0000_1000)
    assert e.read(RM.ch_base(0) + RM.CHX_REG["SLEW_R"]) == 0x0000_1000
    e.write(RM.ch_base(0) + RM.CHX_REG["U_PREV"], 0x0005_0000)
    assert e.read(RM.ch_base(0) + RM.CHX_REG["U_PREV"]) == 0x0005_0000
    e.write(RM.GL_REG["EXT_CTRL"], 0)  # switch back to bank 0
    assert e.read(RM.addr("KP", 0)) == 0


def test_reserved_global_registers():
    e = PA.PidEngine()
    for off in (0x10, 0x14, 0x18, 0x1C, 0x34, 0x38, 0x3C):
        assert e.read(off) == 0
        e.write(off, 0xDEADBEEF)
        assert e.read(off) == 0
    assert not (e.read(STATUS) & SF["WERR"].mask)


def test_shadow_en_and_commit():
    # twin engines: b never touches KP; a writes KP through the shadow. Same OUT until a commits.
    a, b = PA.PidEngine(), PA.PidEngine()
    for e in (a, b):
        cfg_nominal(e, 0)
        e.write(RM.addr("SP", 0), to_q(10))
        start(e, 0b001)
    a.write(RM.GL_REG["EXT_CTRL"], 2)                     # SHADOW_EN = 1
    kp_old = b.read(RM.addr("KP", 0))
    a.write(RM.addr("KP", 0), to_q(20.0))
    assert a.read(RM.addr("KP", 0)) == to_q(20.0)        # read returns the shadow
    for e in (a, b):
        start(e, 0b001)
    assert a.read(RM.addr("OUT", 0)) == b.read(RM.addr("OUT", 0))   # active KP unchanged
    assert kp_old != to_q(20.0)
    a.write(RM.GL_REG["EXT_CTRL"], 2 | 4)                 # COMMIT
    for e in (a, b):
        start(e, 0b001)
    assert a.read(RM.addr("OUT", 0)) != b.read(RM.addr("OUT", 0))   # new KP in effect


def test_commit_while_busy():
    e = PA.PidEngine()
    cfg_nominal(e, 0)
    e.write(RM.addr("SP", 0), to_q(10))
    e.write(RM.GL_REG["EXT_CTRL"], 2)  # SHADOW_EN = 1
    e.write(RM.addr("KP", 0), to_q(20.0))
    e.write(CTRL, PA.ctrl_word(0b001, {}, {}, start=True))
    assert e.busy
    # Ghi COMMIT trong lúc BUSY: không WERR, PEND = 1
    e.write(RM.GL_REG["EXT_CTRL"], 2 | 4)
    assert not (e.read(STATUS) & SF["WERR"].mask)
    assert bool(e.read(RM.GL_REG["EXT_STATUS"]) & (1 << 4))  # PEND = 1
    e.wait_done()
    # Sau DONE: PEND = 0, gain mới đã có hiệu lực
    assert not bool(e.read(RM.GL_REG["EXT_STATUS"]) & (1 << 4))
    e.write(CTRL, PA.ctrl_word(0b001, {}, {}, start=True))
    e.wait_done()
    assert e.read(RM.addr("OUT", 0)) != 0


def test_cfg_err_negative_slew_r():
    e = PA.PidEngine()
    cfg_nominal(e, 0)
    e.write(RM.GL_REG["EXT_CTRL"], 1)  # BANK = 1
    e.write(RM.ch_base(0) + RM.CHX_REG["SLEW_R"], -1)
    e.write(RM.GL_REG["EXT_CTRL"], 1 << 12)  # SLEW_EN[0] = 1, BANK = 0
    st = e.read(STATUS)
    assert st >> SF["CFG_ERR"].lsb & 1
    start(e, 0b001)
    st = e.read(STATUS)
    assert st & SF["START_ERR"].mask and not st & SF["BUSY"].mask
    assert e.read(RM.GL_REG["CYCLE_LAST"]) == 0


def test_soft_rst_clears_u_prev():
    e = PA.PidEngine()
    e.write(RM.GL_REG["EXT_CTRL"], 1)  # BANK = 1
    e.write(RM.ch_base(0) + RM.CHX_REG["U_PREV"], to_q(50.0))
    assert e.read(RM.ch_base(0) + RM.CHX_REG["U_PREV"]) == to_q(50.0)
    e.write(RM.GL_REG["EXT_CTRL"], 0)
    e.write(CTRL, PA.ctrl_word(0b001, {}, {}, rst=True))
    e.write(RM.GL_REG["EXT_CTRL"], 1)
    assert e.read(RM.ch_base(0) + RM.CHX_REG["U_PREV"]) == 0


def test_ext_status_slw():
    e = PA.PidEngine()
    cfg_nominal(e, 0)
    e.write(RM.GL_REG["EXT_CTRL"], 1)                     # BANK = 1
    e.write(RM.ch_base(0) + RM.CHX_REG["SLEW_R"], to_q(0.5))
    e.write(RM.GL_REG["EXT_CTRL"], 1 << 12)               # SLEW_EN[0] = 1, BANK = 0
    e.write(RM.addr("SP", 0), 0)
    e.write(RM.addr("MEAS", 0), 0)
    start(e, 0b001)                                       # FIRST: never limited, u = 0
    assert not (e.read(RM.GL_REG["EXT_STATUS"]) & 1)
    u0 = e.read(RM.addr("OUT", 0))
    e.write(RM.addr("SP", 0), to_q(20.0))                 # big step, far from saturation of a 0.5 slew
    start(e, 0b001)
    assert e.read(RM.GL_REG["EXT_STATUS"]) & 1             # SLW set
    du = (e.read(RM.addr("OUT", 0)) - u0) & 0xFFFFFFFF
    assert du == to_q(0.5)                                 # exactly one slew step


def test_regmap_cycles_match_schedule():
    """regmap.CYC_PER_CH (firmware macro PID_CYC_PER_CH) = span of the locked v1.1 schedule."""
    import regmap
    assert PA.span(PA.CHOSEN, PA.list_schedule(PA.CHOSEN, (0,))) == regmap.CYC_PER_CH
