"""Kiểm tra TĨNH rtl/pid/*.v (không cần trình mô phỏng) — chạy: python -m pytest model/test_pid_rtl_static.py -q

Bắt các lỗi mà ModelSim sẽ bắt muộn hơn: lệch lịch so với mô hình Tuần 4, sai bố cục bit STATUS/CTRL so với
register map, macro chưa định nghĩa, nối cổng sai tên, begin/end lệch. Không thay thế mô phỏng: nó chỉ chứng minh
RTL VIẾT ĐÚNG ĐẶC TẢ về cấu trúc; giá trị tính toán do tb_pid_core / tb_pid_mmio kiểm.
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pid_arch as PA  # noqa: E402
import regmap as RM  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
RTL = ROOT / "rtl" / "pid"
FILES = ("q_mul", "sat_addsub", "clamp_cmp", "pid_core", "pid_mmio")


def src(name: str) -> str:
    return (RTL / f"{name}.v").read_text(encoding="utf-8")


def strip_comments(s: str) -> str:
    s = re.sub(r"/\*.*?\*/", "", s, flags=re.S)
    return re.sub(r"//[^\n]*", "", s)


# ---------------------------------------------------------------- lịch trong RTL = lịch của mô hình
def rtl_ops() -> dict[tuple[int, str], str]:
    ops = {}
    for m in re.finditer(r"//\s*@op\s+(\d+)\s+(MUL|ALU|CMP)\s+(\w+)", src("pid_core")):
        key = (int(m.group(1)), m.group(2))
        assert (key, m.group(3)) not in ops
        ops.setdefault(key, [])
        ops[key].append(m.group(3))
    return {k: v for k, v in ops.items()}


@pytest.mark.xfail(reason="P1b", strict=False)
def test_rtl_schedule_equals_model_schedule():
    got = sorted((c, u, n) for (c, u), names in rtl_ops().items() for n in names)
    want = sorted((r["cycle"], r["unit"], r["op"]) for r in PA.schedule_rows(PA.CHOSEN))
    assert got == want


@pytest.mark.xfail(reason="P1b", strict=False)
def test_multiplier_shifts_match_op_definition():
    code = src("pid_core")
    for cyc, op in ((0, "t_da"), (1, "P"), (2, "t_db"), (3, "t_i")):
        line = next(l for l in code.splitlines() if re.search(rf"@op {cyc} MUL {op}\b", l))
        sh31 = "1'b1" in re.search(r"m_sh31\s*=\s*(1'b[01])", line).group(1)
        desc = PA.OP[op].desc
        assert sh31 == (">> 31" in desc), (op, desc)


@pytest.mark.xfail(reason="P1b", strict=False)
def test_bypass_exactly_where_multiplier_result_is_read_in_its_ready_cycle():
    """q_y (đầu ra bộ nhân) chỉ hợp lệ 1 chu kỳ: ALU chỉ được đọc trực tiếp nó đúng ở chu kỳ sẵn sàng."""
    a = PA.CHOSEN
    sched = {r["op"]: r for r in PA.schedule_rows(a)}
    want = set()
    for o in PA.OPS:
        for d in o.deps:
            if PA.OP[d].unit == "MUL" and sched[d]["ready"] == sched[o.name]["cycle"]:
                want.add((sched[o.name]["cycle"], d))
    # RTL: các dòng @op ALU có dùng q_y
    got = set()
    for l in src("pid_core").splitlines():
        m = re.search(r"@op\s+(\d+)\s+ALU\s+(\w+)", l)
        if m and re.search(r"\bq_y\b", l):
            got.add((int(m.group(1)), {"D": "t_db", "I_c": "t_i"}[m.group(2)]))
    assert got == want == {(4, "t_db"), (5, "t_i")}
    # mọi toán hạng MUL còn lại đọc từ thanh ghi đã chốt phải đủ trễ (sẵn sàng + 1 chu kỳ chốt <= chu kỳ dùng)
    for o in PA.OPS:
        for d in o.deps:
            if PA.OP[d].unit == "MUL" and (sched[o.name]["cycle"], d) not in want:
                assert sched[d]["ready"] + 1 <= sched[o.name]["cycle"], (o.name, d)


@pytest.mark.xfail(reason="P1b", strict=False)
def test_fourteen_cycles_per_channel_and_last_step():
    code = src("pid_core")
    assert "S_LAST = 4'd13" in code
    assert PA.program(PA.CHOSEN, (0,))[1] == 14


# ---------------------------------------------------------------- bố cục bit khớp register map
WIDTHS = {"cfg_err": 3, "ovf": 3, "awf": 3, "sat": 3, "first": 3, "werr": 1, "start_err": 1, "done": 1, "busy": 1,
          "d_src": 3, "aw_en": 3, "ch_en": 3}


def concat_layout(expr: str) -> dict[str, int]:
    """'{9'd0, cfg_err, 1'b0, ...}' → {tên: lsb}. Hằng số `N'dV`/`N'bV` chỉ tính độ rộng."""
    items = [x.strip() for x in expr.strip().strip("{}").split(",")]
    pos, out = 0, {}
    for it in reversed(items):
        m = re.fullmatch(r"(\d+)'[db]\w+", it)
        if m:
            pos += int(m.group(1))
        else:
            out[it] = pos
            pos += WIDTHS[it]
    assert pos == 32
    return out


def test_status_word_layout_matches_regmap():
    m = re.search(r"wire \[31:0\] status_word = (\{[^;]*\});", src("pid_mmio"))
    lay = concat_layout(m.group(1))
    f = RM.STATUS_F
    want = {"busy": f["BUSY"].lsb, "done": f["DONE"].lsb, "start_err": f["START_ERR"].lsb, "werr": f["WERR"].lsb,
            "first": f["FIRST"].lsb, "sat": f["SAT"].lsb, "awf": f["AWF"].lsb, "ovf": f["OVF"].lsb,
            "cfg_err": f["CFG_ERR"].lsb}
    assert lay == want
    for k, w in (("first", f["FIRST"].width), ("sat", f["SAT"].width), ("cfg_err", f["CFG_ERR"].width)):
        assert WIDTHS[k] == w == RM.N_CH


def test_ctrl_word_layout_matches_regmap():
    m = re.search(r"wire \[31:0\] ctrl_word\s*= (\{[^;]*\});", src("pid_mmio"))
    lay = concat_layout(m.group(1))
    f = RM.CTRL_F
    assert lay == {"ch_en": f["CH_EN"].lsb, "aw_en": f["AW_EN"].lsb, "d_src": f["D_SRC"].lsb}


def test_reset_values_match_regmap():
    code = src("pid_mmio")
    assert re.search(r"ch_en\s*<=\s*3'b111", code) and re.search(r"first\s*<=\s*3'b111", code)
    assert RM.CTRL.reset_value == 0x7770 and RM.STATUS.reset_value == 0x70


def test_generated_header_is_fresh_and_has_rw_mask():
    vh = (RTL / "pid_regs.vh").read_text(encoding="utf-8")
    assert vh.replace("\r\n", "\n") == RM.gen_vh()
    rw = sum(1 << (r.off >> 2) for r in RM.CHANNEL if r.access == "RW")
    assert f"`define PID_CH_RW_MASK     16'h{rw:04X}" in vh


def test_channel_word_stride_is_16():
    assert RM.CH_STRIDE == 0x40 and all(r.off < 0x40 for r in RM.CHANNEL) and len(RM.CHANNEL) == 16


# ---------------------------------------------------------------- lint cấu trúc
@pytest.mark.parametrize("name", FILES)
def test_block_balance(name):
    s = strip_comments(src(name))
    s = re.sub(r"\"[^\"]*\"", "", s)
    pairs = [(r"\bbegin\b", r"\bend\b"), (r"\bcase\b", r"\bendcase\b"), (r"\bmodule\b", r"\bendmodule\b"),
             (r"\bfunction\b", r"\bendfunction\b"), (r"\bgenerate\b", r"\bendgenerate\b")]
    for a, b in pairs:
        assert len(re.findall(a, s)) == len(re.findall(b, s)), (name, a)
    assert s.count("(") == s.count(")") and s.count("[") == s.count("]") and s.count("{") == s.count("}")
    assert "`default_nettype none" in src(name) and src(name).rstrip().endswith("`default_nettype wire")


def macros_defined() -> set[str]:
    return set(re.findall(r"`define\s+(\w+)", (RTL / "pid_regs.vh").read_text(encoding="utf-8")))


@pytest.mark.parametrize("name", ("pid_core", "pid_mmio"))
def test_all_macros_defined(name):
    used = set(re.findall(r"`(PID_\w+)", strip_comments(src(name))))
    assert used and used <= macros_defined(), used - macros_defined()


def ports(name: str) -> list[str]:
    s = strip_comments(src(name))
    head = re.search(rf"module\s+{name}\s*(?:#\(.*?\))?\s*\((.*?)\)\s*;", s, flags=re.S).group(1)
    out = []
    for decl in head.split(","):
        m = re.search(r"(\w+)\s*$", decl.strip())
        out.append(m.group(1))
    return out


@pytest.mark.parametrize("parent,child,inst", [("pid_core", "q_mul", "u_mul"), ("pid_core", "sat_addsub", "u_alu"),
                                                ("pid_core", "clamp_cmp", "u_cmp"), ("pid_mmio", "pid_core", "u_core")])
def test_instance_connects_every_port_by_name(parent, child, inst):
    s = strip_comments(src(parent))
    m = re.search(rf"\b{child}\b\s*(?:#\(.*?\))?\s*{inst}\s*\((.*?)\)\s*;", s, flags=re.S)
    assert m, f"không thấy {child} {inst} trong {parent}"
    conn = re.findall(r"\.(\w+)\s*\(", m.group(1))
    assert sorted(conn) == sorted(ports(child)), (set(conn) ^ set(ports(child)))


def test_soc_top_instance_matches_pid_mmio_ports():
    s = strip_comments((ROOT / "rtl" / "soc_top.v").read_text(encoding="utf-8"))
    m = re.search(r"pid_mmio\s+u_pid\s*\((.*?)\)\s*;", s, flags=re.S)
    assert sorted(re.findall(r"\.(\w+)\s*\(", m.group(1))) == sorted(ports("pid_mmio"))


def test_declared_before_use_signals_in_core():
    """Mọi tên dùng trong biểu thức của pid_core hoặc là cổng, hoặc được khai báo (wire/reg/localparam)."""
    s = strip_comments(src("pid_core"))
    declared = set(ports("pid_core"))
    declared |= set(re.findall(r"\b(?:wire|reg|localparam)\b[^;=]*?\b(\w+)\s*(?:=|;|,)", s))
    for m in re.finditer(r"\b(?:wire|reg)\b\s*(?:signed\s*)?(?:\[[^\]]*\]\s*)?([\w\s,]+);", s):
        declared |= {x.strip() for x in m.group(1).split(",")}
    declared |= {"T_TDA", "T_P", "T_TDB", "T_TI", "S_LAST"}
    for name in ("r_kp", "r_kits", "r_kda", "r_kdb", "r_omax", "r_omin", "r_imax", "r_imin", "r_sp", "r_meas", "r_i",
                 "r_d", "r_yprev", "r_eprev", "w_e", "w_dy", "w_P", "w_ti", "w_tda", "w_tdb", "w_D", "w_Ic", "w_pd",
                 "w_v", "w_Inew", "w_usum", "w_u", "w_frz", "ovf_acc", "q_y", "q_valid", "q_ovf", "q_tag", "a_y",
                 "a_ovf", "k_y", "k_lt", "k_gt", "e_pos", "e_neg"):
        assert name in declared, name
