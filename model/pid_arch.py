"""pid_arch.py — mô hình kiến trúc cycle-accurate của PID Engine (Tuần 4).

Mục đích: chốt vi kiến trúc (datapath, lịch FSM, ngữ nghĩa MMIO) TRƯỚC khi viết RTL, và chứng minh bằng chạy thử:
  1. Lịch (schedule) sinh tự động từ đồ thị phụ thuộc của thứ tự a–d (D4) với ràng buộc tài nguyên:
     1 bộ nhân 32×32 dùng chung (REQ-03), 1 ALU cộng/trừ bão hòa, 1 khối so sánh/kẹp.
  2. Bộ thực thi đi từng chu kỳ: đọc toán hạng từ thanh ghi làm việc (báo lỗi nếu đọc trước khi kết quả sẵn sàng),
     đếm tài nguyên mỗi chu kỳ, ghi kết quả đúng cạnh clock theo độ trễ từng khối.
  3. Lớp MMIO đúng register map (model/regmap.py): CTRL/STATUS/CYCLE_LAST, ghi khi BUSY bị bỏ, CFG_ERR từ chối START.
  4. Chạy toàn bộ 12 571 vector của Tuần 3 qua đúng trình tự ghi/đọc thanh ghi của firmware → khớp bit với Golden,
     và đếm chu kỳ cho REQ-01 (≤ 100 chu kỳ cho 3 kênh).

Đây là đặc tả hành vi chu kỳ cho RTL Tuần 5–6: `rtl/pid/pid_core.v` phải cho cùng giá trị thanh ghi làm việc ở cùng chu
kỳ (so trace), và cùng CYCLE_LAST.

    python model/pid_arch.py            # kiểm vector + sinh results/w4_*.csv + hình
    python model/pid_arch.py --quick    # chỉ kênh 0 và vòng kín 3 kênh, không vẽ
"""
from __future__ import annotations

import sys as _sys
for _s in (_sys.stdout, _sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

import argparse
import csv
import sys
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import regmap as RM  # noqa: E402
from fixed import FRAC16, FRAC31, clamp, from_hex32, q_add, q_mul, q_sub  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
VEC = ROOT / "tb" / "vectors"
RES = ROOT / "results"

# ------------------------------------------------------------------------------------------------
# 1. Đồ thị phép toán của MỘT kênh (v1.1, D4/P1a). dy phụ thuộc e vì D_SRC = 0 dùng e_prev − e:
#    lịch phải đúng cho cả hai chế độ nên lấy ca xấu nhất.
# ------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class Op:
    name: str
    unit: str            # MUL / ALU / CMP
    deps: tuple[str, ...]
    desc: str


OPS: tuple[Op, ...] = (
    Op("e", "ALU", (), "e = SP − MEAS"),
    Op("rw", "MUL", (), "rw = SPW ? BETA·SP >> 16 : SP"),
    Op("e_p", "ALU", ("rw",), "e_p = SPW ? rw − MEAS : e"),
    Op("dy", "ALU", ("e",), "dy = FIRST ? 0 : D_SRC ? MEAS − Y_PREV : E_PREV − e"),
    Op("t_da", "MUL", (), "t_da = KD_A·D_STATE >> 31"),
    Op("s_lo", "ALU", (), "s_lo = U_PREV − SLEW_R"),
    Op("P", "MUL", ("e_p",), "P = KP·e_p >> 16"),
    Op("t_db", "MUL", ("dy",), "t_db = KD_B·dy >> 16"),
    Op("t_i", "MUL", ("e",), "t_i = KI_TS·e >> 31"),
    Op("D", "ALU", ("t_da", "t_db"), "D = t_da − t_db"),
    Op("pd", "ALU", ("P", "D"), "pd = P + D"),
    Op("I_c", "ALU", ("t_i",), "I_c = I_STATE + t_i"),
    Op("pdf", "ALU", ("pd",), "pdf = FF_EN ? pd + FF : pd"),
    Op("v", "ALU", ("pdf", "I_c"), "v = pdf + I_c"),
    Op("s_hi", "ALU", (), "s_hi = U_PREV + SLEW_R"),
    Op("frz", "CMP", ("v", "e"), "frz = AW_EN ∧ ((v > OUT_MAX ∧ e > 0) ∨ (v < OUT_MIN ∧ e < 0))"),
    Op("I_new", "CMP", ("frz", "I_c"), "I_new = frz ? I_STATE : clamp(I_c, I_MIN, I_MAX)"),
    Op("u_sum", "ALU", ("pdf", "I_new"), "u_sum = pdf + I_new"),
    Op("u_c", "CMP", ("u_sum",), "u_c = clamp(u_sum, OUT_MIN, OUT_MAX)"),
    Op("u", "CMP", ("u_c", "s_lo", "s_hi"), "u = (SLEW_EN ∧ ¬FIRST) ? clamp(u_c, s_lo, s_hi) : u_c; commit"),
)
OP = {o.name: o for o in OPS}
WORK_REGS = ("e", "dy", "P", "t_i", "t_da", "t_db", "D", "I_c", "pd", "v", "I_new", "u",
             "rw", "e_p", "pdf", "u_sum", "u_c", "s_lo", "s_hi")   # = TRACE_KEYS + v1.1
OVF_SRC = ("e", "dy", "P", "t_i", "t_da", "t_db", "D", "I_c", "pd", "v", "u_sum",
           "rw", "e_p", "pdf", "s_lo", "s_hi")


@dataclass(frozen=True)
class Arch:
    """Một cấu hình vi kiến trúc."""
    name: str
    n_mul: int = 1
    n_alu: int = 1
    n_cmp: int = 1
    lat_mul: int = 2         # chu kỳ từ lúc phát lệnh nhân đến lúc kết quả dùng được
    overlap: bool = False    # False: tính lần lượt từng kênh; True: lập lịch chung 3 kênh
    desc: str = ""

    def lat(self, unit: str) -> int:
        return self.lat_mul if unit == "MUL" else 1

    def count(self, unit: str) -> int:
        return {"MUL": self.n_mul, "ALU": self.n_alu, "CMP": self.n_cmp}[unit]


# Kiến trúc được chọn (D16): 1 MUL pipeline 2 tầng, 1 ALU, 1 CMP, tuần tự từng kênh.
CHOSEN = Arch("A_seq_1mul", desc="Chọn: 1 MUL (2 tầng), 1 ALU, 1 CMP, tuần tự từng kênh")


@dataclass(frozen=True)
class Slot:
    cycle: int           # chu kỳ phát lệnh, đếm từ chu kỳ BUSY đầu tiên = 0
    ch: int
    op: str


def _longest_path(arch: Arch) -> dict[str, int]:
    """Độ dài đường găng từ mỗi op đến cuối (tính cả độ trễ của chính nó)."""
    succ: dict[str, list[str]] = {o.name: [] for o in OPS}
    for o in OPS:
        for d in o.deps:
            succ[d].append(o.name)
    memo: dict[str, int] = {}

    def lp(n: str) -> int:
        if n not in memo:
            memo[n] = arch.lat(OP[n].unit) + max((lp(s) for s in succ[n]), default=0)
        return memo[n]
    for o in OPS:
        lp(o.name)
    return memo


def list_schedule(arch: Arch, channels: tuple[int, ...]) -> list[Slot]:
    """List scheduling có ràng buộc tài nguyên. Ưu tiên: đường găng dài nhất, rồi kênh nhỏ, rồi thứ tự D4."""
    prio = _longest_path(arch)
    order = {o.name: i for i, o in enumerate(OPS)}
    todo = {(ch, o.name) for ch in channels for o in OPS}
    ready_at: dict[tuple[int, str], int] = {}
    slots: list[Slot] = []
    c = 0
    while todo:
        cand = [n for n in todo if all((n[0], d) in ready_at and ready_at[(n[0], d)] <= c for d in OP[n[1]].deps)]
        cand.sort(key=lambda n: (-prio[n[1]], n[0], order[n[1]]))
        used = {"MUL": 0, "ALU": 0, "CMP": 0}
        for n in cand:
            u = OP[n[1]].unit
            if used[u] < arch.count(u):
                used[u] += 1
                slots.append(Slot(c, n[0], n[1]))
                ready_at[n] = c + arch.lat(u)
                todo.discard(n)
        c += 1
        if c > 10_000:
            raise RuntimeError("lập lịch không hội tụ")
    return sorted(slots, key=lambda s: (s.cycle, s.ch, order[s.op]))


def program(arch: Arch, channels: tuple[int, ...]) -> tuple[list[Slot], int]:
    """Chương trình (danh sách slot) cho một lần START với các kênh được bật, và số chu kỳ BUSY."""
    if not channels:
        return [], 0
    if arch.overlap:
        slots = list_schedule(arch, channels)
    else:
        one = list_schedule(arch, (0,))
        t1 = span(arch, one)
        slots = [Slot(s.cycle + i * t1, ch, s.op) for i, ch in enumerate(channels) for s in one]
    return slots, span(arch, slots)


def span(arch: Arch, slots: list[Slot]) -> int:
    return max(s.cycle + arch.lat(OP[s.op].unit) for s in slots) if slots else 0


# ------------------------------------------------------------------------------------------------
# 2. Mô hình MMIO + datapath, từng chu kỳ
# ------------------------------------------------------------------------------------------------
class HazardError(RuntimeError):
    pass


@dataclass
class ChanState:
    reg: dict[str, int] = field(default_factory=lambda: {r.name: 0 for r in RM.CHANNEL})
    reg_x: dict[str, int] = field(default_factory=lambda: {"BETA": 1 << 16, "SLEW_R": 0, "U_PREV": 0})
    active: dict[str, int] = field(default_factory=lambda: {r: (1 << 16 if r == "BETA" else 0) for r in RM.SHADOWED})
    shadow: dict[str, int] = field(default_factory=lambda: {r: (1 << 16 if r == "BETA" else 0) for r in RM.SHADOWED})
    first: bool = True
    sat: bool = False
    awf: bool = False
    ovf: bool = False
    slw: bool = False

    def cfg_err(self, slew_en: bool = False) -> bool:
        def s(x):
            return from_hex32(f"{x & 0xFFFFFFFF:08x}")
        a = self.active
        return s(a["OUT_MIN"]) > s(a["OUT_MAX"]) or s(a["I_MIN"]) > s(a["I_MAX"]) or (slew_en and s(a["SLEW_R"]) < 0)


def s32(x: int) -> int:
    x &= 0xFFFFFFFF
    return x - (1 << 32) if x & 0x80000000 else x


def merge(old: int, new: int, wstrb: int) -> int:
    m = 0
    for b in range(4):
        if wstrb >> b & 1:
            m |= 0xFF << (8 * b)
    return (old & ~m | new & m) & 0xFFFFFFFF


def bitf(v: int, f: RM.Field) -> int:
    return (v >> f.lsb) & ((1 << f.width) - 1)


class PidEngine:
    """Mô hình chu kỳ của pid_mmio + pid_core (v1.1). Một lời gọi tick() = một chu kỳ clock.

    Quy ước thời gian (khớp soc_top): yêu cầu bus đặt trong chu kỳ t, có hiệu lực ở cạnh lên cuối chu kỳ t;
    dữ liệu đọc là giá trị thanh ghi TRƯỚC cạnh đó, CPU thấy ở chu kỳ t+1. ready luôn = 1.
    """

    def __init__(self, arch: Arch = CHOSEN, record: bool = False):
        self.arch = arch
        self.ch = [ChanState() for _ in range(RM.N_CH)]
        f = RM.CTRL_F
        self.ctrl = (f["CH_EN"].reset << f["CH_EN"].lsb) | (f["AW_EN"].reset << f["AW_EN"].lsb) \
            | (f["D_SRC"].reset << f["D_SRC"].lsb)
        self.ext_ctrl = 0
        self.ff = [0] * RM.N_CH
        self.pend = False
        self.busy = self.done = self.start_err = self.werr = False
        self.cycle_last = 0
        self.cycle = 0                       # đồng hồ tuyệt đối
        self.prog: dict[int, list[Slot]] = {}
        self.prog_len = 0
        self.pc = 0                          # chu kỳ trong chương trình hiện tại
        self.work: dict[tuple[int, str], tuple[int, int]] = {}   # (ch, reg) -> (giá trị, chu kỳ dùng được)
        self.pending: list[tuple[int, int, str, int]] = []       # (chu kỳ ghi, ch, reg, giá trị)
        self.ovf_acc = [0] * RM.N_CH
        self.freeze = [False] * RM.N_CH
        self.commits: list[tuple[int, dict]] = []                # (ch, trace) theo thứ tự commit
        self.record = record
        self.wave: list[dict] = []

    # ---- đọc thanh ghi (giá trị hiện tại, không side effect) ---------------------------------
    def status_word(self) -> int:
        f = RM.STATUS_F
        v = (self.busy << f["BUSY"].lsb) | (self.done << f["DONE"].lsb) | (self.start_err << f["START_ERR"].lsb) \
            | (self.werr << f["WERR"].lsb)
        slew_en = [(self.ext_ctrl >> (12 + k)) & 1 for k in range(RM.N_CH)]
        for k, c in enumerate(self.ch):
            v |= (c.first << (f["FIRST"].lsb + k)) | (c.sat << (f["SAT"].lsb + k)) | (c.awf << (f["AWF"].lsb + k)) \
                | (c.ovf << (f["OVF"].lsb + k)) | (c.cfg_err(bool(slew_en[k])) << (f["CFG_ERR"].lsb + k))
        return v

    def ext_status_word(self) -> int:
        v = 0
        for k, c in enumerate(self.ch):
            if c.slw:
                v |= 1 << k
        if self.pend:
            v |= 1 << 4
        return v

    def peek(self, off: int) -> int:
        if off < RM.CH_STRIDE:
            if off == RM.GL_REG["CTRL"]:
                return self.ctrl
            if off == RM.GL_REG["STATUS"]:
                return self.status_word()
            if off == RM.GL_REG["CYCLE_LAST"]:
                return self.cycle_last
            if off == RM.GL_REG["ID"]:
                return RM.ID_VALUE
            if off == RM.GL_REG["EXT_CTRL"]:
                return self.ext_ctrl
            if off == RM.GL_REG["FF0"]:
                return self.ff[0] & 0xFFFFFFFF
            if off == RM.GL_REG["FF1"]:
                return self.ff[1] & 0xFFFFFFFF
            if off == RM.GL_REG["FF2"]:
                return self.ff[2] & 0xFFFFFFFF
            if off == RM.GL_REG["EXT_STATUS"]:
                return self.ext_status_word()
            return 0
        k, r = off // RM.CH_STRIDE - 1, off % RM.CH_STRIDE
        bank = self.ext_ctrl & 1
        if bank == 0:
            name = next(x.name for x in RM.CHANNEL if x.off == r)
            if name in RM.SHADOWED:
                return self.ch[k].shadow[name] & 0xFFFFFFFF
            return self.ch[k].reg[name] & 0xFFFFFFFF
        else:
            if r == 0x00:
                return self.ch[k].shadow["BETA"] & 0xFFFFFFFF
            if r == 0x04:
                return self.ch[k].shadow["SLEW_R"] & 0xFFFFFFFF
            if r == 0x08:
                return self.ch[k].reg_x["U_PREV"] & 0xFFFFFFFF
            return 0

    def _commit_shadow(self) -> None:
        for k in range(RM.N_CH):
            c = self.ch[k]
            for name in RM.SHADOWED:
                c.active[name] = c.shadow[name]
                if name in c.reg:
                    c.reg[name] = c.shadow[name]

    # ---- ghi thanh ghi (tại cạnh clock) --------------------------------------------------------
    def _bus_write(self, off: int, data: int, wstrb: int) -> None:
        if self.busy:
            if off == RM.GL_REG["EXT_CTRL"]:
                commit_bit = (data >> 2) & 1 if (wstrb & 1) else 0
                if commit_bit:
                    self.pend = True
                    return
            self.werr = True
            return
        if off == RM.GL_REG["CTRL"]:
            f = RM.CTRL_F
            rw_mask = f["CH_EN"].mask | f["AW_EN"].mask | f["D_SRC"].mask
            self.ctrl = merge(self.ctrl, data, wstrb) & rw_mask
            act = data if wstrb & 1 else 0
            en = [k for k in range(RM.N_CH) if bitf(self.ctrl, f["CH_EN"]) >> k & 1]
            if act & f["SOFT_RST"].mask:
                for k in en:
                    c = self.ch[k]
                    for n in ("I_STATE", "D_STATE", "Y_PREV", "E_PREV"):
                        c.reg[n] = 0
                    c.reg_x["U_PREV"] = 0
                    c.first = True
            if act & f["START"].mask:
                self._start(tuple(en))
        elif off == RM.GL_REG["STATUS"]:
            f = RM.STATUS_F
            w1c = data if wstrb & 1 else 0
            if w1c & f["DONE"].mask:
                self.done = False
            if w1c & f["START_ERR"].mask:
                self.start_err = False
            if w1c & f["WERR"].mask:
                self.werr = False
        elif off == RM.GL_REG["EXT_CTRL"]:
            rw_mask = (1 << 0) | (1 << 1) | (0b111 << 4) | (0b111 << 8) | (0b111 << 12)
            self.ext_ctrl = merge(self.ext_ctrl, data, wstrb) & rw_mask
            commit_bit = (data >> 2) & 1 if (wstrb & 1) else 0
            if commit_bit:
                self._commit_shadow()
        elif off == RM.GL_REG["FF0"]:
            self.ff[0] = s32(merge(self.ff[0], data, wstrb))
        elif off == RM.GL_REG["FF1"]:
            self.ff[1] = s32(merge(self.ff[1], data, wstrb))
        elif off == RM.GL_REG["FF2"]:
            self.ff[2] = s32(merge(self.ff[2], data, wstrb))
        elif off < RM.CH_STRIDE:
            pass
        else:
            k, r = off // RM.CH_STRIDE - 1, off % RM.CH_STRIDE
            bank = self.ext_ctrl & 1
            shadow_en = (self.ext_ctrl >> 1) & 1
            c = self.ch[k]
            if bank == 0:
                reg = next((x for x in RM.CHANNEL if x.off == r), None)
                if reg and reg.access == "RW":
                    val = s32(merge(c.reg[reg.name], data, wstrb))
                    if reg.name in RM.SHADOWED:
                        c.shadow[reg.name] = val
                        if not shadow_en:
                            c.active[reg.name] = val
                            c.reg[reg.name] = val
                    else:
                        c.reg[reg.name] = val
            else:
                if r == 0x00:
                    val = s32(merge(c.shadow["BETA"], data, wstrb))
                    c.shadow["BETA"] = val
                    if not shadow_en:
                        c.active["BETA"] = val
                elif r == 0x04:
                    val = s32(merge(c.shadow["SLEW_R"], data, wstrb))
                    c.shadow["SLEW_R"] = val
                    if not shadow_en:
                        c.active["SLEW_R"] = val
                elif r == 0x08:
                    c.reg_x["U_PREV"] = s32(merge(c.reg_x["U_PREV"], data, wstrb))

    def _start(self, en: tuple[int, ...]) -> None:
        slew_en = [(self.ext_ctrl >> (12 + k)) & 1 for k in range(RM.N_CH)]
        if any(self.ch[k].cfg_err(bool(slew_en[k])) for k in en):
            self.done, self.start_err, self.cycle_last = True, True, 0
            return
        slots, n = program(self.arch, en)
        self.done = False
        if n == 0:
            self.done, self.cycle_last = True, 0
            return
        self.prog = {}
        for s in slots:
            self.prog.setdefault(s.cycle, []).append(s)
        self.prog_len, self.pc, self.busy = n, 0, True
        self.work.clear()
        self.pending.clear()
        for k in en:
            self.ovf_acc[k], self.freeze[k] = 0, False

    # ---- datapath ------------------------------------------------------------------------------
    def _rd(self, ch: int, name: str) -> int:
        if (ch, name) not in self.work:
            raise HazardError(f"chu kỳ {self.pc}: kênh {ch} đọc {name} chưa được tính")
        val, t = self.work[(ch, name)]
        if t > self.pc:
            raise HazardError(f"chu kỳ {self.pc}: kênh {ch} đọc {name} trước chu kỳ {t}")
        return val

    def _exec(self, s: Slot) -> None:
        k, c = s.ch, self.ch[s.ch]
        R = c.reg
        A = c.active
        Rx = c.reg_x
        f = RM.CTRL_F
        aw = bool(bitf(self.ctrl, f["AW_EN"]) >> k & 1)
        dmeas = bool(bitf(self.ctrl, f["D_SRC"]) >> k & 1)
        spw_en = bool((self.ext_ctrl >> (4 + k)) & 1)
        ff_en = bool((self.ext_ctrl >> (8 + k)) & 1)
        slew_en = bool((self.ext_ctrl >> (12 + k)) & 1)
        ff_val = self.ff[k]
        rd = lambda n: self._rd(k, n)  # noqa: E731
        o = s.op
        ov = False
        if o == "e":
            val, ov = q_sub(R["SP"], R["MEAS"])
        elif o == "rw":
            if spw_en:
                val, ov = q_mul(A["BETA"], R["SP"], FRAC16)
            else:
                val, ov = R["SP"], False
        elif o == "e_p":
            if spw_en:
                val, ov = q_sub(rd("rw"), R["MEAS"])
            else:
                val, ov = rd("e"), False
        elif o == "dy":
            if c.first:
                val, ov = 0, False
            elif dmeas:
                val, ov = q_sub(R["MEAS"], R["Y_PREV"])
            else:
                val, ov = q_sub(R["E_PREV"], rd("e"))
        elif o == "t_da":
            val, ov = q_mul(A["KD_A"], R["D_STATE"], FRAC31)
        elif o == "s_lo":
            if slew_en and not c.first:
                val, ov = q_sub(Rx["U_PREV"], A["SLEW_R"])
            else:
                val, ov = 0, False
        elif o == "P":
            val, ov = q_mul(A["KP"], rd("e_p"), FRAC16)
        elif o == "t_db":
            val, ov = q_mul(A["KD_B"], rd("dy"), FRAC16)
        elif o == "t_i":
            val, ov = q_mul(A["KI_TS"], rd("e"), FRAC31)
        elif o == "D":
            val, ov = q_sub(rd("t_da"), rd("t_db"))
        elif o == "pd":
            val, ov = q_add(rd("P"), rd("D"))
        elif o == "I_c":
            val, ov = q_add(R["I_STATE"], rd("t_i"))
        elif o == "pdf":
            if ff_en:
                val, ov = q_add(rd("pd"), ff_val)
            else:
                val, ov = rd("pd"), False
        elif o == "v":
            val, ov = q_add(rd("pdf"), rd("I_c"))
        elif o == "s_hi":
            if slew_en and not c.first:
                val, ov = q_add(Rx["U_PREV"], A["SLEW_R"])
            else:
                val, ov = 0, False
        elif o == "frz":
            v, e = rd("v"), rd("e")
            val = int(aw and ((v > A["OUT_MAX"] and e > 0) or (v < A["OUT_MIN"] and e < 0)))
            self.freeze[k] = bool(val)
            ov = False
        elif o == "I_new":
            val = R["I_STATE"] if rd("frz") else clamp(rd("I_c"), A["I_MIN"], A["I_MAX"])
            ov = False
        elif o == "u_sum":
            val, ov = q_add(rd("pdf"), rd("I_new"))
        elif o == "u_c":
            val = clamp(rd("u_sum"), A["OUT_MIN"], A["OUT_MAX"])
            ov = False
        elif o == "u":
            if slew_en and not c.first:
                val = clamp(rd("u_c"), rd("s_lo"), rd("s_hi"))
            else:
                val = rd("u_c")
            ov = False
        else:
            raise ValueError(o)
        if ov:
            self.ovf_acc[k] |= 1 << OVF_SRC.index(o)
        lat = self.arch.lat(OP[o].unit)
        self.pending.append((self.pc + lat - 1, k, o, val))

    def _commit(self, k: int) -> None:
        c, R, Rx = self.ch[k], self.ch[k].reg, self.ch[k].reg_x
        w = {n: self.work[(k, n)][0] for n in WORK_REGS}
        u_sum = w["u_sum"]
        u_c = w["u_c"]
        u = w["u"]
        c.sat = (u_c != u_sum)
        c.awf = self.freeze[k]
        c.ovf = (self.ovf_acc[k] != 0)
        c.slw = (u != u_c)
        tr = dict(w, flags=0, first=c.first)
        tr["flags"] = int(c.sat) | (int(c.awf) << 1) | (int(c.ovf) << 2) | (int(c.slw) << 3)
        R["OUT"], R["I_STATE"], R["D_STATE"] = u, w["I_new"], w["D"]
        R["Y_PREV"], R["E_PREV"], R["P_DBG"] = R["MEAS"], w["e"], w["P"]
        Rx["U_PREV"] = u
        c.first = False
        self.commits.append((k, tr))

    # ---- một chu kỳ ----------------------------------------------------------------------------
    def tick(self, bus: tuple | None = None) -> int | None:
        """bus = ('W', off, data, wstrb) | ('R', off) | None. Trả dữ liệu đọc (CPU thấy ở chu kỳ sau)."""
        rdata = None
        if bus and bus[0] == "R":
            rdata = self.peek(bus[1])
        rec = None
        if self.record:
            rec = {"cycle": self.cycle, "bus": bus, "busy": self.busy, "done": self.done, "pc": None, "ops": []}
        was_busy = self.busy          # START nhận ở cạnh này chỉ có hiệu lực từ chu kỳ sau
        if was_busy:
            if rec is not None:
                rec["pc"] = self.pc
            used = {"MUL": 0, "ALU": 0, "CMP": 0}
            for s in self.prog.get(self.pc, []):
                u = OP[s.op].unit
                used[u] += 1
                if used[u] > self.arch.count(u):
                    raise HazardError(f"chu kỳ {self.pc}: vượt số khối {u}")
                self._exec(s)
                if rec is not None:
                    rec["ops"].append((s.ch, s.op, u))
        # ---- cạnh lên ----
        if bus and bus[0] == "W":
            self._bus_write(bus[1], bus[2], bus[3] if len(bus) > 3 else 0xF)
        if was_busy:
            due = [p for p in self.pending if p[0] == self.pc]
            self.pending = [p for p in self.pending if p[0] != self.pc]
            for _, k, n, val in due:
                self.work[(k, n)] = (val, self.pc + 1)
            for _, k, n, _ in due:
                if n == "u":
                    self._commit(k)
            self.pc += 1
            if self.pc == self.prog_len:
                assert not self.pending
                self.busy, self.done, self.cycle_last = False, True, self.prog_len
                if self.pend:
                    self._commit_shadow()
                    self.pend = False
        if rec is not None:
            self.wave.append(rec)
        self.cycle += 1
        return rdata

    # ---- tiện ích phía "firmware" --------------------------------------------------------------
    def write(self, off: int, data: int, wstrb: int = 0xF) -> None:
        self.tick(("W", off, data & 0xFFFFFFFF, wstrb))

    def read(self, off: int) -> int:
        return self.tick(("R", off))

    def wait_done(self, limit: int = 1000) -> int:
        """Đọc STATUS liên tục tới khi DONE; trả số lần đọc."""
        for i in range(1, limit + 1):
            if self.read(RM.GL_REG["STATUS"]) & RM.STATUS_F["DONE"].mask:
                return i
        raise TimeoutError("DONE không lên")


# ------------------------------------------------------------------------------------------------
# 3. Chạy vector Tuần 3 qua MMIO
# ------------------------------------------------------------------------------------------------
CFG_NAMES = ("KP", "KI_TS", "KD_A", "KD_B", "OUT_MAX", "OUT_MIN", "I_MAX", "I_MIN")


def load_vectors() -> tuple[list[list[int]], list[list[int]], list[list[int]], list[str]]:
    def words(name, w):
        vals = [from_hex32(x) for x in (VEC / name).read_text().split()]
        return [vals[i:i + w] for i in range(0, len(vals), w)]
    cfg, inp, exp = words("vec_cfg.hex", 10), words("vec_in.hex", 2), words("vec_exp.hex", 5)
    tags: list[str] = []
    for line in (VEC / "vec_meta.txt").read_text().splitlines():
        p = line.split()
        if p and p[0] == "section":
            tags += [p[1]] * int(p[2])
    assert len(cfg) == len(inp) == len(exp) == len(tags)
    return cfg, inp, exp, tags


def load_trace() -> list[dict] | None:
    p = VEC / "vec_trace.csv"
    if not p.exists():
        return None
    with open(p, newline="", encoding="utf-8") as f:
        return [{k: int(v) for k, v in r.items() if k != "tag"} for r in csv.DictReader(f)]


def ctrl_word(en_mask: int, aw: dict[int, bool], dm: dict[int, bool], start=False, rst=False) -> int:
    f = RM.CTRL_F
    v = en_mask << f["CH_EN"].lsb
    for k in range(RM.N_CH):
        v |= int(aw.get(k, True)) << (f["AW_EN"].lsb + k) | int(dm.get(k, True)) << (f["D_SRC"].lsb + k)
    return v | (f["START"].mask if start else 0) | (f["SOFT_RST"].mask if rst else 0)


@dataclass
class RunStats:
    steps: int = 0
    mismatch: int = 0
    trace_mismatch: int = 0
    cyc_min: int = 1 << 30
    cyc_max: int = 0
    polls_max: int = 0
    first_bad: str = ""

    def add_cyc(self, c: int, polls: int) -> None:
        self.cyc_min, self.cyc_max = min(self.cyc_min, c), max(self.cyc_max, c)
        self.polls_max = max(self.polls_max, polls)


def run_vectors_multi(eng: PidEngine, lanes: list[tuple[int, list[int]]], cfg, inp, exp, trace,
                      stats: RunStats) -> None:
    """lanes = [(kênh, [chỉ số bước vector...]), ...] — mọi lane cùng độ dài, chạy chung một START mỗi bước.

    Trình tự giống firmware: ghi cấu hình khi đổi → CTRL (mode, SOFT_RST nếu cần) → I_STATE nếu preset →
    SP, MEAS → CTRL.START → đọc STATUS tới DONE → đọc OUT, I_STATE, D_STATE, P_DBG, STATUS.
    """
    shadow: dict[tuple[int, str], int] = {}
    n = len(lanes[0][1])
    for j in range(n):
        aw, dm, en, rst = {}, {}, 0, False
        for k, idx in lanes:
            c = cfg[idx[j]]
            aw[k], dm[k] = bool(c[0] & 2), bool(c[0] & 4)
            en |= 1 << k
            rst |= bool(c[0] & 1)
            for name, val in zip(CFG_NAMES, c[1:9]):
                if shadow.get((k, name)) != val:
                    eng.write(RM.addr(name, k), val)
                    shadow[(k, name)] = val
        if rst:
            # SOFT_RST chỉ cho các kênh có cờ rst ở bước này
            rmask = sum(1 << k for k, idx in lanes if cfg[idx[j]][0] & 1)
            eng.write(RM.GL_REG["CTRL"], ctrl_word(rmask, aw, dm, rst=True))
        for k, idx in lanes:
            c = cfg[idx[j]]
            if c[0] & 8:
                eng.write(RM.addr("I_STATE", k), c[9])
            eng.write(RM.addr("SP", k), inp[idx[j]][0])
            eng.write(RM.addr("MEAS", k), inp[idx[j]][1])
        ncommit = len(eng.commits)
        eng.write(RM.GL_REG["CTRL"], ctrl_word(en, aw, dm, start=True))
        polls = eng.wait_done()
        cyc = eng.read(RM.GL_REG["CYCLE_LAST"])
        st = eng.read(RM.GL_REG["STATUS"])
        stats.add_cyc(cyc, polls)
        f = RM.STATUS_F
        if st & (f["START_ERR"].mask | f["WERR"].mask):
            raise AssertionError(f"bước {j}: STATUS lỗi {st:#x}")
        commits = {k: tr for k, tr in eng.commits[ncommit:]}
        for k, idx in lanes:
            i = idx[j]
            got = [s32(eng.read(RM.addr(nm, k))) for nm in ("OUT", "I_STATE", "D_STATE", "P_DBG")]
            flags = (st >> (f["SAT"].lsb + k) & 1) | (st >> (f["AWF"].lsb + k) & 1) << 1 \
                | (st >> (f["OVF"].lsb + k) & 1) << 2
            got.append(flags)
            stats.steps += 1
            if got != exp[i]:
                stats.mismatch += 1
                if not stats.first_bad:
                    stats.first_bad = f"vector {i} kênh {k}: got {got} exp {exp[i]}"
            if trace is not None:
                t, tr = trace[i], commits[k]
                keys_to_check = [key for key in WORK_REGS if key in t]
                if any(tr[key] != t[key] for key in keys_to_check) or (tr["flags"] & 7) != (t["flags"] & 7) \
                        or int(tr["first"]) != t["first"]:
                    stats.trace_mismatch += 1
                    if not stats.first_bad:
                        stats.first_bad = f"trace {i} kênh {k}"


def load_vectors_x() -> tuple[list[list[int]], list[list[int]], list[list[int]], list[str]] | None:
    if not (VEC / "vecx_cfg.hex").exists():
        return None

    def words(name, w):
        vals = [from_hex32(x) for x in (VEC / name).read_text().split()]
        return [vals[i:i + w] for i in range(0, len(vals), w)]
    cfg, inp, exp = words("vecx_cfg.hex", 14), words("vecx_in.hex", 2), words("vecx_exp.hex", 6)
    tags: list[str] = []
    for line in (VEC / "vecx_meta.txt").read_text().splitlines():
        p = line.split()
        if p and p[0] == "section":
            tags += [p[1]] * int(p[2])
    assert len(cfg) == len(inp) == len(exp) == len(tags)
    return cfg, inp, exp, tags


def run_vectors_x_multi(eng: PidEngine, lanes: list[tuple[int, list[int]]], cfg, inp, exp,
                        stats: RunStats) -> None:
    n = len(lanes[0][1])
    for j in range(n):
        aw, dm, en, rst = {}, {}, 0, False
        for k, idx in lanes:
            c = cfg[idx[j]]
            en |= (1 << k)
            rst |= bool(c[0] & 1)
            aw[k], dm[k] = bool(c[0] & 2), bool(c[0] & 4)
            spw, ff_en, slew = bool(c[0] & 16), bool(c[0] & 32), bool(c[0] & 64)
            # bank 1 writes
            eng.write(RM.GL_REG["EXT_CTRL"], 1)   # BANK = 1
            eng.write(RM.ch_base(k) + RM.CHX_REG["BETA"], c[10])
            eng.write(RM.ch_base(k) + RM.CHX_REG["SLEW_R"], c[11])
            if c[0] & 128:
                eng.write(RM.ch_base(k) + RM.CHX_REG["U_PREV"], c[13])
            # bank 0 writes
            eng.write(RM.GL_REG["EXT_CTRL"], 0)   # BANK = 0
            for name, val in zip(CFG_NAMES, c[1:9]):
                eng.write(RM.addr(name, k), val)
            if c[0] & 8:
                eng.write(RM.addr("I_STATE", k), c[9])
            eng.write(RM.addr("SP", k), inp[idx[j]][0])
            eng.write(RM.addr("MEAS", k), inp[idx[j]][1])
            eng.write(RM.GL_REG[f"FF{k}"], c[12])
            ext_val = (int(spw) << (4 + k)) | (int(ff_en) << (8 + k)) | (int(slew) << (12 + k))
            eng.write(RM.GL_REG["EXT_CTRL"], ext_val)
        if rst:
            rmask = sum(1 << k for k, idx in lanes if cfg[idx[j]][0] & 1)
            eng.write(RM.GL_REG["CTRL"], ctrl_word(rmask, aw, dm, rst=True))
        eng.write(RM.GL_REG["CTRL"], ctrl_word(en, aw, dm, start=True))
        polls = eng.wait_done()
        cyc = eng.read(RM.GL_REG["CYCLE_LAST"])
        st = eng.read(RM.GL_REG["STATUS"])
        est = eng.read(RM.GL_REG["EXT_STATUS"])
        stats.add_cyc(cyc, polls)
        f = RM.STATUS_F
        if st & (f["START_ERR"].mask | f["WERR"].mask):
            raise AssertionError(f"bước {j}: STATUS lỗi {st:#x}")
        for k, idx in lanes:
            i = idx[j]
            got = [s32(eng.read(RM.addr(nm, k))) for nm in ("OUT", "I_STATE", "D_STATE", "P_DBG")]
            flags = (st >> (f["SAT"].lsb + k) & 1) | ((st >> (f["AWF"].lsb + k) & 1) << 1) \
                | ((st >> (f["OVF"].lsb + k) & 1) << 2) | ((est >> k & 1) << 3)
            got.append(flags)
            eng.write(RM.GL_REG["EXT_CTRL"], 1)   # BANK = 1
            got_uprev = s32(eng.read(RM.ch_base(k) + RM.CHX_REG["U_PREV"]))
            eng.write(RM.GL_REG["EXT_CTRL"], 0)   # BANK = 0
            got.append(got_uprev)
            stats.steps += 1
            if got != exp[i]:
                stats.mismatch += 1
                if not stats.first_bad:
                    stats.first_bad = f"vecx {i} kênh {k}: got {got} exp {exp[i]}"


def run_single_channel_x(k: int, arch: Arch = CHOSEN, limit: int | None = None, data=None) -> RunStats:
    d = data or load_vectors_x()
    if d is None:
        return RunStats()
    cfg, inp, exp, _ = d
    idx = list(range(len(cfg) if limit is None else min(limit, len(cfg))))
    st = RunStats()
    run_vectors_x_multi(PidEngine(arch), [(k, idx)], cfg, inp, exp, st)
    return st


def run_single_channel(k: int, arch: Arch = CHOSEN, limit: int | None = None, data=None) -> RunStats:
    cfg, inp, exp, tags = data or load_vectors()
    trace = load_trace()
    idx = list(range(len(cfg) if limit is None else min(limit, len(cfg))))
    st = RunStats()
    run_vectors_multi(PidEngine(arch), [(k, idx)], cfg, inp, exp, trace, st)
    return st


def run_closed_loop_3ch(arch: Arch = CHOSEN, data=None) -> RunStats:
    """Ba section cl_roll / cl_pitch / cl_yaw chạy đồng thời trên kênh 0/1/2: kịch bản REQ-01 thật."""
    cfg, inp, exp, tags = data or load_vectors()
    trace = load_trace()
    lanes = []
    for k, ax in enumerate(("cl_roll", "cl_pitch", "cl_yaw")):
        lanes.append((k, [i for i, t in enumerate(tags) if t == ax]))
    st = RunStats()
    run_vectors_multi(PidEngine(arch), lanes, cfg, inp, exp, trace, st)
    return st


# ------------------------------------------------------------------------------------------------
# 4. So sánh kiến trúc (Chương 4: "Đa chu kỳ so với song song")
# ------------------------------------------------------------------------------------------------
def arch_table() -> list[dict]:
    rows = []
    variants = []
    for L in (1, 2, 3):
        variants.append(Arch(f"A_seq_1mul_L{L}", lat_mul=L, desc="1 MUL, 1 ALU, 1 CMP, tuần tự"))
    for L in (1, 2, 3):
        variants.append(Arch(f"B_ovl_1mul_L{L}", lat_mul=L, overlap=True, desc="1 MUL, 1 ALU, 1 CMP, gối kênh"))
    variants.append(Arch("C_seq_4mul_L2", n_mul=4, n_alu=2, n_cmp=1, lat_mul=2,
                         desc="4 MUL, 2 ALU, 1 CMP, tuần tự"))
    variants.append(Arch("D_par_12mul_L2", n_mul=12, n_alu=6, n_cmp=3, lat_mul=2, overlap=True,
                         desc="12 MUL, 6 ALU, 3 CMP, 3 kênh song song"))
    for a in variants:
        _, c1 = program(a, (0,))
        _, c3 = program(a, (0, 1, 2))
        rows.append({"arch": a.name, "desc": a.desc, "n_mul32": a.n_mul, "n_alu": a.n_alu, "n_cmp": a.n_cmp,
                     "lat_mul": a.lat_mul, "overlap": int(a.overlap), "cycles_1ch": c1, "cycles_3ch": c3,
                     "req01_ok": int(c3 <= 100), "req03_ok": int(a.n_mul == 1)})
    return rows


def schedule_rows(arch: Arch = CHOSEN) -> list[dict]:
    slots, n = program(arch, (0,))
    return [{"cycle": s.cycle, "unit": OP[s.op].unit, "op": s.op, "ready": s.cycle + arch.lat(OP[s.op].unit),
             "deps": " ".join(OP[s.op].deps), "desc": OP[s.op].desc} for s in slots]


def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"  {path.relative_to(ROOT)}  ({len(rows)} dòng)")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    RM.check()
    data = load_vectors()
    print(f"Kiến trúc chọn: {CHOSEN.desc}")
    sched = schedule_rows()
    n1 = sched[-1]["ready"]
    print(f"Lịch 1 kênh: {n1} chu kỳ")
    for r in sched:
        print(f"  c{r['cycle']:>2}  {r['unit']}  {r['op']:<6} sẵn sàng c{r['ready']}")

    checks = []
    st = run_closed_loop_3ch(data=data)
    checks.append(("closed_loop_3ch", "0+1+2", st))
    st_ovl = run_closed_loop_3ch(Arch("B_ovl_1mul_L2", overlap=True), data=data)
    checks.append(("closed_loop_3ch_overlap", "0+1+2", st_ovl))
    for k in ((0,) if a.quick else (0, 1, 2)):
        checks.append(("all_vectors", str(k), run_single_channel(k, data=data)))
    if not a.quick:
        for L in (1, 3):
            checks.append((f"all_vectors_L{L}", "0", run_single_channel(0, Arch(f"L{L}", lat_mul=L), data=data)))
    rows = []
    for scen, ch, s in checks:
        print(f"{scen:<26} kênh {ch:<6} {s.steps:>6} bước  mismatch {s.mismatch}  trace {s.trace_mismatch}  "
              f"CYCLE_LAST {s.cyc_min}–{s.cyc_max}  {s.first_bad}")
        rows.append({"scenario": scen, "channels": ch, "steps": s.steps, "mismatch": s.mismatch,
                     "trace_mismatch": s.trace_mismatch, "cycle_last_min": s.cyc_min, "cycle_last_max": s.cyc_max,
                     "status_polls_max": s.polls_max})
    ok = all(s.mismatch == 0 and s.trace_mismatch == 0 for _, _, s in checks)
    print("KẾT QUẢ:", "0 mismatch — kiến trúc khớp bit Golden v1.0" if ok else "CÓ MISMATCH")

    print("Ghi kết quả:")
    write_csv(RES / "w4_schedule.csv", sched)
    write_csv(RES / "w4_arch_compare.csv", arch_table())
    write_csv(RES / "w4_arch_check.csv", rows)
    if not a.quick:
        import w4_figures
        w4_figures.main()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
