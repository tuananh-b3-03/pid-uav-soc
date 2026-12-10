"""regmap.py — register map PID Engine (Tuần 4): MỘT nguồn sự thật cho tài liệu, firmware và RTL.

    python model/regmap.py          # sinh lại mọi file bên dưới

Sinh ra (không sửa tay các file này):
    docs/regmap.md                 bảng cho người đọc
    sw/pid_regs.h                  offset + bit field cho firmware (C)
    rtl/pid/pid_regs.vh            `define offset + bit field cho RTL (Verilog)
    report/tables/regmap_global.tex, regmap_channel.tex

Cửa sổ 256 B tại PID_BASE = 0x0002_0000 (docs/spec.md mục 1.1):
    0x00–0x3F  khối chung (CTRL, STATUS, CYCLE_LAST, ID; v1.1: EXT_CTRL, FF0–FF2, EXT_STATUS ở 0x20–0x30)
    0x40–0x7F  kênh 0 ROLL      0x80–0xBF  kênh 1 PITCH      0xC0–0xFF  kênh 2 YAW
Mỗi kênh 16 word, cùng bố cục; E_PREV ở +0x3C đúng như ghi chú D8/D11.

v1.1 (P1): cửa sổ vẫn 256 B (bản đồ địa chỉ SoC không đổi, ghép được với uav-soc-enhanced: 0x10–0x1C để trống cho
timer E1 của enhanced). Thanh ghi mở rộng của kênh nằm ở BANK 1: EXT_CTRL.BANK = 1 thì 16 word của mỗi kênh là
CHANNEL_X (BETA, SLEW_R, U_PREV) thay cho CHANNEL. Khối chung không đổi theo bank.
"""
from __future__ import annotations

import sys as _sys
for _s in (_sys.stdout, _sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PID_BASE = 0x0002_0000
WINDOW = 0x100
N_CH = 3
CH_NAMES = ("ROLL", "PITCH", "YAW")
CH_STRIDE = 0x40
ID_VALUE = 0x5049_4411          # "PID" + phiên bản Golden 1.1 (0x11)
CYC_PER_CH = 14                 # CYCLE_LAST mỗi kênh của lịch v1.1 (= span của model/pid_arch.py, test khóa)


def ch_base(k: int) -> int:
    """Offset byte của kênh k (0 = ROLL) trong cửa sổ PID."""
    return CH_STRIDE * (k + 1)


@dataclass(frozen=True)
class Field:
    name: str
    lsb: int
    width: int
    access: str          # RW, RO, W1 (ghi 1 = hành động, đọc 0), W1C (ghi 1 để xóa)
    reset: int
    desc: str

    @property
    def msb(self) -> int:
        return self.lsb + self.width - 1

    @property
    def mask(self) -> int:
        return ((1 << self.width) - 1) << self.lsb


@dataclass(frozen=True)
class Reg:
    name: str
    off: int
    access: str          # quyền chung của thanh ghi (RW / RO / mixed)
    fmt: str             # định dạng số
    desc: str
    fields: tuple[Field, ...] = field(default_factory=tuple)
    reset: int = 0

    @property
    def reset_value(self) -> int:
        if not self.fields:
            return self.reset
        v = 0
        for f in self.fields:
            v |= (f.reset << f.lsb) & f.mask
        return v


# ------------------------------------------------------------------------------------------------
# Khối chung
# ------------------------------------------------------------------------------------------------
CTRL = Reg("CTRL", 0x00, "RW", "bit field", "Điều khiển chung", (
    Field("START", 0, 1, "W1", 0, "Ghi 1: bắt đầu tính các kênh có CH_EN = 1 (theo thứ tự ROLL→PITCH→YAW). "
          "Bị từ chối nếu một kênh được bật có CFG_ERR (xem STATUS.START_ERR)"),
    Field("SOFT_RST", 1, 1, "W1", 0, "Ghi 1: với mỗi kênh có CH_EN = 1: I_STATE, D_STATE, Y_PREV, E_PREV ← 0, "
          "FIRST ← 1. Thực hiện trước START nếu cùng một lần ghi"),
    Field("CH_EN", 4, 3, "RW", 0b111, "Bit k bật kênh k cho START và SOFT_RST. Lần ghi mang START/SOFT_RST "
          "dùng CH_EN mới ghi"),
    Field("AW_EN", 8, 3, "RW", 0b111, "Bit k: bật anti-windup clamping cho kênh k (D9). AW_EN = 0 vẫn kẹp I trong "
          "[I_MIN, I_MAX] (D11.4)"),
    Field("D_SRC", 12, 3, "RW", 0b111, "Bit k: 1 = khâu D trên measurement (mặc định, D10), 0 = trên error"),
))

STATUS = Reg("STATUS", 0x04, "mixed", "bit field", "Trạng thái và cờ", (
    Field("BUSY", 0, 1, "RO", 0, "1 trong lúc FSM đang tính"),
    Field("DONE", 1, 1, "W1C", 0, "Lên 1 khi lần tính kết thúc (hoặc START bị từ chối). Xóa khi START được nhận "
          "hoặc ghi 1"),
    Field("START_ERR", 2, 1, "W1C", 0, "Dính: START gần nhất bị từ chối vì CFG_ERR của một kênh được bật; "
          "không kênh nào được tính, state không đổi"),
    Field("WERR", 3, 1, "W1C", 0, "Dính: có lần ghi vào cửa sổ PID trong lúc BUSY; lần ghi đó bị bỏ"),
    Field("FIRST", 4, 3, "RO", 0b111, "Bit k: kênh k chưa tính lần nào kể từ SOFT_RST (dy = 0)"),
    Field("SAT", 8, 3, "RO", 0, "Bit k: OUT của lần tính gần nhất của kênh k bị kẹp"),
    Field("AWF", 12, 3, "RO", 0, "Bit k: lần tính gần nhất của kênh k đóng băng tích phân"),
    Field("OVF", 16, 3, "RO", 0, "Bit k: có phép toán bão hòa trong lần tính gần nhất của kênh k (chẩn đoán, D5)"),
    Field("CFG_ERR", 20, 3, "RO", 0, "Bit k (tổ hợp, cập nhật liên tục): OUT_MIN > OUT_MAX hoặc I_MIN > I_MAX ở kênh k"),
))

GLOBAL = (
    CTRL,
    STATUS,
    Reg("CYCLE_LAST", 0x08, "RO", "uint32", "Số chu kỳ BUSY = 1 của lần tính gần nhất (REQ-01)"),
    Reg("ID", 0x0C, "RO", "hex", 'Hằng 0x5049_4411: "PID" + phiên bản Golden 1.1', reset=ID_VALUE),
)

# --- v1.1 (P1) ---
EXT_CTRL = Reg("EXT_CTRL", 0x20, "RW", "bit field", "Điều khiển mở rộng v1.1", (
    Field("BANK", 0, 1, "RW", 0, "0: 16 word mỗi kênh là bank 0 (v1.0); 1: bank 1 (BETA, SLEW_R, U_PREV)"),
    Field("SHADOW_EN", 1, 1, "RW", 0, "1: ghi hệ số (KP…I_MIN, BETA, SLEW_R) vào bản shadow, đọc trả shadow; bản đang "
          "dùng chỉ đổi khi COMMIT. 0: ghi vào cả hai (như v1.0)"),
    Field("COMMIT", 2, 1, "W1", 0, "Ghi 1: chép shadow → bản đang dùng (cả 3 kênh, nguyên tử). Được nhận cả khi BUSY "
          "(ngoại lệ D15, không bật WERR): khi đó chờ tới cuối lần tính (EXT_STATUS.PEND)"),
    Field("SPW_EN", 4, 3, "RW", 0, "Bit k: setpoint weighting kênh k, P = KP·(BETA·SP − MEAS)"),
    Field("FF_EN", 8, 3, "RW", 0, "Bit k: cộng FFk vào P + D trước anti-windup và kẹp"),
    Field("SLEW_EN", 12, 3, "RW", 0, "Bit k: giới hạn |OUT − U_PREV| ≤ SLEW_R (bỏ qua ở lần FIRST)"),
))
EXT_STATUS = Reg("EXT_STATUS", 0x30, "RO", "bit field", "Trạng thái mở rộng v1.1", (
    Field("SLW", 0, 3, "RO", 0, "Bit k: lần tính gần nhất của kênh k bị slew limiter cắt"),
    Field("PEND", 4, 1, "RO", 0, "1: có COMMIT đang chờ lần tính hiện tại kết thúc"),
))
GLOBAL = GLOBAL + (
    EXT_CTRL,
    Reg("FF0", 0x24, "RW", "Q16.16", "Feedforward kênh 0 (ROLL); ghi mỗi bước như SP, không qua shadow"),
    Reg("FF1", 0x28, "RW", "Q16.16", "Feedforward kênh 1 (PITCH)"),
    Reg("FF2", 0x2C, "RW", "Q16.16", "Feedforward kênh 2 (YAW)"),
    EXT_STATUS,
)
RESERVED_GLOBAL = ((0x10, 0x1C), (0x34, 0x3C))   # đọc 0, ghi bị bỏ (0x10–0x1C: timer E1 của uav-soc-enhanced)

# ------------------------------------------------------------------------------------------------
# Một kênh (offset tương đối so với ch_base(k))
# ------------------------------------------------------------------------------------------------
CHANNEL = (
    Reg("KP", 0x00, "RW", "Q16.16", "Kp"),
    Reg("KI_TS", 0x04, "RW", "Q1.31", "Ki·Ts, miền [0, 1)"),
    Reg("KD_A", 0x08, "RW", "Q1.31", "a_d = Tf/(Tf+Ts), miền [0, 1)"),
    Reg("KD_B", 0x0C, "RW", "Q16.16", "b_d = Kd/(Tf+Ts)"),
    Reg("OUT_MAX", 0x10, "RW", "Q16.16", "Giới hạn trên của OUT (U_max)"),
    Reg("OUT_MIN", 0x14, "RW", "Q16.16", "Giới hạn dưới của OUT (U_min)"),
    Reg("I_MAX", 0x18, "RW", "Q16.16", "Giới hạn trên của tích phân"),
    Reg("I_MIN", 0x1C, "RW", "Q16.16", "Giới hạn dưới của tích phân"),
    Reg("SP", 0x20, "RW", "Q16.16", "Setpoint r"),
    Reg("MEAS", 0x24, "RW", "Q16.16", "Measurement y"),
    Reg("OUT", 0x28, "RO", "Q16.16", "Đầu ra u của lần tính gần nhất"),
    Reg("I_STATE", 0x2C, "RW", "Q16.16", "Tích phân I. Ghi = preset (bumpless): chỉ đổi I, không xóa D hay FIRST (D11.1)"),
    Reg("D_STATE", 0x30, "RO", "Q16.16", "Khâu D đã lọc (D_prev của lần sau)"),
    Reg("Y_PREV", 0x34, "RO", "Q16.16", "y của lần tính trước"),
    Reg("P_DBG", 0x38, "RO", "Q16.16", "Khâu P của lần tính gần nhất (debug, so vector)"),
    Reg("E_PREV", 0x3C, "RO", "Q16.16", "e của lần tính trước (dùng khi D_SRC = 0)"),
)

# v1.1: bank 1 của mỗi kênh (EXT_CTRL.BANK = 1), offset tương đối so với ch_base(k)
CHANNEL_X = (
    Reg("BETA", 0x00, "RW", "Q16.16", "Trọng số setpoint β của khâu P (shadow)", reset=1 << 16),
    Reg("SLEW_R", 0x04, "RW", "Q16.16", "Bước đổi tối đa của OUT mỗi lần tính, ≥ 0 (< 0 khi SLEW_EN → CFG_ERR) (shadow)"),
    Reg("U_PREV", 0x08, "RW", "Q16.16", "OUT của lần tính trước (state). Ghi = preset; SOFT_RST xóa về 0"),
)
SHADOWED = ("KP", "KI_TS", "KD_A", "KD_B", "OUT_MAX", "OUT_MIN", "I_MAX", "I_MIN", "BETA", "SLEW_R")

CH_REG = {r.name: r.off for r in CHANNEL}
CHX_REG = {r.name: r.off for r in CHANNEL_X}
GL_REG = {r.name: r.off for r in GLOBAL}
CTRL_F = {f.name: f for f in CTRL.fields}
STATUS_F = {f.name: f for f in STATUS.fields}


def addr(name: str, ch: int | None = None) -> int:
    """Offset byte trong cửa sổ PID: addr('CTRL'), addr('KP', 1)."""
    if ch is None:
        return GL_REG[name]
    return ch_base(ch) + CH_REG[name]


def all_regs() -> list[tuple[int, str, Reg]]:
    """(offset tuyệt đối trong cửa sổ, tên đầy đủ, Reg) — dùng cho kiểm tra chồng lấn."""
    out = [(r.off, r.name, r) for r in GLOBAL]
    for k, cn in enumerate(CH_NAMES):
        out += [(ch_base(k) + r.off, f"{cn}_{r.name}", r) for r in CHANNEL]
    return sorted(out)


def all_regs_x() -> list[tuple[int, str, Reg]]:
    """Bank 1 (v1.1): offset tuyệt đối khi EXT_CTRL.BANK = 1."""
    return sorted((ch_base(k) + r.off, f"{cn}_{r.name}", r) for k, cn in enumerate(CH_NAMES) for r in CHANNEL_X)


def check() -> None:
    offs = [o for o, _, _ in all_regs()]
    assert len(offs) == len(set(offs)), "offset trùng"
    assert all(o % 4 == 0 and 0 <= o < WINDOW for o in offs), "offset lệch hoặc ngoài cửa sổ"
    for r in GLOBAL:
        used = 0
        for f in r.fields:
            assert used & f.mask == 0, f"{r.name}.{f.name} chồng bit"
            used |= f.mask
    assert ch_base(N_CH - 1) + CH_REG["E_PREV"] == WINDOW - 4
    xo = [o for o, _, _ in all_regs_x()]
    assert len(xo) == len(set(xo)) and all(o % 4 == 0 and ch_base(0) <= o < WINDOW for o in xo), "bank 1 lỗi"
    for lo, hi in RESERVED_GLOBAL:
        assert not any(lo <= r.off <= hi for r in GLOBAL), "thanh ghi trong vùng dự trữ"
    assert all(n in CH_REG or n in CHX_REG for n in SHADOWED)


# ------------------------------------------------------------------------------------------------
# Bộ sinh file
# ------------------------------------------------------------------------------------------------
HDR = "SINH TỰ ĐỘNG bởi model/regmap.py — không sửa tay; sửa regmap.py rồi chạy lại"
ACC_VN = {"RW": "RW", "RO": "RO", "W1": "W1 (tự xóa, đọc 0)", "W1C": "W1C", "mixed": "hỗn hợp"}


def hx(v: int, w: int = 8) -> str:
    s = format(v & ((1 << (4 * w)) - 1), f"0{w}X")
    return f"0x{s[:-4]}_{s[-4:]}" if w == 8 else f"0x{s}"


def gen_md() -> str:
    L = [f"<!-- {HDR} -->", "# Register map — PID Engine", "",
         f"Cửa sổ {WINDOW} B tại `PID_BASE` = `{hx(PID_BASE)}`. Truy cập theo word (`lw`/`sw`); `wstrb` được tôn trọng "
         "trên mọi thanh ghi RW, và bit W1/W1C chỉ có tác dụng khi byte chứa nó được ghi. Bus: `ready` luôn = 1, "
         "`rdata` hợp lệ ở chu kỳ sau cạnh nhận (registered, giống DMEM).", "",
         "Quy tắc chung:",
         "- **Ghi trong lúc `STATUS.BUSY` = 1 bị bỏ** (mọi thanh ghi, kể cả CTRL/STATUS) và bật `STATUS.WERR`. Đọc luôn được.",
         "- Ô dự trữ và bit dự trữ: đọc 0, ghi bị bỏ (không bật WERR khi rảnh).",
         "- Reset (`rst_n`): mọi thanh ghi về giá trị reset ở bảng dưới; hệ số = 0, giới hạn = 0 (OUT = 0, không CFG_ERR).",
         "- Ràng buộc cấu hình (firmware chịu trách nhiệm, phần cứng không kiểm): "
         "`|D|max + I_MAX + OUT_MAX < 32768` và tương tự phía âm (D5), `0 ≤ KI_TS, KD_A < 2^31` (Q1.31 không âm).", "",
         "## Khối chung (0x00–0x3F)", "",
         "| Offset | Tên | Quyền | Reset | Mô tả |", "| --- | --- | --- | --- | --- |"]
    for r in GLOBAL:
        L.append(f"| `0x{r.off:02X}` | **{r.name}** | {ACC_VN[r.access]} | `{hx(r.reset_value)}` | {r.desc} |")
    for lo, hi in RESERVED_GLOBAL:
        L.append(f"| `0x{lo:02X}`–`0x{hi:02X}` | — | — | `0` | Dự trữ |")
    for r in GLOBAL:
        if not r.fields:
            continue
        L += ["", f"### {r.name} (`0x{r.off:02X}`)", "", "| Bit | Trường | Quyền | Reset | Mô tả |",
              "| --- | --- | --- | --- | --- |"]
        for f in r.fields:
            bits = f"{f.lsb}" if f.width == 1 else f"{f.msb}:{f.lsb}"
            rs = f"{f.reset}" if f.width == 1 else f"0b{f.reset:0{f.width}b}"
            L.append(f"| {bits} | {f.name} | {ACC_VN[f.access]} | {rs} | {f.desc} |")
        L.append("| còn lại | — | — | 0 | Dự trữ |")
    L += ["", "## Một kênh (16 word)", "",
          "Địa chỉ = `PID_BASE + 0x40·(k+1) + offset`, k = 0 ROLL, 1 PITCH, 2 YAW.", "",
          "| Offset | " + " | ".join(f"{c} (k={k})" for k, c in enumerate(CH_NAMES)) +
          " | Tên | Quyền | Định dạng | Mô tả |",
          "| --- | " + " | ".join("---" for _ in CH_NAMES) + " | --- | --- | --- | --- |"]
    for r in CHANNEL:
        cols = " | ".join(f"`0x{ch_base(k) + r.off:02X}`" for k in range(N_CH))
        L.append(f"| +0x{r.off:02X} | {cols} | **{r.name}** | {r.access} | {r.fmt} | {r.desc} |")
    L += ["", "## Bank 1 của một kênh (v1.1, `EXT_CTRL.BANK` = 1)", "",
          "Cùng địa chỉ kênh; các word không liệt kê đọc 0, ghi bị bỏ. BETA và SLEW_R nằm trong bộ shadow + COMMIT "
          f"cùng {', '.join(n for n in SHADOWED if n in CH_REG)}.", "",
          "| Offset | " + " | ".join(f"{c} (k={k})" for k, c in enumerate(CH_NAMES)) +
          " | Tên | Quyền | Định dạng | Reset | Mô tả |",
          "| --- | " + " | ".join("---" for _ in CH_NAMES) + " | --- | --- | --- | --- | --- |"]
    for r in CHANNEL_X:
        cols = " | ".join(f"`0x{ch_base(k) + r.off:02X}`" for k in range(N_CH))
        L.append(f"| +0x{r.off:02X} | {cols} | **{r.name}** | {r.access} | {r.fmt} | `{hx(r.reset)}` | {r.desc} |")
    L += ["", "## Cập nhật gain nguyên tử (v1.1)", "", "```c",
          "PID_EXT_CTRL |= PID_EXT_CTRL_SHADOW_EN;          // một lần lúc khởi động",
          "PID_KP(0) = kp; PID_KI_TS(0) = ki; /* ... */     // ghi vào shadow, bản đang dùng không đổi",
          "PID_EXT_CTRL |= PID_EXT_CTRL_COMMIT;             // cả bộ đổi cùng lúc, kể cả khi đang BUSY (chờ)",
          "```"]
    L += ["", "## Trình tự firmware mỗi vòng 1 kHz", "", "```c",
          "PID_MEAS(0) = y_roll; PID_MEAS(1) = y_pitch; PID_MEAS(2) = y_yaw;   // SP chỉ ghi khi đổi",
          "PID_CTRL    = PID_CTRL_START | PID_CTRL_CH_EN_ALL | aw_dsrc_bits;",
          "while (!(PID_STATUS & PID_STATUS_DONE)) { }                         // hoặc làm việc khác",
          "u_roll = PID_OUT(0); u_pitch = PID_OUT(1); u_yaw = PID_OUT(2);",
          "```", ""]
    return "\n".join(L)


def gen_c() -> str:
    L = ["/*", f" * pid_regs.h — {HDR}.", " * Register map PID Engine, xem docs/regmap.md.", " */",
         "#ifndef PID_REGS_H", "#define PID_REGS_H", "", "#include <stdint.h>", "",
         f"#define PID_BASE_ADDR        0x{PID_BASE:08X}u", f"#define PID_CH_STRIDE        0x{CH_STRIDE:02X}u",
         f"#define PID_ID_VALUE         0x{ID_VALUE:08X}u",
         f"#define PID_CYC_PER_CH       {CYC_PER_CH}u     /* CYCLE_LAST = PID_CYC_PER_CH x số kênh bật */",
         "", "/* Offset khối chung */"]
    for r in GLOBAL:
        L.append(f"#define PID_OFF_{r.name:<16} 0x{r.off:02X}u")
    L += ["", "/* Offset trong một kênh */"]
    for r in CHANNEL:
        L.append(f"#define PID_CH_OFF_{r.name:<13} 0x{r.off:02X}u")
    L += ["", "/* Offset trong một kênh, bank 1 (EXT_CTRL.BANK = 1) */"]
    for r in CHANNEL_X:
        L.append(f"#define PID_CHX_OFF_{r.name:<12} 0x{r.off:02X}u")
    L += ["", "/* Kênh */"] + [f"#define PID_CH_{c:<18} {k}u" for k, c in enumerate(CH_NAMES)]
    L += ["", "/* Bit field */"]
    for r in GLOBAL:
        for f in r.fields:
            nm = f"PID_{r.name}_{f.name}"
            L.append(f"#define {nm + '_SHIFT':<30} {f.lsb}u")
            L.append(f"#define {nm:<30} 0x{f.mask:08X}u")
    L += [f"#define {'PID_CTRL_CH_EN_ALL':<30} 0x{CTRL_F['CH_EN'].mask:08X}u",
          f"#define {'PID_CTRL_AW_EN_ALL':<30} 0x{CTRL_F['AW_EN'].mask:08X}u",
          f"#define {'PID_CTRL_D_SRC_ALL':<30} 0x{CTRL_F['D_SRC'].mask:08X}u",
          "", "/* Truy cập */",
          "#define PID_R32(off)         (*(volatile uint32_t *)(PID_BASE_ADDR + (off)))",
          "#define PID_RS32(off)        (*(volatile int32_t  *)(PID_BASE_ADDR + (off)))",
          "#define PID_CH_ADDR(k, off)  (PID_CH_STRIDE * ((k) + 1u) + (off))",
          "#define PID_CTRL             PID_R32(PID_OFF_CTRL)",
          "#define PID_STATUS           PID_R32(PID_OFF_STATUS)",
          "#define PID_CYCLE_LAST       PID_R32(PID_OFF_CYCLE_LAST)",
          "#define PID_ID               PID_R32(PID_OFF_ID)",
          "#define PID_EXT_CTRL         PID_R32(PID_OFF_EXT_CTRL)",
          "#define PID_EXT_STATUS       PID_R32(PID_OFF_EXT_STATUS)",
          "#define PID_FF(k)            PID_RS32(PID_OFF_FF0 + 4u * (k))"]
    for r in CHANNEL:
        L.append(f"#define PID_{r.name + '(k)':<17} PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_{r.name}))")
    L.append("/* bank 1: chỉ đúng khi EXT_CTRL.BANK = 1 */")
    for r in CHANNEL_X:
        L.append(f"#define PID_{r.name + '(k)':<17} PID_RS32(PID_CH_ADDR((k), PID_CHX_OFF_{r.name}))")
    L += ["", "#endif /* PID_REGS_H */", ""]
    return "\n".join(L)


def gen_vh() -> str:
    L = [f"// pid_regs.vh — {HDR}.", "// Register map PID Engine, xem docs/regmap.md.", "`ifndef PID_REGS_VH",
         "`define PID_REGS_VH", "",
         f"`define PID_ID_VALUE        32'h{ID_VALUE:08X}", f"`define PID_N_CH            {N_CH}", "",
         "// Word index trong cửa sổ (addr[7:2]); khối chung"]
    for r in GLOBAL:
        L.append(f"`define PID_W_{r.name:<14} 6'd{r.off >> 2}")
    L += ["", "// Word index trong một kênh (addr[5:2]); kênh = addr[7:6] - 1"]
    for r in CHANNEL:
        L.append(f"`define PID_CW_{r.name:<13} 4'd{r.off >> 2}")
    L += ["", "// v1.1: word index trong một kênh, bank 1 (EXT_CTRL.BANK = 1)"]
    for r in CHANNEL_X:
        L.append(f"`define PID_CXW_{r.name:<12} 4'd{r.off >> 2}")
    L += [f"`define PID_BETA_RESET      32'h{CHANNEL_X[0].reset:08X}"]
    L += ["", "// Bit field: <REG>_<FIELD> = vị trí LSB, <REG>_<FIELD>_W = độ rộng"]
    for r in GLOBAL:
        for f in r.fields:
            L.append(f"`define PID_{r.name}_{f.name:<12} {f.lsb}")
            L.append(f"`define PID_{r.name}_{f.name + '_W':<12} {f.width}")
    rw = sum(1 << (r.off >> 2) for r in CHANNEL if r.access == "RW")
    L += ["", "// Bit i = 1: thanh ghi kênh có word index i là RW (ghi được từ bus khi không BUSY)",
          f"`define PID_CH_RW_MASK     16'h{rw:04X}"]
    L += [f"`define PID_STATUS_RESET    32'h{STATUS.reset_value:08X}",
          f"`define PID_CTRL_RESET      32'h{CTRL.reset_value:08X}"]
    sh = sum(1 << (CH_REG[n] >> 2) for n in SHADOWED if n in CH_REG)
    shx = sum(1 << (CHX_REG[n] >> 2) for n in SHADOWED if n in CHX_REG)
    L += ["// v1.1: bit i = 1: word i của kênh (bank 0 / bank 1) thuộc bộ shadow + COMMIT",
          f"`define PID_CH_SHADOW_MASK  16'h{sh:04X}", f"`define PID_CHX_SHADOW_MASK 16'h{shx:04X}", "", "`endif", ""]
    return "\n".join(L)


def tex_esc(s: str) -> str:
    for a, b in [("\\", r"\textbackslash{}"), ("&", r"\&"), ("%", r"\%"), ("_", r"\_"), ("#", r"\#"),
                 ("→", r"$\rightarrow$"), ("≤", r"$\le$"), ("←", r"$\leftarrow$"), ("·", r"$\cdot$"),
                 ("|", r"$|$"), ("<", r"$<$"), (">", r"$>$")]:
        s = s.replace(a, b)
    return s


def gen_tex() -> tuple[str, str]:
    def wrap(cap, lab, spec, header, rows):
        L = [f"% {HDR}", r"\begin{table}[ht]", r"\centering", r"\small", rf"\caption{{{cap}}}", rf"\label{{{lab}}}",
             rf"\begin{{tabularx}}{{\linewidth}}{{{spec}}}", r"\toprule", " & ".join(header) + r" \\", r"\midrule"]
        L += [" & ".join(r) + r" \\" for r in rows]
        L += [r"\bottomrule", r"\end{tabularx}", r"\end{table}", ""]
        return "\n".join(L)
    rows = []
    for r in GLOBAL:
        rows.append([rf"\texttt{{0x{r.off:02X}}}", rf"\textbf{{{tex_esc(r.name)}}}", r.access,
                     rf"\texttt{{{tex_esc(hx(r.reset_value))}}}", tex_esc(r.desc)])
        for f in r.fields:
            bits = f"[{f.lsb}]" if f.width == 1 else f"[{f.msb}:{f.lsb}]"
            rows.append(["", rf"\quad {tex_esc(f.name)} {bits}", f.access, "", tex_esc(f.desc)])
    g = wrap("Register map PID Engine: khối chung (offset trong cửa sổ 0x0002\\_0000)", "tab:regmap-global",
             "llllX", ["Offset", "Tên / trường", "Quyền", "Reset", "Mô tả"], rows)
    rows = [[rf"\texttt{{+0x{r.off:02X}}}", rf"\textbf{{{tex_esc(r.name)}}}", r.access, r.fmt, tex_esc(r.desc)]
            for r in CHANNEL]
    rows.append([r"\multicolumn{5}{l}{\textit{Bank 1 (EXT\_CTRL.BANK = 1, v1.1)}}"])
    rows += [[rf"\texttt{{+0x{r.off:02X}}}", rf"\textbf{{{tex_esc(r.name)}}}", r.access, r.fmt, tex_esc(r.desc)]
             for r in CHANNEL_X]
    c = wrap(r"Thanh ghi một kênh, địa chỉ $= 0x40\cdot(k+1) + $ offset (k = 0 ROLL, 1 PITCH, 2 YAW)",
             "tab:regmap-ch", "llllX", ["Offset", "Tên", "Quyền", "Định dạng", "Mô tả"], rows)
    return g, c


def write(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8", newline="\n")
    print(f"  {path.relative_to(ROOT)}")


def main() -> None:
    check()
    print("regmap: không chồng lấn, sinh file:")
    write(ROOT / "docs" / "regmap.md", gen_md())
    write(ROOT / "sw" / "pid_regs.h", gen_c())
    write(ROOT / "rtl" / "pid" / "pid_regs.vh", gen_vh())
    g, c = gen_tex()
    write(ROOT / "report" / "tables" / "regmap_global.tex", g)
    write(ROOT / "report" / "tables" / "regmap_channel.tex", c)


if __name__ == "__main__":
    main()
