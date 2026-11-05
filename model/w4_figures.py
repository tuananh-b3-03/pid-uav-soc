"""w4_figures.py — hình Tuần 4, sinh từ mô hình kiến trúc (không vẽ tay số chu kỳ).

    python model/w4_figures.py
Ra results/plots/: w4_schedule.png (lịch FSM 3 kênh), w4_mmio_timing.png (dạng sóng một vòng 1 kHz),
w4_datapath.png (sơ đồ datapath). Bản PDF cùng tên ở docs/figures/ cho báo cáo.
"""
from __future__ import annotations

import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Rectangle  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pid_arch as PA  # noqa: E402
import regmap as RM  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
PLOTS = ROOT / "results" / "plots"
DOCFIG = ROOT / "docs" / "figures"
CH_COL = ("#2a6fb0", "#c47a1c", "#3d8b4f")
CH_LIGHT = ("#d6e6f5", "#fbe5c8", "#d7ecd9")
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9})


def save(fig, name: str) -> None:
    PLOTS.mkdir(parents=True, exist_ok=True)
    DOCFIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(PLOTS / f"{name}.png", dpi=200, bbox_inches="tight")
    fig.savefig(DOCFIG / f"{name}.pdf", bbox_inches="tight")
    plt.close(fig)
    print(f"  results/plots/{name}.png, docs/figures/{name}.pdf")


# ------------------------------------------------------------------------------------------------
def fig_schedule(arch: PA.Arch = PA.CHOSEN) -> None:
    slots, n = PA.program(arch, (0, 1, 2))
    units = ("MUL", "ALU", "CMP")
    fig, ax = plt.subplots(figsize=(13, 3.2))
    for s in slots:
        u = PA.OP[s.op].unit
        y = 2 - units.index(u)
        lat = arch.lat(u)
        ax.add_patch(Rectangle((s.cycle, y - 0.36), 1, 0.72, fc=CH_LIGHT[s.ch], ec=CH_COL[s.ch], lw=1.2))
        ax.text(s.cycle + 0.5, y, s.op.replace("_", "\n", 1) if len(s.op) > 4 else s.op, ha="center", va="center",
                fontsize=7.2)
        if lat > 1:   # tầng pipeline sau của bộ nhân
            ax.add_patch(Rectangle((s.cycle + 1, y - 0.36), lat - 1, 0.72, fc="none", ec=CH_COL[s.ch], lw=0.8,
                                   ls=":", hatch="////", alpha=0.35))
        if s.op == "u":
            ax.annotate("commit", (s.cycle + 1, 0.55), (s.cycle + 1, 1.5), fontsize=7, ha="center",
                        color=CH_COL[s.ch], arrowprops=dict(arrowstyle="->", color=CH_COL[s.ch], lw=0.8))
    for k, nm in enumerate(RM.CH_NAMES):
        ax.add_patch(Rectangle((0.2 + 4.2 * k, 2.62), 0.6, 0.25, fc=CH_LIGHT[k], ec=CH_COL[k]))
        ax.text(1.0 + 4.2 * k, 2.74, f"kênh {k} {nm}", va="center", fontsize=8)
    ax.add_patch(Rectangle((13.2, 2.62), 0.6, 0.25, fc="none", ec="#666", ls=":", hatch="////", alpha=0.5))
    ax.text(14.0, 2.74, f"tầng 2 của bộ nhân (độ trễ {arch.lat_mul})", va="center", fontsize=8)
    ax.set_xlim(0, n)
    ax.set_ylim(-0.5, 3.0)
    ax.set_yticks([2, 1, 0], units)
    ax.set_xticks(range(0, n + 1, 2))
    ax.set_xlabel("chu kỳ kể từ khi START được nhận (BUSY = 1)")
    ax.grid(axis="x", color="#ddd", lw=0.6)
    ax.set_axisbelow(True)
    ax.set_title(f"Lịch FSM: 1 bộ nhân 32×32, 1 ALU, 1 CMP — 3 kênh = {n} chu kỳ (REQ-01 ≤ 100)", fontsize=10)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    save(fig, "w4_schedule")


# ------------------------------------------------------------------------------------------------
def fig_timing() -> None:
    """Một vòng 1 kHz đầy đủ của firmware: ghi MEAS×3, START, đọc STATUS tới DONE, đọc OUT×3."""
    eng = PA.PidEngine(record=False)
    from fixed import to_q
    for k in range(3):
        for nm, val in (("KP", to_q(5.2)), ("OUT_MAX", to_q(500)), ("OUT_MIN", to_q(-500)), ("I_MAX", to_q(250)),
                        ("I_MIN", to_q(-250)), ("SP", to_q(50.0))):
            eng.write(RM.addr(nm, k), val)
    eng.record = True
    eng.tick()
    for k in range(3):
        eng.write(RM.addr("MEAS", k), to_q(10.0 * k))
    eng.write(RM.GL_REG["CTRL"], PA.ctrl_word(7, {}, {}, start=True))
    eng.wait_done()
    for k in range(3):
        eng.read(RM.addr("OUT", k))
    eng.tick()
    w = eng.wave
    n = len(w)
    name_of = {}
    for r in RM.GLOBAL:
        name_of[r.off] = r.name
    for k, cn in enumerate(RM.CH_NAMES):
        for r in RM.CHANNEL:
            name_of[RM.addr(r.name, k)] = f"{r.name}{k}"

    rows = ["clk", "sel/we", "sel/re", "addr", "BUSY", "FSM (kênh·chu kỳ)", "DONE", "rdata (CPU thấy)"]
    fig, ax = plt.subplots(figsize=(17, 4.3))
    H = 0.6
    ys = {r: len(rows) - i for i, r in enumerate(rows)}

    def digital(row, vals, col="#222"):
        y0 = ys[row] - H / 2
        xs, yy = [], []
        for i, v in enumerate(vals):
            xs += [i, i + 1]
            yy += [y0 + H * v] * 2
        ax.plot(xs, yy, color=col, lw=1.2, drawstyle="default")

    def busval(row, vals, fill="#f2f2f2"):
        y = ys[row]
        i = 0
        while i < n:
            j = i
            while j + 1 < n and vals[j + 1] == vals[i]:
                j += 1
            if vals[i] is not None:
                ax.add_patch(Rectangle((i + 0.05, y - H / 2), j - i + 0.9, H, fc=fill, ec="#555", lw=0.8))
                ax.text((i + j + 1) / 2, y, vals[i], ha="center", va="center", fontsize=5.8)
            else:
                ax.plot([i, j + 1], [y, y], color="#999", lw=0.8)
            i = j + 1

    for i in range(n):  # clock: nửa chu kỳ cao, nửa thấp
        ax.plot([i, i, i + 0.5, i + 0.5, i + 1], [ys["clk"] - H / 2, ys["clk"] + H / 2, ys["clk"] + H / 2,
                                                  ys["clk"] - H / 2, ys["clk"] - H / 2], color="#222", lw=0.9)
    digital("sel/we", [int(bool(r["bus"] and r["bus"][0] == "W")) for r in w])
    digital("sel/re", [int(bool(r["bus"] and r["bus"][0] == "R")) for r in w])
    busval("addr", [name_of.get(r["bus"][1], hex(r["bus"][1])) if r["bus"] else None for r in w])
    digital("BUSY", [int(r["busy"]) for r in w], CH_COL[0])
    fsm = []
    for r in w:
        if r["pc"] is None:
            fsm.append(None)
        else:
            k = r["ops"][0][0] if r["ops"] else None
            fsm.append(f"{k}·{r['pc']}" if k is not None else f"·{r['pc']}")
    busval("FSM (kênh·chu kỳ)", fsm, fill="#eef4fb")
    digital("DONE", [int(r["done"]) for r in w], CH_COL[2])
    # rdata registered: giá trị của lần đọc ở chu kỳ t xuất hiện ở chu kỳ t+1
    rd = [None]
    for r in w[:-1]:
        if r["bus"] and r["bus"][0] == "R":
            nm = name_of.get(r["bus"][1], "?")
            if nm == "STATUS":
                nm = "DONE=1" if r["done"] else "DONE=0"
            rd.append(nm)
        else:
            rd.append(None)
    busval("rdata (CPU thấy)", rd, fill="#f6f6e8")
    ax.set_yticks([ys[r] for r in rows], rows)
    ax.set_xlim(0, n)
    ax.set_ylim(0.4, len(rows) + 0.6)
    ax.set_xlabel("chu kỳ clock (50 MHz → 20 ns/chu kỳ)")
    for sp in ("top", "right", "left"):
        ax.spines[sp].set_visible(False)
    ax.tick_params(axis="y", length=0)
    ax.grid(axis="x", color="#eee", lw=0.5)
    busy = sum(r["busy"] for r in w)
    ax.set_title(f"Dạng sóng MMIO một vòng điều khiển: ghi MEAS×3 → START → đọc STATUS tới DONE → đọc OUT×3 "
                 f"(BUSY = {busy} chu kỳ; ready luôn = 1)", fontsize=10)
    save(fig, "w4_mmio_timing")


# ------------------------------------------------------------------------------------------------
def fig_datapath() -> None:
    fig, ax = plt.subplots(figsize=(12.5, 6.4))
    ax.set_xlim(0, 120)
    ax.set_ylim(0, 66)
    ax.axis("off")

    def box(x, y, w, h, title, lines=(), fc="#ffffff", ec="#444", fs=9):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.3,rounding_size=1.2", fc=fc, ec=ec, lw=1.2))
        ax.text(x + w / 2, y + h - 1.8, title, ha="center", va="top", fontsize=fs + 0.5, fontweight="bold")
        for i, s in enumerate(lines):
            ax.text(x + w / 2, y + h - 5.4 - i * 2.8, s, ha="center", va="top", fontsize=fs - 1.4)

    def path(pts, col="#555", lw=1.3, ls="-"):
        for p, q in zip(pts[:-2], pts[1:-1]):
            ax.plot([p[0], q[0]], [p[1], q[1]], color=col, lw=lw, ls=ls)
        ax.add_patch(FancyArrowPatch(pts[-2], pts[-1], arrowstyle="-|>", mutation_scale=11, color=col, lw=lw, ls=ls))

    ax.add_patch(Rectangle((1, 1), 118, 64, fc="none", ec="#bbb", lw=1, ls="--"))
    ax.text(3, 62.5, "pid_engine (rtl/pid/)", fontsize=10, fontweight="bold", color="#34495e")

    box(3, 36, 21, 22, "pid_mmio", ["bus MEM: sel we re addr", "wdata wstrb → rdata, ready=1", "CTRL / STATUS",
                                     "CYCLE_LAST / ID", "ghi khi BUSY: bỏ + WERR"], fc="#eef4fb", ec="#4a6a8f")
    box(3, 7, 21, 22, "FSM / microcode", ["IDLE → kênh k, bước 0…11", "ROLL → PITCH → YAW",
                                          "bỏ kênh CH_EN = 0", "mỗi chu kỳ: chọn mux,", "op, shift 16/31, đích ghi"],
        fc="#fdf2e3", ec="#c47a1c")
    path([(10, 36), (10, 29)], col="#555")
    ax.text(9, 32.5, "START", ha="right", fontsize=7.4)
    path([(17, 29), (17, 36)], col="#c47a1c")
    ax.text(18, 32.5, "BUSY, DONE,\nCYCLE_LAST", ha="left", va="center", fontsize=7, color="#c47a1c")

    box(28, 30, 22, 28, "Register file 3 kênh", ["(flip-flop)", "KP KI_TS KD_A KD_B", "OUT_MAX OUT_MIN",
                                                  "I_MAX I_MIN", "SP MEAS", "I_STATE D_STATE", "Y_PREV E_PREV FIRST",
                                                  "OUT P_DBG, cờ"], fc="#ffffff")
    path([(24, 47), (28, 47)])

    box(55, 14, 14, 44, "Mux A/B", ["toán hạng từ", "register file", "(kênh k)", "hoặc thanh ghi", "làm việc"])
    path([(50, 47), (55, 47)])

    box(74, 44, 20, 14, "MUL 32×32", ["DSP, pipeline 2 tầng", "tích 64 bit, +2^(sh−1)", ">>> sh, bão hòa, OVF"],
        fc="#fde8cf", ec="#c47a1c")
    box(74, 30, 20, 12, "ALU", ["cộng/trừ bão hòa 32 bit", "e dy D I_c pd v u_sum"])
    box(74, 14, 20, 12, "CMP / clamp", ["so sánh có dấu", "frz, I_new, u"])
    for y in (52, 36, 20):
        path([(69, y), (74, y)])
        path([(94, y), (99, y)])

    box(99, 14, 19, 44, "Thanh ghi\nlàm việc", ["", "e  dy  P", "t_i  t_da  t_db", "D  I_c  pd", "v  I_new  u",
                                                 "u_sum  frz", "", "dùng chung 3 kênh", "= TRACE_KEYS", "→ so vec_trace"],
        fc="#f3f3f3")
    path([(105, 14), (105, 10), (62, 10), (62, 14)])
    ax.text(84, 10.8, "toán hạng vòng lại", ha="center", fontsize=7.4, color="#555")
    path([(113, 14), (113, 4), (39, 4), (39, 30)], col="#3d8b4f", lw=1.6)
    ax.text(76, 5.0, "commit ở cạnh ghi u: OUT←u, I_STATE←I_new, D_STATE←D, Y_PREV←MEAS, E_PREV←e, P_DBG←P, "
            "FIRST←0, cờ", ha="center", va="bottom", fontsize=6.8, color="#3d8b4f")
    path([(24, 18), (55, 18)], col="#c47a1c", lw=1.0, ls="--")
    ax.text(31, 19, "điều khiển", ha="left", fontsize=7.2, color="#c47a1c")
    save(fig, "w4_datapath")


def main() -> None:
    print("Hình Tuần 4:")
    fig_schedule()
    fig_timing()
    fig_datapath()


if __name__ == "__main__":
    main()
