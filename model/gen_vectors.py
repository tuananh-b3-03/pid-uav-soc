"""gen_vectors.py — sinh test vector từ Golden Model (model/pid_fixed.py), 1 kênh.

Định dạng (mỗi dòng một word 32-bit hex two's complement, không tiền tố 0x):
  tb/vectors/vec_cfg.hex : 10 word / bước
      [0] CTRL  bit0 SOFT_RST trước bước này (I, D <- 0; FIRST <- 1)
                bit1 AW_EN
                bit2 D_SRC (1 = đạo hàm trên measurement)
                bit3 PRESET_I (ghi I_STATE = word[9] sau SOFT_RST, trước bước này; chỉ đổi I,
                     không xóa D hay FIRST — đúng nghĩa ghi thanh ghi I_STATE)
      [1] KP  [2] KI_TS  [3] KD_A  [4] KD_B
      [5] OUT_MAX  [6] OUT_MIN  [7] I_MAX  [8] I_MIN  [9] I_PRESET
  tb/vectors/vec_in.hex  : 2 word / bước   r, y
  tb/vectors/vec_exp.hex : 5 word / bước   u, I_STATE, D_STATE, P_DBG, FLAGS
      FLAGS bit0 SAT, bit1 AWF, bit2 OVF (cùng bit với STATUS.SAT/AWF/OVF)
  tb/vectors/vec_meta.txt, vec_trace.csv (mọi giá trị trung gian, thập phân có dấu)
  sw/bench_vectors.h : 64 bước vòng kín đầu tiên của 3 trục cho firmware benchmark

Trạng thái (I, D, y_prev, e_prev, FIRST) giữ nguyên giữa các bước; chỉ SOFT_RST và PRESET_I
can thiệp. TB nạp lại cấu hình mỗi bước (ghi cùng giá trị là vô hại).

Không có ca CFG_ERR: Golden Model từ chối cấu hình min > max (phần cứng báo CFG_ERR và không
tính), nên không có kỳ vọng số học để so. Kiểm CFG_ERR ở tb_pid_mmio (F6).
"""
from __future__ import annotations
import sys as _sys
for _s in (_sys.stdout, _sys.stderr):
    try: _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception: pass

import csv
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np  # noqa: E402
from fixed import INT32_MAX, INT32_MIN, from_hex32, from_q, to_hex32, to_q  # noqa: E402
from pid_fixed import VERSION, PidExt, PidFixedCfg, PidFixedChannel  # noqa: E402
from plant import DEFAULT_AXES, RateAxis  # noqa: E402
from run_w1_step import GAINS  # noqa: E402

SEED = 20261105
ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "tb" / "vectors"
CSV_CL = ROOT / "results" / "w2_closed_loop_fixed.csv"
TS = 1e-3
CFG_W, IN_W, EXP_W = 10, 2, 5
CFGX_W, INX_W, EXPX_W = 14, 2, 6
AXES = ("roll", "pitch", "yaw")


def nominal_cfg(axis: str = "roll", **over) -> PidFixedCfg:
    c = PidFixedCfg.from_gains(GAINS[axis], TS)
    for k, v in over.items():
        setattr(c, k, v)
    return c


def cfg_words(c: PidFixedCfg, aw: bool, dmeas: bool, rst: bool, preset) -> list[int]:
    ctrl = int(rst) | (int(aw) << 1) | (int(dmeas) << 2) | (int(preset is not None) << 3)
    return [ctrl, c.kp, c.ki_ts, c.kd_a, c.kd_b, c.out_max, c.out_min, c.i_max, c.i_min,
            preset if preset is not None else 0]


class VecWriter:
    def __init__(self) -> None:
        self.ch = PidFixedChannel(nominal_cfg())
        self.rows: list[tuple] = []

    def step(self, cfg: PidFixedCfg, r: int, y: int, tag: str, *, rst=False, preset=None,
             aw=True, dmeas=True) -> tuple[int, dict]:
        assert not cfg.cfg_err(), "vector không được chứa min > max"
        self.ch.cfg, self.ch.aw_en, self.ch.d_on_meas = cfg, aw, dmeas
        if rst:
            self.ch.reset(0)
        if preset is not None:           # ghi thanh ghi I_STATE: chỉ đổi I, không xóa D / FIRST
            self.ch.I = preset
        u, tr = self.ch.step(r, y)
        exp = [u, self.ch.I, self.ch.D, tr["P"], tr["flags"]]
        self.rows.append((cfg_words(cfg, aw, dmeas, rst, preset), [r, y], exp, tr, tag))
        return u, tr

    def write(self) -> dict[str, int]:
        OUT.mkdir(parents=True, exist_ok=True)
        with open(OUT / "vec_cfg.hex", "w", newline="\n") as fc, \
                open(OUT / "vec_in.hex", "w", newline="\n") as fi, \
                open(OUT / "vec_exp.hex", "w", newline="\n") as fe:
            for cw, iw, ew, _, _ in self.rows:
                fc.writelines(to_hex32(x) + "\n" for x in cw)
                fi.writelines(to_hex32(x) + "\n" for x in iw)
                fe.writelines(to_hex32(x) + "\n" for x in ew)
        keys = ["e", "dy", "P", "t_i", "t_da", "t_db", "D", "I_c", "pd", "v", "I_new", "u",
                "flags", "ovf_ops", "first"]
        with open(OUT / "vec_trace.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["idx", "tag", "r", "y"] + keys)
            for k, (_, iw, _, tr, tag) in enumerate(self.rows):
                w.writerow([k, tag, iw[0], iw[1]] + [int(tr[x]) for x in keys])
        tags: dict[str, int] = {}
        for *_, tag in self.rows:
            tags[tag] = tags.get(tag, 0) + 1
        with open(OUT / "vec_meta.txt", "w", newline="\n", encoding="utf-8") as f:
            f.write(f"golden_version {VERSION}\nseed {SEED}\nn_steps {len(self.rows)}\n"
                    f"cfg_words {CFG_W}\nin_words {IN_W}\nexp_words {EXP_W}\n")
            for t, n in tags.items():
                f.write(f"section {t} {n}\n")
        return tags


def directed(vw: VecWriter) -> None:
    base = nominal_cfg()
    q = to_q
    # 1. FIRST sau reset, error = 0
    vw.step(base, q(50), q(50), "d_first", rst=True)
    for _ in range(4):
        vw.step(base, q(50), q(50), "d_err0")
    # 2. input ±max
    for r, y in [(INT32_MAX, INT32_MIN), (INT32_MIN, INT32_MAX), (INT32_MAX, INT32_MAX),
                 (INT32_MIN, INT32_MIN), (q(32767), q(-32768)), (q(-2000), q(2000))]:
        vw.step(base, r, y, "d_inmax", rst=True)
        vw.step(base, r, y, "d_inmax")
    # 3. Kp = 0 ; Ki' = 0 (P-only) ; mọi hệ số = 0
    for kw in (dict(kp=0), dict(ki_ts=0), dict(kp=0, ki_ts=0, kd_a=0, kd_b=0)):
        c = nominal_cfg(**kw)
        vw.step(c, q(10), q(0), "d_coef0", rst=True)
        for k in range(5):
            vw.step(c, q(10), q(k), "d_coef0")
    # 4. tràn nhân 0x8000_0000 x 0x8000_0000 ở cả sh16 (P, t_db) và sh31 (t_i, t_da)
    c = nominal_cfg(kp=INT32_MIN, ki_ts=INT32_MIN, kd_a=INT32_MIN, kd_b=INT32_MIN)
    vw.step(c, INT32_MIN, 0, "d_mulovf", rst=True)
    vw.step(c, INT32_MIN, INT32_MAX, "d_mulovf")
    vw.step(c, 0, INT32_MIN, "d_mulovf")
    # 5. u chạm U_max, U_min (AW tắt để tách nhánh clamp đầu ra)
    for s in (+1, -1):
        vw.step(base, 0, 0, "d_usat", rst=True, aw=False)
        for _ in range(3):
            vw.step(base, q(s * 200.0), 0, "d_usat", aw=False)
    # 6. AW freeze hai chiều rồi thoát freeze
    for s in (+1, -1):
        vw.step(base, 0, 0, "d_awf", rst=True)
        for k in range(12):
            vw.step(base, q(s * 300.0), q(s * 5.0 * k), "d_awf")
        for k in range(6):
            vw.step(base, q(s * 10.0), q(s * 9.0), "d_awf")
    # 7. I chạm I_max / I_min (AW tắt, U rộng để không bão hòa đầu ra)
    c = nominal_cfg(out_max=INT32_MAX, out_min=INT32_MIN, ki_ts=to_q(0.2, 31))
    for s in (+1, -1):
        vw.step(c, 0, 0, "d_imax", rst=True, aw=False)
        for _ in range(30):
            vw.step(c, q(s * 100.0), 0, "d_imax", aw=False)
    # 8. D_SRC = 0 (D-kick) và D_SRC = 1, setpoint nhảy bậc
    for dmeas in (False, True):
        vw.step(base, 0, 0, "d_dsrc", rst=True, dmeas=dmeas)
        for k in range(8):
            vw.step(base, q(50.0) if k >= 2 else 0, q(k * 1.5), "d_dsrc", dmeas=dmeas)
    # 9. preset I (bumpless), kể cả ngay sau SOFT_RST
    vw.step(base, 0, 0, "d_preset", rst=True, preset=q(150.0))
    vw.step(base, q(5), q(4), "d_preset", preset=q(-37.25))
    vw.step(base, q(5), q(4), "d_preset")
    # 10. tie làm tròn: Kp·e có 16 bit thấp đúng 0x8000, dương và âm
    c = nominal_cfg(kp=1, out_max=INT32_MAX, out_min=INT32_MIN)
    for e in (0x8000, -0x8000, 0x18000, -0x18000):
        vw.step(c, e, 0, "d_tie", rst=True, aw=False)


def rand_cfg(rnd: random.Random, wild: bool) -> PidFixedCfg:
    if wild:
        R = lambda: rnd.randint(INT32_MIN, INT32_MAX)  # noqa: E731
        om, on = sorted((R(), R()))
        im, in_ = sorted((R(), R()))
        return PidFixedCfg(kp=R(), ki_ts=R(), kd_a=R(), kd_b=R(), out_max=on, out_min=om,
                           i_max=in_, i_min=im)
    um = rnd.uniform(50, 1000)
    im = rnd.uniform(10, um)
    return PidFixedCfg(kp=to_q(rnd.uniform(0, 30)), ki_ts=to_q(rnd.uniform(0, 0.1), 31),
                       kd_a=to_q(rnd.uniform(0, 0.999), 31), kd_b=to_q(rnd.uniform(0, 70)),
                       out_max=to_q(um), out_min=to_q(-um), i_max=to_q(im), i_min=to_q(-im))


def random_steps(vw: VecWriter, n_total: int = 10000) -> None:
    rnd = random.Random(SEED)
    done = 0
    while done < n_total:
        wild = rnd.random() < 0.05
        cfg = rand_cfg(rnd, wild)
        aw, dm = rnd.random() < 0.8, rnd.random() < 0.8
        for k in range(min(rnd.randint(5, 40), n_total - done)):
            if wild or rnd.random() < 0.05:
                r, y = rnd.randint(INT32_MIN, INT32_MAX), rnd.randint(INT32_MIN, INT32_MAX)
            else:
                r, y = to_q(rnd.uniform(-2000, 2000)), to_q(rnd.uniform(-2000, 2000))
            rst = (k == 0 and rnd.random() < 0.5) or rnd.random() < 0.01
            pre = to_q(rnd.uniform(-400, 400)) if rnd.random() < 0.02 else None
            vw.step(cfg, r, y, "rand_wild" if wild else "rand", rst=rst, preset=pre, aw=aw, dmeas=dm)
            done += 1


def closed_loop(vw: VecWriter) -> dict[str, list[tuple[int, int, int]]]:
    """(r, y) từ results/w2_closed_loop_fixed.csv (vòng kín 3 trục của Tuần 2) và kiểm Golden
    v1.0 tái tạo đúng cột u của file đó — bằng chứng Golden không đổi hành vi so với v0.9."""
    seqs: dict[str, list[tuple[int, int, int]]] = {a: [] for a in AXES}
    for row in csv.DictReader(open(CSV_CL, newline="", encoding="utf-8")):
        a = row["axis"]
        cfg = nominal_cfg(a)
        r, y = from_hex32(row["r"]), from_hex32(row["y"])
        u, _ = vw.step(cfg, r, y, f"cl_{a}", rst=(row["k"] == "0"))
        assert u == from_hex32(row["u"]), f"{a} k={row['k']}: Golden {u} != CSV {row['u']}"
        seqs[a].append((r, y, u))
    return seqs


def write_bench_header(seqs, n: int = 64) -> None:
    path = ROOT / "sw" / "bench_vectors.h"
    path.parent.mkdir(parents=True, exist_ok=True)
    hx = lambda v: f"(int32_t)0x{v & 0xFFFFFFFF:08x}"  # noqa: E731
    L = ["/* Sinh tự động bởi model/gen_vectors.py — KHÔNG sửa tay. 64 bước đầu của vòng kín",
         " * Tuần 2 (3 trục, có bậc setpoint ở bước 50), đúng chuỗi từ reset (FIRST ở bước 0). */",
         "#ifndef BENCH_VECTORS_H", "#define BENCH_VECTORS_H", "#include <stdint.h>",
         f"#define BV_N {n}", "",
         "/* cấu hình mỗi trục: kp, ki_ts(Q1.31), kd_a(Q1.31), kd_b, out_max, out_min, i_max, i_min */",
         "static const int32_t bv_cfg[3][8] = {"]
    for a in AXES:
        c = nominal_cfg(a)
        L.append("    {" + ", ".join(hx(v) for v in (c.kp, c.ki_ts, c.kd_a, c.kd_b, c.out_max,
                                                    c.out_min, c.i_max, c.i_min)) + "},")
    L.append("};")
    for name, idx in (("r", 0), ("y", 1), ("u", 2)):
        L.append(f"static const int32_t bv_{name}[BV_N][3] = {{")
        for k in range(n):
            L.append("    {" + ", ".join(hx(seqs[a][k][idx]) for a in AXES) + "},")
        L.append("};")
    L += ["", "#endif", ""]
    path.write_text("\n".join(L), encoding="utf-8", newline="\n")


# ==============================================================================
# Vector v1.1 (vecx_*)
# ==============================================================================
def cfgx_words(c: PidFixedCfg, aw: bool, dmeas: bool, rst: bool, preset_i,
               spw: bool, ff_en: bool, slew: bool, preset_u,
               beta: int, slew_r: int, ff: int) -> list[int]:
    ctrl = (int(rst) | (int(aw) << 1) | (int(dmeas) << 2) | (int(preset_i is not None) << 3)
            | (int(spw) << 4) | (int(ff_en) << 5) | (int(slew) << 6) | (int(preset_u is not None) << 7))
    return [ctrl, c.kp, c.ki_ts, c.kd_a, c.kd_b, c.out_max, c.out_min, c.i_max, c.i_min,
            preset_i if preset_i is not None else 0,
            beta, slew_r, ff,
            preset_u if preset_u is not None else 0]


class VecXWriter:
    def __init__(self) -> None:
        self.ch = PidFixedChannel(nominal_cfg())
        self.rows: list[tuple] = []

    def step(self, cfg: PidFixedCfg, r: int, y: int, tag: str, *,
             rst=False, preset_i=None, preset_u=None,
             aw=True, dmeas=True,
             spw=False, ff_en=False, slew=False,
             beta=1 << 16, slew_r=0, ff=0) -> tuple[int, dict]:
        self.ch.cfg = cfg
        self.ch.aw_en = aw
        self.ch.d_on_meas = dmeas
        self.ch.ext = PidExt(spw_en=spw, ff_en=ff_en, slew_en=slew, beta=beta, ff=ff, slew_r=slew_r)
        assert not self.ch.cfg.cfg_err(), "vector không được chứa min > max"
        assert not self.ch.ext.cfg_err(), "vector không được chứa slew_r < 0 khi slew_en"
        if rst:
            self.ch.reset(0)
        if preset_i is not None:
            self.ch.I = preset_i
        if preset_u is not None:
            self.ch.u_prev = preset_u
        u, tr = self.ch.step(r, y)
        exp = [u, self.ch.I, self.ch.D, tr["P"], tr["flags"], self.ch.u_prev]
        cw = cfgx_words(cfg, aw, dmeas, rst, preset_i, spw, ff_en, slew, preset_u, beta, slew_r, ff)
        self.rows.append((cw, [r, y], exp, tr, tag))
        return u, tr

    def write(self) -> dict[str, int]:
        OUT.mkdir(parents=True, exist_ok=True)
        with open(OUT / "vecx_cfg.hex", "w", newline="\n") as fc, \
                open(OUT / "vecx_in.hex", "w", newline="\n") as fi, \
                open(OUT / "vecx_exp.hex", "w", newline="\n") as fe:
            for cw, iw, ew, _, _ in self.rows:
                fc.writelines(to_hex32(x) + "\n" for x in cw)
                fi.writelines(to_hex32(x) + "\n" for x in iw)
                fe.writelines(to_hex32(x) + "\n" for x in ew)
        tags: dict[str, int] = {}
        for *_, tag in self.rows:
            tags[tag] = tags.get(tag, 0) + 1
        with open(OUT / "vecx_meta.txt", "w", newline="\n", encoding="utf-8") as f:
            f.write(f"golden_version {VERSION}\nseed {SEED}\nn_steps {len(self.rows)}\n"
                    f"cfg_words {CFGX_W}\nin_words {INX_W}\nexp_words {EXPX_W}\n")
            for t, n in tags.items():
                f.write(f"section {t} {n}\n")
        return tags


def directed_x(vwx: VecXWriter) -> None:
    base = nominal_cfg()
    q = to_q

    # 1. Mỗi tính năng riêng lẻ
    # SPW only
    vwx.step(base, q(10), q(5), "dx_spw", spw=True, beta=q(1.2), rst=True)
    for k in range(25):
        vwx.step(base, q(10 + k), q(5 + k * 0.5), "dx_spw", spw=True, beta=q(1.2))
    # FF only
    vwx.step(base, q(10), q(5), "dx_ff", ff_en=True, ff=q(20.0), rst=True)
    for k in range(25):
        vwx.step(base, q(10), q(5 + k * 0.2), "dx_ff", ff_en=True, ff=q(-15.0 + k * 1.5))
    # SLEW only
    vwx.step(base, q(10), q(0), "dx_slew", slew=True, slew_r=q(5.0), rst=True)
    for k in range(25):
        vwx.step(base, q(50), q(0), "dx_slew", slew=True, slew_r=q(5.0))

    # 2. Mọi tổ hợp 3 bit (8 tổ hợp)
    for comb in range(8):
        spw = bool(comb & 1)
        ff_en = bool(comb & 2)
        slew = bool(comb & 4)
        tag = f"dx_comb_{comb}"
        vwx.step(base, q(20), q(0), tag, spw=spw, ff_en=ff_en, slew=slew,
                 beta=q(1.1), ff=q(10.0), slew_r=q(8.0), rst=True)
        for k in range(20):
            vwx.step(base, q(20 + k * 2), q(k), tag, spw=spw, ff_en=ff_en, slew=slew,
                     beta=q(1.1), ff=q(10.0), slew_r=q(8.0))

    # 3. BETA = 0, 0.5, 1.0, 2.0
    for b in (0.0, 0.5, 1.0, 2.0):
        tag = f"dx_beta_{int(b * 10)}"
        beta_q = q(b)
        vwx.step(base, q(30), q(10), tag, spw=True, beta=beta_q, rst=True)
        for k in range(20):
            vwx.step(base, q(30), q(10 + k), tag, spw=True, beta=beta_q)

    # 4. FF đẩy u tới bão hòa hai phía và đổi quyết định anti-windup
    vwx.step(base, 0, 0, "dx_ff_sat_pos", rst=True, ff_en=True, ff=q(400.0))
    for _ in range(12):
        vwx.step(base, q(100.0), 0, "dx_ff_sat_pos", ff_en=True, ff=q(400.0))
    vwx.step(base, 0, 0, "dx_ff_sat_neg", rst=True, ff_en=True, ff=q(-400.0))
    for _ in range(12):
        vwx.step(base, q(-100.0), 0, "dx_ff_sat_neg", ff_en=True, ff=q(-400.0))
    vwx.step(base, 0, 0, "dx_ff_aw_trig", rst=True, aw=True, ff_en=True, ff=q(350.0))
    for _ in range(12):
        vwx.step(base, q(40.0), 0, "dx_ff_aw_trig", aw=True, ff_en=True, ff=q(350.0))
    vwx.step(base, 0, 0, "dx_ff_aw_untrig", rst=True, aw=True, ff_en=True, ff=q(-350.0))
    for _ in range(12):
        vwx.step(base, q(100.0), 0, "dx_ff_aw_untrig", aw=True, ff_en=True, ff=q(-350.0))

    # 5. Slew cắt cả hai chiều, SLEW_R = 0, bước FIRST không bị cắt, preset U_PREV
    vwx.step(base, 0, 0, "dx_slew_pos", rst=True, slew=True, slew_r=q(3.0))
    for _ in range(20):
        vwx.step(base, q(100.0), 0, "dx_slew_pos", slew=True, slew_r=q(3.0))
    vwx.step(base, 0, 0, "dx_slew_neg", rst=True, slew=True, slew_r=q(3.0))
    for _ in range(20):
        vwx.step(base, q(-100.0), 0, "dx_slew_neg", slew=True, slew_r=q(3.0))
    vwx.step(base, q(10.0), 0, "dx_slew_zero", rst=True, slew=True, slew_r=0)
    for _ in range(12):
        vwx.step(base, q(50.0), 0, "dx_slew_zero", slew=True, slew_r=0)
    vwx.step(base, q(80.0), 0, "dx_slew_first", rst=True, slew=True, slew_r=q(1.0))
    for _ in range(10):
        vwx.step(base, q(80.0), 0, "dx_slew_first", slew=True, slew_r=q(1.0))
    vwx.step(base, 0, 0, "dx_slew_preset", rst=True, preset_u=q(50.0))
    vwx.step(base, q(100.0), 0, "dx_slew_preset", slew=True, slew_r=q(4.0))
    for _ in range(10):
        vwx.step(base, q(100.0), 0, "dx_slew_preset", slew=True, slew_r=q(4.0))

    # 6. Tràn ở rw / e_p / pdf / s_lo / s_hi (cờ OVF)
    vwx.step(base, INT32_MAX, 0, "dx_ovf_rw", rst=True, spw=True, beta=INT32_MAX)
    vwx.step(base, INT32_MAX, INT32_MIN, "dx_ovf_ep", rst=True, spw=True, beta=q(1.0))
    c_big_p = nominal_cfg(kp=INT32_MAX)
    vwx.step(c_big_p, q(100.0), 0, "dx_ovf_pdf", rst=True, ff_en=True, ff=INT32_MAX)
    vwx.step(base, 0, 0, "dx_ovf_slo", rst=True, preset_u=INT32_MIN)
    vwx.step(base, 0, 0, "dx_ovf_slo", slew=True, slew_r=INT32_MAX)
    vwx.step(base, 0, 0, "dx_ovf_shi", rst=True, preset_u=INT32_MAX)
    vwx.step(base, 0, 0, "dx_ovf_shi", slew=True, slew_r=INT32_MAX)


def random_x_steps(vwx: VecXWriter, n_total: int = 5000) -> None:
    rnd = random.Random(SEED + 2026)
    done = 0
    while done < n_total:
        wild = rnd.random() < 0.05
        cfg = rand_cfg(rnd, wild)
        aw, dm = rnd.random() < 0.8, rnd.random() < 0.8
        spw = rnd.random() < 0.5
        ff_en = rnd.random() < 0.5
        slew = rnd.random() < 0.5
        beta = rnd.randint(INT32_MIN, INT32_MAX) if wild else to_q(rnd.uniform(-3.0, 3.0))
        slew_r = abs(rnd.randint(0, INT32_MAX)) if wild else to_q(rnd.uniform(0, 100.0))
        ff = rnd.randint(INT32_MIN, INT32_MAX) if wild else to_q(rnd.uniform(-300.0, 300.0))
        for k in range(min(rnd.randint(5, 30), n_total - done)):
            if wild or rnd.random() < 0.05:
                r, y = rnd.randint(INT32_MIN, INT32_MAX), rnd.randint(INT32_MIN, INT32_MAX)
            else:
                r, y = to_q(rnd.uniform(-1000, 1000)), to_q(rnd.uniform(-1000, 1000))
            rst = (k == 0 and rnd.random() < 0.5) or rnd.random() < 0.01
            pre_i = to_q(rnd.uniform(-200, 200)) if rnd.random() < 0.02 else None
            pre_u = to_q(rnd.uniform(-300, 300)) if rnd.random() < 0.02 else None
            vwx.step(cfg, r, y, "randx_wild" if wild else "randx", rst=rst,
                     preset_i=pre_i, preset_u=pre_u, aw=aw, dmeas=dm,
                     spw=spw, ff_en=ff_en, slew=slew, beta=beta, slew_r=slew_r, ff=ff)
            done += 1


def closed_loop_x(vwx: VecXWriter, n_per_axis: int = 1000) -> None:
    q = to_q
    for i, axis in enumerate(AXES):
        plant = RateAxis(DEFAULT_AXES[axis], rng=np.random.default_rng(SEED + 100 + i))
        plant.reset()
        cfg = nominal_cfg(axis)
        beta = q(1.05)
        slew_r = q(20.0)
        ff = q(0.0)
        for k in range(n_per_axis):
            r_deg = 50.0 if (100 <= k < 600) else 0.0
            meas_deg = plant.measure(noise=True)
            r = q(r_deg)
            y = q(meas_deg)
            u_int, _ = vwx.step(cfg, r, y, f"cl_x_{axis}", rst=(k == 0),
                                spw=True, ff_en=True, slew=True,
                                beta=beta, slew_r=slew_r, ff=ff)
            u_float = from_q(u_int)
            plant.step(u_float, TS)


def main() -> None:
    vw = VecWriter()
    directed(vw)
    random_steps(vw)
    seqs = closed_loop(vw)
    tags = vw.write()
    write_bench_header(seqs)
    print(f"{len(vw.rows)} bước v1.0 -> {OUT}")
    for t, n in tags.items():
        print(f"  {t:10s} {n}")

    vwx = VecXWriter()
    directed_x(vwx)
    random_x_steps(vwx)
    closed_loop_x(vwx)
    tags_x = vwx.write()
    print(f"{len(vwx.rows)} bước v1.1 -> {OUT}")
    for t, n in tags_x.items():
        print(f"  {t:10s} {n}")


if __name__ == "__main__":
    main()
