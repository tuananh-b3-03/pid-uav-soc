"""gen_unit_vectors.py — vector cho testbench đơn vị Tuần 5 (vplan F1–F3), kỳ vọng từ model/fixed.py.

    python model/gen_unit_vectors.py          # → tb/vectors/{qmul,satadd,clamp}_vec.hex + unit_meta.txt

Định dạng (mỗi dòng một word 32-bit hex, đọc bằng $readmemh): word 0 = số vector N, sau đó 5 word / vector:
    qmul_vec.hex   : a, b, sh31 (0 → shift 16, 1 → shift 31), y, ovf
    satadd_vec.hex : a, b, sub (0 → a + b, 1 → a − b),        y, ovf
    clamp_vec.hex  : x, lo, hi,                               y, flags (bit0 lt = x < lo, bit1 gt = x > hi)

Ngoài việc ghi vector, script còn chạy MÔ HÌNH PHƯƠNG TRÌNH BIT của RTL (rtl_* bên dưới, viết đúng như
rtl/pid/*.v: lát bit, mở rộng dấu 33/64 bit, luật tràn) trên mọi vector và so với fixed.py. Nếu phương trình
trong RTL sai (lát bit, điều kiện tràn), script dừng ngay, trước cả khi chạy ModelSim.
"""
from __future__ import annotations

import sys as _sys
for _s in (_sys.stdout, _sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fixed import INT32_MAX, INT32_MIN, clamp, q_add, q_mul, q_sub, to_hex32, to_q  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "tb" / "vectors"
SEED = 20261112
N_RAND_MUL = 100_000          # mỗi shift (vplan F1)
N_RAND_ADD = 50_000           # mỗi phép (cộng / trừ)
N_RAND_CLAMP = 50_000
M64 = (1 << 64) - 1
M33 = (1 << 33) - 1
ONE = 1 << 16

EDGES = sorted({0, 1, -1, 2, -2, 3, -3, 0x7FFF, 0x8000, 0x8001, -0x7FFF, -0x8000, -0x8001, 0xFFFF, ONE, -ONE,
                ONE + 1, 0x3FFFFFFF, 0x40000000, -0x40000000, -0x3FFFFFFF, 0x7FFFFFFE, INT32_MAX, INT32_MIN,
                INT32_MIN + 1, 0x55555555, -0x55555556, 0x0000B505, 0x00B504F3, to_q(181.0), to_q(182.0),
                to_q(-181.0), to_q(0.999, 31), to_q(30000.0), to_q(-30000.0)})


# ------------------------------------------------------------------------------------------------
# Mô hình phương trình bit của RTL (giống từng dòng assign trong rtl/pid/*.v)
# ------------------------------------------------------------------------------------------------
def bits(x: int, hi: int, lo: int) -> int:
    return (x >> lo) & ((1 << (hi - lo + 1)) - 1)


def u32(x: int) -> int:
    return x & 0xFFFFFFFF


def rtl_q_mul(a: int, b: int, sh31: int) -> tuple[int, int]:
    """q_mul.v: p_q = a*b (64 bit có dấu); r = p_q + rnd; fit16 = r[63:47] toàn 0/1; fit31 = r[63] == r[62]."""
    p = (a * b) & M64
    rnd = 0x4000_0000 if sh31 else 0x8000
    r = (p + rnd) & M64
    if sh31:
        fit = bits(r, 63, 63) == bits(r, 62, 62)
        y_sh = bits(r, 62, 31)
    else:
        top = bits(r, 63, 47)
        fit = top == 0 or top == (1 << 17) - 1
        y_sh = bits(r, 47, 16)
    y_sat = 0x8000_0000 if bits(r, 63, 63) else 0x7FFF_FFFF
    return (y_sh if fit else y_sat), int(not fit)


def rtl_sat_addsub(a: int, b: int, sub: int) -> tuple[int, int]:
    """sat_addsub.v: s = {a[31],a} ± {b[31],b} (33 bit); ovf = s[32] ^ s[31]."""
    ax, bx = a & M33, b & M33               # mở rộng dấu lên 33 bit (two's complement)
    s = (ax - bx if sub else ax + bx) & M33
    ovf = bits(s, 32, 32) ^ bits(s, 31, 31)
    y = (0x8000_0000 if bits(s, 32, 32) else 0x7FFF_FFFF) if ovf else bits(s, 31, 0)
    return y, ovf


def rtl_clamp(x: int, lo: int, hi: int) -> tuple[int, int]:
    """clamp_cmp.v: lt = x < lo, gt = x > hi (có dấu); y = lt ? lo : gt ? hi : x."""
    lt, gt = int(x < lo), int(x > hi)
    y = lo if lt else (hi if gt else x)
    return u32(y), lt | (gt << 1)


# ------------------------------------------------------------------------------------------------
def rand_val(rng: random.Random) -> int:
    """Phân bố trộn: giá trị Q16.16 thực tế, toàn dải int32, cực trị."""
    k = rng.random()
    if k < 0.40:
        return rng.randint(-to_q(2000.0), to_q(2000.0))
    if k < 0.85:
        return rng.randint(INT32_MIN, INT32_MAX)
    if k < 0.95:
        return rng.choice((INT32_MIN, INT32_MAX, INT32_MIN + 1, INT32_MAX - 1, 0, 1, -1))
    return rng.randint(-(1 << 20), 1 << 20)


def gen_qmul(rng: random.Random) -> list[tuple]:
    v = [(a, b, s) for s in (0, 1) for a in EDGES for b in EDGES]
    # tie làm tròn chính xác: tích có phần bị bỏ đúng bằng 2^(sh−1)
    for _ in range(2000):
        m, o = rng.randint(-5000, 5000) | 1, rng.randint(-(1 << 14), 1 << 14) | 1
        v.append((m << 15, o, 0))                       # a·b = odd · 2^15
        k = rng.randint(0, 30)                          # a·b = odd · 2^30, chia 2^k / 2^(30−k)
        a = (rng.randint(-(1 << (30 - k)), (1 << (30 - k)) - 1) | 1) << k
        b = (rng.randint(-(1 << k), (1 << k) - 1) | 1) << (30 - k)
        v.append((max(INT32_MIN, min(INT32_MAX, a)), max(INT32_MIN, min(INT32_MAX, b)), 1))
    for s in (0, 1):
        for _ in range(N_RAND_MUL):
            a = rng.randint(0, INT32_MAX) if (s and rng.random() < 0.5) else rand_val(rng)  # Q1.31 hệ số [0, 1)
            v.append((a, rand_val(rng), s))
    out = []
    for a, b, s in v:
        y, ov = q_mul(a, b, 31 if s else 16)
        ry, rov = rtl_q_mul(a, b, s)
        assert (u32(y), int(ov)) == (ry, rov), f"phương trình RTL q_mul sai: a={a} b={b} sh31={s}"
        out.append((a, b, s, y, int(ov)))
    return out


def gen_satadd(rng: random.Random) -> list[tuple]:
    v = [(a, b, s) for s in (0, 1) for a in EDGES for b in EDGES]
    for s in (0, 1):
        v += [(rand_val(rng), rand_val(rng), s) for _ in range(N_RAND_ADD)]
    out = []
    for a, b, s in v:
        y, ov = (q_sub if s else q_add)(a, b)
        assert (u32(y), int(ov)) == rtl_sat_addsub(a, b, s), f"phương trình RTL sat_addsub sai: {a} {b} {s}"
        out.append((a, b, s, y, int(ov)))
    return out


def gen_clamp(rng: random.Random) -> list[tuple]:
    v = []
    for x in EDGES:
        for lo in EDGES:
            for hi in (lo, lo + 1 if lo < INT32_MAX else lo, INT32_MAX):
                v.append((x, lo, hi))
    for _ in range(N_RAND_CLAMP):
        lo, hi = sorted((rand_val(rng), rand_val(rng)))
        k = rng.random()
        x = lo if k < 0.05 else hi if k < 0.10 else lo - 1 if k < 0.13 and lo > INT32_MIN else \
            hi + 1 if k < 0.16 and hi < INT32_MAX else rand_val(rng)
        v.append((x, lo, hi))
    out = []
    for x, lo, hi in v:
        assert lo <= hi
        y = clamp(x, lo, hi)
        fl = int(x < lo) | (int(x > hi) << 1)
        assert (u32(y), fl) == rtl_clamp(x, lo, hi)
        out.append((x, lo, hi, y, fl))
    return out


def write(name: str, rows: list[tuple]) -> None:
    lines = [to_hex32(len(rows))]
    for r in rows:
        lines += [to_hex32(w) for w in r]
    (OUT / name).write_text("\n".join(lines) + "\n", encoding="ascii", newline="\n")
    print(f"  tb/vectors/{name}: {len(rows)} vector")


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    rng = random.Random(SEED)
    print("Sinh vector đơn vị (kỳ vọng = fixed.py; phương trình bit RTL đã đối chiếu):")
    q, s, c = gen_qmul(rng), gen_satadd(rng), gen_clamp(rng)
    write("qmul_vec.hex", q)
    write("satadd_vec.hex", s)
    write("clamp_vec.hex", c)
    cov = {
        "qmul_ovf": sum(r[4] for r in q), "qmul_sh31": sum(r[2] for r in q),
        "satadd_ovf": sum(r[4] for r in s), "clamp_lt": sum(r[4] & 1 for r in c), "clamp_gt": sum(r[4] >> 1 for r in c),
    }
    meta = [f"seed {SEED}", f"qmul {len(q)}", f"satadd {len(s)}", f"clamp {len(c)}"] + [f"{k} {v}" for k, v in cov.items()]
    (OUT / "unit_meta.txt").write_text("\n".join(meta) + "\n", encoding="ascii", newline="\n")
    print("  " + ", ".join(f"{k} {v}" for k, v in cov.items()))


if __name__ == "__main__":
    main()
