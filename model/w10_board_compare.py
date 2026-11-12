"""w10_board_compare.py — so kết quả board (Tuần 10) với mô phỏng RTL (Tuần 3, 8, 9).

    python model/w10_board_compare.py

Board và ModelSim chạy cùng RTL, cùng firmware và cùng bộ nhớ on-chip 1 chu kỳ, nên kỳ vọng TRÙNG KHÍT:
  F7       results/w8_hw_loop.csv        ↔ results/w10_board_hw_loop.csv          (chu kỳ min/mean/max, err)
  SW base  results/w3_sw_baseline.csv    ↔ results/w10_board_sw_baseline.csv      (biến thể int64, shift-add)
  HIL      hil/logs/<id>_sim.csv         ↔ hil/logs/<id>_fpga.csv                 (r, y, u từng bước)
Khác biệt về chu kỳ nghĩa là mô phỏng không mô tả đúng phần cứng (ví dụ timing không đạt, khởi tạo bộ nhớ);
khác biệt u trên board đã bị chính hil_host.py đếm (REQ-07). Mục chưa có file board được ghi "chưa đo".
Ra: results/w10_board_vs_sim.csv. Thoát mã 1 nếu có mục đã đo mà khác.
"""
from __future__ import annotations

import sys as _sys
for _s in (_sys.stdout, _sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

import csv
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RES = ROOT / "results"
LOGS = ROOT / "hil" / "logs"
AXES = ("roll", "pitch", "yaw")


def read(p: Path) -> list[dict]:
    with open(p, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def cmp_table(name: str, sim_p: Path, brd_p: Path, keys: tuple[str, ...], skip_f32: bool = False) -> list[dict]:
    if not brd_p.exists():
        return [{"item": name, "what": brd_p.name, "sim": "", "board": "", "verdict": "chưa đo"}]
    if not sim_p.exists():
        return [{"item": name, "what": sim_p.name, "sim": "thiếu", "board": "", "verdict": "thiếu mô phỏng"}]
    sim = {r["bench"]: r for r in read(sim_p)}
    out = []
    for r in read(brd_p):
        b = r["bench"]
        if skip_f32 and b.endswith("_F32"):
            continue
        s = sim.get(b)
        if s is None:
            out.append({"item": name, "what": b, "sim": "không có", "board": "", "verdict": "bỏ qua"})
            continue
        sv = "/".join(str(s[k]) for k in keys)
        bv = "/".join(str(r[k]) for k in keys)
        out.append({"item": name, "what": f"{b} ({'/'.join(keys)})", "sim": sv, "board": bv,
                    "verdict": "TRÙNG" if sv == bv else "KHÁC"})
    return out


def cmp_hil() -> list[dict]:
    out = []
    keys = [f"{p}_{a}" for a in AXES for p in ("r", "y", "u")]
    for sim_p in sorted(LOGS.glob("*_sim.csv")):
        sid = sim_p.name[:-len("_sim.csv")]
        brd_p = LOGS / f"{sid}_fpga.csv"
        if not brd_p.exists():
            out.append({"item": "HIL", "what": sid, "sim": "", "board": "", "verdict": "chưa đo"})
            continue
        a, b = read(sim_p), read(brd_p)
        n = min(len(a), len(b))
        bad = [i for i in range(n) if any(a[i][k] != b[i][k] for k in keys)]
        cyc = sorted({r["cyc"] for r in b if r.get("cyc")})
        ok = not bad and len(a) == len(b)
        out.append({"item": "HIL", "what": f"{sid}: r/y/u từng bước; CYC board {','.join(cyc)}",
                    "sim": f"{len(a)} bước", "board": f"{len(b)} bước, {len(bad)} bước khác"
                    + (f" (đầu tiên k={a[bad[0]]['k']})" if bad else ""),
                    "verdict": "TRÙNG" if ok else "KHÁC"})
    return out


def main() -> int:
    rows = []
    rows += cmp_table("F7 (pid_test.c)", RES / "w8_hw_loop.csv", RES / "w10_board_hw_loop.csv",
                      ("cycles_min", "cycles_mean", "cycles_max", "selfcheck_err"))
    rows += cmp_table("SW baseline", RES / "w3_sw_baseline.csv", RES / "w10_board_sw_baseline.csv",
                      ("cycles_min", "cycles_mean", "cycles_max", "selfcheck_err"), skip_f32=True)
    rows += cmp_hil()
    out = RES / "w10_board_vs_sim.csv"
    with open(out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["item", "what", "sim", "board", "verdict"])
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(f"{r['verdict']:<14} {r['item']:<16} {r['what']:<50} {r['sim']:<22} {r['board']}")
    measured = [r for r in rows if r["verdict"] in ("TRÙNG", "KHÁC")]
    bad = [r for r in measured if r["verdict"] == "KHÁC"]
    print(f"→ {out.relative_to(ROOT)}: {len(measured)} mục đã đo trên board, {len(bad)} khác mô phỏng")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
