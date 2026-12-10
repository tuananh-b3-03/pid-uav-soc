"""w10_ledtest.py — đối chiếu kết quả ảnh `ledtest` (sw/ledtest.c) với giá trị kỳ vọng.

Hai nguồn số liệu:

  python model/w10_ledtest.py --log tb/transcript            # dòng "LEDTEST,..." từ ModelSim hoặc UART
  python model/w10_ledtest.py --set id_lo=0x4411 id_hi=0x5049 cyc3=42 cyc1=14 hw3_min=69 hw3_max=69 \
                                    hw1_min=26 hw1_max=26 total=0 magic=0xA55A      # giá trị đọc từ LEDR

Tên mục (cùng thứ tự SW[3:0] của ledtest.c): id_lo id_hi cyc3 cyc1 hw3_min hw3_max hw1_min hw1_max
err3 err1 status_err cyc_bad ovh n total magic. Mục nào không đưa vào thì bỏ qua (in "—").
Giá trị kỳ vọng: ID 0x50494411, CYCLE_LAST 42 / 14, HW3 và HW1 lấy từ results/w8_hw_loop.csv (ModelSim, F7)
nếu có, các số đếm lỗi = 0, n = 64, magic = 0xA55A.

Kết quả ghi results/w10_board_ledtest.csv (nguồn board-led / board-uart) hoặc results/w10_ledtest_sim.csv (nguồn
modelsim); đổi bằng --out / --source. Thoát mã 1 nếu có mục sai.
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
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RES = ROOT / "results"

# (tên, mô tả, kỳ vọng mặc định)
ITEMS = [
    ("id_lo", "ID[15:0]", 0x4411),
    ("id_hi", "ID[31:16]", 0x5049),
    ("cyc3", "CYCLE_LAST 3 kênh", 42),
    ("cyc1", "CYCLE_LAST 1 kênh", 14),
    ("hw3_min", "HW3 nhỏ nhất (chu kỳ)", 69),
    ("hw3_max", "HW3 lớn nhất (chu kỳ)", 69),
    ("hw1_min", "HW1 nhỏ nhất (chu kỳ)", 26),
    ("hw1_max", "HW1 lớn nhất (chu kỳ)", 26),
    ("err3", "số u sai của HW3", 0),
    ("err1", "số u sai của HW1", 0),
    ("status_err", "lỗi STATUS", 0),
    ("cyc_bad", "CYCLE_LAST sai", 0),
    ("ovh", "overhead một cặp đọc bộ đếm (tham khảo)", None),
    ("n", "số bước mỗi bài", 64),
    ("total", "tổng lỗi", 0),
    ("magic", "mẫu đối chiếu LEDR", 0xA55A),
]
NAMES = [n for n, _, _ in ITEMS]
# thứ tự các số trong dòng UART: id (32 bit), rồi mục 2..14
LOG_ORDER = ["id", "cyc3", "cyc1", "hw3_min", "hw3_max", "hw1_min", "hw1_max",
             "err3", "err1", "status_err", "cyc_bad", "ovh", "n", "total"]


def expected() -> dict:
    exp = {n: e for n, _, e in ITEMS}
    f = RES / "w8_hw_loop.csv"
    if f.exists():
        with f.open(encoding="utf-8") as fh:
            for r in csv.DictReader(fh):
                if r["bench"] == "HW3":
                    exp["hw3_min"], exp["hw3_max"] = int(r["cycles_min"]), int(r["cycles_max"])
                elif r["bench"] == "HW1":
                    exp["hw1_min"], exp["hw1_max"] = int(r["cycles_min"]), int(r["cycles_max"])
    return exp


def parse_log(path: Path) -> dict:
    vals = None
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if line.startswith("#"):
            line = line[1:].strip()
        p = line.split(",")
        if p[0] == "LEDTEST" and len(p) == 1 + len(LOG_ORDER) and all(x.strip().isdigit() for x in p[1:]):
            vals = dict(zip(LOG_ORDER, (int(x) for x in p[1:])))
    if vals is None:
        raise SystemExit(f"Không thấy dòng số liệu 'LEDTEST,...' trong {path}")
    out = {"id_lo": vals["id"] & 0xFFFF, "id_hi": vals["id"] >> 16, "magic": 0xA55A}
    out.update({k: v for k, v in vals.items() if k != "id"})
    return out


def parse_set(items: list[str]) -> dict:
    out = {}
    for it in items:
        k, sep, v = it.partition("=")
        if not sep or k not in NAMES:
            raise SystemExit(f"Mục không hợp lệ '{it}': dạng tên=giá_trị, tên một trong {' '.join(NAMES)}")
        out[k] = int(v, 0)
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--log", type=Path, help="transcript ModelSim hoặc log UART có dòng LEDTEST,...")
    ap.add_argument("--set", nargs="+", metavar="tên=giá_trị", help="giá trị đọc từ LEDR")
    ap.add_argument("--source", help="nhãn nguồn (mặc định modelsim với --log, board-led với --set)")
    ap.add_argument("--out", type=Path, help="CSV kết quả")
    a = ap.parse_args()
    if bool(a.log) == bool(a.set):
        ap.error("chọn đúng một trong --log hoặc --set")

    meas = parse_log(a.log) if a.log else parse_set(a.set)
    source = a.source or ("modelsim" if a.log else "board-led")
    out = a.out or RES / ("w10_board_ledtest.csv" if source.startswith("board") else "w10_ledtest_sim.csv")
    exp = expected()

    rows, bad, missing = [], 0, []
    print(f"{'mục':<11} {'mô tả':<40} {'kỳ vọng':>9} {'đo':>9}  kết quả")
    hexed = ("id_lo", "id_hi", "magic")
    for name, desc, _ in ITEMS:
        e, m = exp[name], meas.get(name)
        if m is None:
            missing.append(name)
            ok = ""
            shown = "—"
        elif e is None:
            ok, shown = "tham khảo", str(m)
        else:
            ok = "TRÙNG" if m == e else "SAI"
            shown = str(m)
            bad += (m != e)
        if name in hexed:
            fe = "" if e is None else f"0x{e:04X}"
            shown = shown if m is None else f"0x{m:04X}"
        else:
            fe = "" if e is None else str(e)
        print(f"{name:<11} {desc:<40} {fe:>9} {shown:>9}  {ok}")
        rows.append(dict(item=name, mo_ta=desc, ky_vong="" if e is None else e,
                         do="" if m is None else m, ket_qua=ok, source=source))
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", encoding="utf-8", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"→ {out.relative_to(ROOT) if out.is_relative_to(ROOT) else out}")
    if missing:
        print("chưa có số liệu: " + " ".join(missing))
    print(f"LEDTEST ({source}): " + ("ĐẠT" if bad == 0 else f"{bad} mục SAI"))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
