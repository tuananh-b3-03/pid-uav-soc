"""gen_core_vectors.py — vector phụ cho tb_pid_core (Tuần 6), sinh từ tb/vectors/vec_trace.csv và vec_meta.txt.

    python model/gen_core_vectors.py          # cần đã chạy model/gen_vectors.py (vec_trace.csv)

Ra:
  tb/vectors/vec_wr.hex  : 12 word / bước = 12 thanh ghi làm việc theo TRACE_KEYS của Golden
                           (e dy P t_i t_da t_db D I_c pd v I_new u), two's complement hex
  tb/vectors/vec_sec.hex : 5 word: số bước N, chỉ số bắt đầu của cl_roll, cl_pitch, cl_yaw, độ dài mỗi đoạn vòng kín

vec_cfg/vec_in/vec_exp.hex đã có từ Tuần 3 (gen_vectors.py) và được tb_pid_core dùng nguyên.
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

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fixed import to_hex32  # noqa: E402
from pid_fixed import TRACE_KEYS  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
VEC = ROOT / "tb" / "vectors"


def main() -> None:
    trace_p, meta_p = VEC / "vec_trace.csv", VEC / "vec_meta.txt"
    if not trace_p.exists():
        raise SystemExit("Thiếu tb/vectors/vec_trace.csv — chạy `python model/gen_vectors.py` trước")
    meta = dict(l.split(None, 1) for l in meta_p.read_text().splitlines() if l and not l.startswith("section"))
    n = int(meta["n_steps"])
    sections, pos = {}, 0
    for line in meta_p.read_text().splitlines():
        p = line.split()
        if p and p[0] == "section":
            sections[p[1]] = (pos, int(p[2]))
            pos += int(p[2])
    assert pos == n, (pos, n)
    starts = [sections[f"cl_{a}"][0] for a in ("roll", "pitch", "yaw")]
    lens = {sections[f"cl_{a}"][1] for a in ("roll", "pitch", "yaw")}
    assert len(lens) == 1, lens

    words = []
    with open(trace_p, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == n, (len(rows), n)
    for r in rows:
        words += [to_hex32(int(r[k])) for k in TRACE_KEYS]
    (VEC / "vec_wr.hex").write_text("\n".join(words) + "\n", encoding="ascii", newline="\n")
    sec = [n] + starts + [lens.pop()]
    (VEC / "vec_sec.hex").write_text("\n".join(to_hex32(x) for x in sec) + "\n", encoding="ascii", newline="\n")
    print(f"tb/vectors/vec_wr.hex: {n} bước × {len(TRACE_KEYS)} thanh ghi; vec_sec.hex: N={n}, cl_start={starts}, "
          f"cl_len={sec[-1]}")


if __name__ == "__main__":
    main()
