"""sweep_hil.py — HIL vòng kín trên 81 plant của results/sweep_plant.csv (Tuần 11).

    python hil/sweep_hil.py --backend golden                  # 27 lần chạy × 3 trục, vài giây
    python hil/sweep_hil.py --backend sim [--plants 1 14 27]  # RTL trong ModelSim (≈ 2 phút mỗi plant)
    python hil/sweep_hil.py --backend fpga --port COM5        # board, 27 lần chạy ≈ 2 phút

Lần chạy thứ i ghép plant thứ i của mỗi trục (cùng thứ tự J × tau_m × k_u trong sweep_plant.csv) và nạp
đúng bộ gain sweep đã chọn cho plant đó (danh định hoặc tune lại) vào thanh ghi qua khung CFG — cùng phần
cứng, chỉ đổi gain. Kịch bản như sweep (step + nhiễu tải của run_w1_step.py, không nhiễu gyro), nhưng PID
là fixed-point trên thiết bị. So metric với sweep float: cho thấy lượng tử hóa không làm mất chỉ tiêu trên
toàn dải plant; với sim/fpga thêm REQ-07 (mismatch so với Golden) trên 81 plant.

Ra: results/w11_sweep_hil_<backend>.csv (một dòng mỗi trục × plant), hil/logs/S<ii>_<backend>.csv,
    results/plots/w11_sweep_hil.png (golden) — chênh lệch rise/OS/settle fixed so với float.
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
import shutil
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hil_host as H  # noqa: E402
from run_w1_step import DIST_NM, STEP_DPS, T_DIST, T_END, T_STEP, TARGET, step_metrics  # noqa: E402

SWEEP = H.ROOT / "results" / "sweep_plant.csv"
KEYS = ("rise_ms", "overshoot_pct", "settle_ms")


def load_sweep() -> dict[str, list[dict]]:
    rows = list(csv.DictReader(open(SWEEP, newline="", encoding="utf-8")))
    by = {a: [r for r in rows if r["axis"] == a] for a in H.AXES}
    n = {len(v) for v in by.values()}
    if n != {27}:
        raise SystemExit(f"{SWEEP.name}: cần 27 plant mỗi trục, có {n}")
    return by


def scenario(i: int, by: dict[str, list[dict]]) -> dict:
    axes = {}
    for a in H.AXES:
        r = by[a][i]
        axes[a] = {"plant": {"J": float(r["J"]), "tau_m": float(r["tau_m"]), "k_u": float(r["k_u"])},
                   "gains": {"kp": float(r["kp"]), "ki": float(r["ki"]), "kd": float(r["kd"])},
                   "r": [[0.0, 0.0], [T_STEP, STEP_DPS[a]]], "dist_nm": [[0.0, 0.0], [T_DIST, DIST_NM[a]]]}
    return {"id": f"S{i + 1:02d}", "title": "sweep", "t_end": T_END, "noise": False, "seed": 1,
            "metric": "none", "aw_en": [1, 1, 1], "d_on_meas": [1, 1, 1], "axes": axes}


def fixed_metrics(rows: list[dict], a: str) -> dict:
    s = H.arrays(rows, a)
    m = step_metrics({"t": s["t"], "w": s["w"], "u": s["u"]}, STEP_DPS[a])
    st = np.array([int(r["status"], 16) for r in rows])
    k = H.AXES.index(a)
    m["peak_u"] = float(np.abs(s["u"]).max())
    m["ovf_steps"] = int(((st >> (16 + k)) & 1).sum())
    return m


def fmt(v: float) -> str:
    return "inf" if not np.isfinite(v) else f"{v:.1f}"


def plot(out_rows: list[dict]) -> Path:
    import matplotlib  # noqa: PLC0415
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # noqa: PLC0415
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.grid": True, "grid.color": "#e4e4e0", "grid.linewidth": 0.6})
    col = {"roll": "#2a78d6", "pitch": "#eb6834", "yaw": "#1baf7a"}
    fig, ax = plt.subplots(1, 3, figsize=(11, 3.4), constrained_layout=True)
    for j, (k, lbl) in enumerate((("rise_ms", "rise (ms)"), ("overshoot_pct", "vọt lố (%)"),
                                  ("settle_ms", "settle ±5 % (ms)"))):
        for a in H.AXES:
            pts = [(float(r[f"{k}_float"]), float(r[f"{k}_fixed"])) for r in out_rows if r["axis"] == a
                   and r[f"{k}_float"] not in ("inf", "") and r[f"{k}_fixed"] not in ("inf", "")]
            if pts:
                x, y = zip(*pts)
                ax[j].scatter(x, y, s=16, color=col[a], label=a, alpha=0.85, zorder=3)
        lo, hi = ax[j].get_xlim()
        lo2, hi2 = ax[j].get_ylim()
        lim = (min(lo, lo2), max(hi, hi2))
        ax[j].plot(lim, lim, color="#8a8a85", lw=0.8, ls="--", zorder=1)
        ax[j].set_xlim(lim)
        ax[j].set_ylim(lim)
        ax[j].set_xlabel(f"{lbl}: PID float (sweep)")
        ax[j].set_ylabel(f"{lbl}: PID fixed-point (HIL)")
    ax[0].legend(frameon=False, loc="upper left")
    fig.suptitle("81 plant (J, τ_m, k_u × 0.5 / 1 / 1.5): cùng phần cứng, chỉ đổi gain qua thanh ghi")
    out = H.RESULTS / "plots" / "w11_sweep_hil.png"
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150)
    fig.savefig(out.with_suffix(".pdf"))
    plt.close(fig)
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", choices=("golden", "sim", "fpga"), default="golden")
    ap.add_argument("--plants", type=int, nargs="+", help="chỉ số 1..27 (mặc định: tất cả)")
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sim-baud", type=int, default=8)
    a = ap.parse_args()
    by = load_sweep()
    idx = [i - 1 for i in (a.plants or range(1, 28))]
    vsim = shutil.which("vsim") if a.backend == "sim" else None
    if a.backend == "sim" and not vsim:
        raise SystemExit("Không thấy vsim trong PATH")
    dev = H.SerialDevice(a.port, a.baud, 1.0) if a.backend == "fpga" else None
    if a.backend == "fpga" and not a.port:
        raise SystemExit("--backend fpga cần --port")

    out_rows, tot_mm, tot_err, t0 = [], 0, 0, time.time()
    for i in idx:
        sc = scenario(i, by)
        if a.backend == "golden":
            log = H.run_loop(sc, H.GoldenDevice(), None, None)
        elif a.backend == "fpga":
            log = H.run_loop(sc, dev, H.GoldenDevice(), None)
        else:
            rec = H.RecordingDevice()
            log = H.run_loop(sc, rec, None, None)
            stim, tx = H.TB / f"hil_stim_{sc['id']}.hex", H.TB / f"hil_tx_{sc['id']}.hex"
            rec.write_stim(stim)
            H.run_vsim(sc["id"], stim, tx, vsim, max(200000, 600 * a.sim_baud), a.sim_baud)
            H.sim_check(rec, log, tx)
        H.write_log(log)
        tot_mm += log.mismatch
        tot_err += len(log.errors)
        line = []
        for ax_name in H.AXES:
            fr = by[ax_name][i]
            fm = fixed_metrics(log.rows, ax_name)
            tg = TARGET[ax_name]
            ok = all(fm[k] <= tg[k] for k in KEYS)
            row = {"run": sc["id"], "axis": ax_name, "J_x": fr["J_x"], "tau_m_x": fr["tau_m_x"], "k_u_x": fr["k_u_x"],
                   "gains": fr["gains"], "kp": fr["kp"], "ki": fr["ki"], "kd": fr["kd"]}
            for k in KEYS:
                row[f"{k}_float"] = fr[k]
                row[f"{k}_fixed"] = fmt(fm[k])
            row.update(peak_u=round(fm["peak_u"], 1), ovf_steps=fm["ovf_steps"], pass_fixed="PASS" if ok else "FAIL",
                       pass_float=fr["pass"], backend=a.backend,
                       mismatch=log.mismatch if a.backend != "golden" else "", errors=len(log.errors))
            out_rows.append(row)
            line.append(f"{ax_name} {row['pass_fixed']}")
        extra = f", mismatch {log.mismatch}, lỗi {len(log.errors)}" if a.backend != "golden" else ""
        print(f"{sc['id']}: " + ", ".join(line) + extra, flush=True)
    if dev is not None:
        dev.close()

    out = H.RESULTS / f"w11_sweep_hil_{a.backend}.csv"
    with open(out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(out_rows[0].keys()))
        w.writeheader()
        w.writerows(out_rows)
    n_pass = sum(r["pass_fixed"] == "PASS" for r in out_rows)
    agree = sum(r["pass_fixed"] == r["pass_float"] for r in out_rows)
    dmax = {k: max(abs(float(r[f"{k}_fixed"]) - float(r[f"{k}_float"])) for r in out_rows
                   if "inf" not in (r[f"{k}_fixed"], r[f"{k}_float"])) for k in KEYS}
    print(f"→ {out.relative_to(H.ROOT)} ({time.time() - t0:.0f} s)")
    print(f"Chỉ tiêu mục 4 với PID fixed-point: {n_pass}/{len(out_rows)} trục×plant ĐẠT; "
          f"kết luận ĐẠT/KHÔNG trùng sweep float ở {agree}/{len(out_rows)}")
    print("Chênh lệch lớn nhất fixed − float: " + ", ".join(f"{k} {v:.1f}" for k, v in dmax.items()))
    print(f"OVF: {sum(r['ovf_steps'] for r in out_rows)} bước; |u| lớn nhất {max(r['peak_u'] for r in out_rows)}")
    if a.backend != "golden":
        print(f"REQ-07 ({a.backend}, {len(idx)} lần chạy × 800 bước): {tot_mm} mismatch, {tot_err} lỗi → "
              f"{'ĐẠT' if tot_mm == 0 and tot_err == 0 else 'KHÔNG ĐẠT'}")
    if a.backend == "golden" and len(idx) == 27:
        print(f"→ {plot(out_rows).relative_to(H.ROOT)} (+ .pdf)")
    return 0 if (tot_mm == 0 and tot_err == 0) else 1


if __name__ == "__main__":
    sys.exit(main())
