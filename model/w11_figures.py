"""w11_figures.py — hình Tuần 11 từ log HIL: E4 (đổi gain giữa chuyến bay qua CFG_LIVE).

    python model/w11_figures.py [--backend golden|sim|fpga]
Ra: results/plots/w11_gainsched.png/.pdf
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "hil"))
import hil_host as H  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", default="golden")
    a = ap.parse_args()
    rows = H.read_log(H.LOGS / f"E4_{a.backend}.csv")
    import matplotlib  # noqa: PLC0415
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # noqa: PLC0415
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.grid": True, "grid.color": "#e4e4e0", "grid.linewidth": 0.6})
    fig, ax = plt.subplots(2, 3, figsize=(11, 5.0), sharex=True, constrained_layout=True)
    for j, ax_name in enumerate(H.AXES):
        s = H.arrays(rows, ax_name)
        t = s["t"] * 1e3
        ax[0, j].plot(t, s["r"], color="#8a8a85", lw=1, ls="--", label="r")
        ax[0, j].plot(t, s["w"], color="#2a78d6", lw=1.4, label="ω")
        ax[1, j].plot(t, s["u"], color="#eb6834", lw=1.2, drawstyle="steps-post")
        for x in (ax[0, j], ax[1, j]):
            x.axvline(400, color="#1baf7a", lw=1, ls=":")
            x.axvspan(0, 400, color="#f3f3f0", zorder=0)
        ax[0, j].set_title(f"{ax_name}: gain danh định | gain tune lại")
        ax[1, j].set_xlabel("t (ms)")
        if ax_name == "yaw":
            ax[0, j].axvline(800, color="#6250d6", lw=1, ls=":")
            ax[0, j].text(795, 15, "D_SRC = 0 ", color="#6250d6", fontsize=8, ha="right")
    ax[0, 0].set_ylabel("deg/s")
    ax[1, 0].set_ylabel("u (PWM)")
    ax[0, 0].legend(frameon=False, loc="upper right")
    ax[1, 0].text(410, 150, "CFG_LIVE", color="#1baf7a", fontsize=8)
    fig.suptitle("E4: plant nặng (J × 1.5, k_u × 0.5); đổi gain qua thanh ghi lúc 400 ms, không reset trạng thái")
    out = ROOT / "results" / "plots" / "w11_gainsched.png"
    fig.savefig(out, dpi=150)
    fig.savefig(out.with_suffix(".pdf"))
    print(f"→ {out.relative_to(ROOT)} (+ .pdf)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
