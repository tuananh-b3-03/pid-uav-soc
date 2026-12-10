"""asic_metrics.py <run_dir> [--csv results/asic_runs.csv --label X] — key OpenLane 2 metrics of one run (OWNER: Opus)."""
import csv, json, sys
from pathlib import Path

KEYS = [("design__instance__area", "cell_area_um2"), ("design__die__bbox", "die_bbox"),
        ("design__instance__count", "cells"), ("design__instance__count__stdcell", "stdcells"),
        ("timing__setup__ws", "setup_ws_ns"), ("timing__setup__tns", "setup_tns_ns"), ("timing__hold__ws", "hold_ws_ns"),
        ("power__total", "power_W"), ("route__drc_errors", "drc"), ("magic__drc_error__count", "magic_drc"),
        ("design__lvs_error__count", "lvs_err"), ("antenna__violating__nets", "antenna_nets"),
        ("design__max_slew_violation__count", "slew_viol"), ("design__max_cap_violation__count", "cap_viol")]

def load(run: Path) -> dict:
    f = run / "final" / "metrics.json"
    if not f.exists():
        cands = sorted(run.glob("*/state_out.json"))
        if not cands:
            sys.exit(f"no metrics in {run}")
        f = cands[-1]
        m = json.loads(f.read_text()).get("metrics", {})
    else:
        m = json.loads(f.read_text())
    return {short: m.get(k) for k, short in KEYS}

if __name__ == "__main__":
    run = Path(sys.argv[1]); r = load(run)
    for k, v in r.items():
        print(f"  {k:15s} {v}")
    if "--csv" in sys.argv:
        out = Path(sys.argv[sys.argv.index("--csv") + 1]); label = sys.argv[sys.argv.index("--label") + 1]
        new = not out.exists()
        with out.open("a", newline="") as fh:
            w = csv.DictWriter(fh, ["label", "run"] + list(r)); new and w.writeheader()
            w.writerow({"label": label, "run": run.name, **r})
