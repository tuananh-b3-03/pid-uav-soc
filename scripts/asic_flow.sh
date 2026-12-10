#!/usr/bin/env bash
#==============================================================================
# asic_flow.sh — OpenLane 2 (sky130A, dockerized) for one design under asic/<name>/ (OWNER: Opus).
#   From Git Bash:  bash scripts/asic_flow.sh <name> [--tag <run_tag>] [--quick] [-- extra openlane args]
#   e.g.            bash scripts/asic_flow.sh pid_engine --tag p0_baseline
#     --config f    config file in asic/<name>/ (default config.json)
#     --quick       stop after post-PnR STA (area + timing only, for P2 design-space runs)
# Speed: the run happens on WSL ext4 (~/asic_runs/<name>), not on /mnt/d (9P is very slow for OpenLane's
# many small files); only runs/<tag>/final + key reports are copied back to asic/<name>/runs/<tag>/.
# RTL listed in asic/<name>/rtl_src.txt is synced into src/ first (docker only sees the design dir).
# Prints the key metrics via scripts/asic_metrics.py.
#==============================================================================
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAME="${1:?usage: asic_flow.sh <name> [--tag t] [--quick] [-- args]}"; shift
TAG="run_$(date +%Y%m%d_%H%M%S)"; EXTRA=""; QUICK=0; CFG=config.json
while [ $# -gt 0 ]; do
    case "$1" in
        --tag) TAG="$2"; shift 2 ;;
        --quick) QUICK=1; shift ;;
        --config) CFG="$2"; shift 2 ;;
        --) shift; EXTRA="$*"; break ;;
        *) echo "unknown $1"; exit 2 ;;
    esac
done
[ "$QUICK" -eq 1 ] && EXTRA="--to OpenROAD.STAPostPNR $EXTRA"
case "$ROOT" in [A-Za-z]:*) WROOT="/mnt/$(echo "${ROOT:0:1}" | tr 'A-Z' 'a-z')${ROOT:2}" ;; *) WROOT="/mnt/$(echo "${ROOT:1:1}" | tr 'A-Z' 'a-z')${ROOT:2}" ;; esac

mkdir -p "$ROOT/asic/$NAME/src"
while read -r f; do [ -n "$f" ] && cp "$ROOT/$f" "$ROOT/asic/$NAME/src/"; done < "$ROOT/asic/$NAME/rtl_src.txt"

SH="$ROOT/asic/$NAME/.run_$TAG.sh"
cat > "$SH" <<EOS
set -e
source ~/openlane-env/bin/activate
W=~/asic_runs/$NAME
mkdir -p \$W
rsync -a --delete --exclude runs/ '$WROOT/asic/$NAME/' \$W/
cd \$W
openlane --dockerized --run-tag '$TAG' --overwrite $EXTRA $CFG || rc=\$?
D='$WROOT/asic/$NAME/runs/$TAG'
mkdir -p "\$D"
cp -r runs/'$TAG'/final "\$D/" 2>/dev/null || true
cp runs/'$TAG'/flow.log runs/'$TAG'/warning.log runs/'$TAG'/resolved.json "\$D/" 2>/dev/null || true
for s in runs/'$TAG'/*-openroad-stapostpnr; do [ -d "\$s" ] && mkdir -p "\$D/sta" && cp -r "\$s"/* "\$D/sta/"; done
last=\$(ls -d runs/'$TAG'/[0-9]*-* 2>/dev/null | tail -1); [ -n "\$last" ] && cp "\$last"/state_out.json "\$D/" 2>/dev/null || true
exit \${rc:-0}
EOS
# openlane --dockerized calls `docker run -it`: give it a pseudo-TTY with script(1)
MSYS_NO_PATHCONV=1 wsl.exe -d Ubuntu -- script -qec "bash '$WROOT/asic/$NAME/.run_$TAG.sh'" /dev/null 2>&1 \
    | tr -d '\0' | sed 's/\x1b\[[0-9;]*[A-Za-z]//g' | tail -40
rc=${PIPESTATUS[0]}
rm -f "$SH"
python "$ROOT/scripts/asic_metrics.py" "$ROOT/asic/$NAME/runs/$TAG" || true
exit $rc
