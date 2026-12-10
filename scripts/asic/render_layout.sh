set -e
P=/home/hehe/.volare/sky130A
R=/mnt/d/Pre-thesis/Week1/pid-uav-soc
G=$R/asic/pid_engine/runs/final_v11_32ns/final/gds/pid_mmio.gds
LYP=$(ls $P/libs.tech/klayout/tech/*.lyp 2>/dev/null | head -1)
echo "lyp=$LYP"
mkdir -p $R/results/plots
docker run --rm -v /mnt/d:/mnt/d -v $P:$P -e QT_QPA_PLATFORM=offscreen ghcr.io/efabless/openlane2:2.3.10 \
  klayout -zz -r $R/scripts/klayout_render.py -rd gds=$G -rd lyp=$LYP -rd out=$R/results/plots/asic_final_layout.png -rd w=2400
