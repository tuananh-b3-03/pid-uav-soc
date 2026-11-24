R=/mnt/d/Pre-thesis/Week1/pid-uav-soc; P=/home/hehe/.volare
docker run --rm -v /mnt/d:/mnt/d -v $P:$P ghcr.io/efabless/openlane2:2.3.10 bash -c '
for pvt in ss_100C_1v60 tt_025C_1v80 ff_n40C_1v95; do for rc in min nom max; do
 PVT=$pvt RC=$rc sta -no_splash -exit '$R'/.ai_workspace/sta32.tcl 2>&1 | grep -E "^RES|Error"; done; done'
