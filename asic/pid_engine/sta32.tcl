set R /mnt/d/Pre-thesis/Week1/pid-uav-soc
set F $R/asic/pid_engine/runs/final_v11/final
set L /home/hehe/.volare/sky130A/libs.ref/sky130_fd_sc_hd/lib
set pvt $::env(PVT); set rc $::env(RC)
read_liberty $L/sky130_fd_sc_hd__${pvt}.lib
read_verilog $F/nl/pid_mmio.nl.v
link_design pid_mmio
read_spef $F/spef/${rc}/pid_mmio.${rc}.spef
read_sdc $R/.ai_workspace/sta32.sdc
puts [format "RES %-4s %-14s setup %8.3f  hold %8.3f" $rc $pvt [sta::worst_slack -max] [sta::worst_slack -min]]
exit
