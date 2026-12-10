# q_mul_synth.sdc — 50 MHz, same constraint as the SoC (pid_uav_soc.sdc)
create_clock -name clk -period 20.000 [get_ports {clk}]
derive_clock_uncertainty
