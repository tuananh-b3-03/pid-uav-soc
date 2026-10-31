# ==============================================================================
#  pid_uav_soc.sdc - timing constraints (TimeQuest / Timing Analyzer)
# ==============================================================================
create_clock -name CLOCK_50 -period 20.000 [get_ports {CLOCK_50}]
derive_clock_uncertainty

# Asynchronous board inputs are synchronised in RTL; slow outputs (LEDs, UART)
set_false_path -from [get_ports {KEY[*] SW[*] UART_RXD}]
set_false_path -to   [get_ports {LEDR[*] UART_TXD}]
