project_open pid_uav_soc
create_timing_netlist -model slow
read_sdc
update_timing_netlist
report_timing -setup -npaths 1 -detail full_path -file wp_detail.txt
project_close
