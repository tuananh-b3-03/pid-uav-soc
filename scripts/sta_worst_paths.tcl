project_open pid_uav_soc
create_timing_netlist -model slow
read_sdc
update_timing_netlist
report_timing -setup -npaths 6 -detail summary -panel_name wp -file wp.txt
project_close
