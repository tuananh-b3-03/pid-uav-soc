# ==============================================================================
#  tb/compile_pid.do - compile-only check of the PID engine RTL + testbenches (P1a acceptance)
#     vsim -c -do "set LIB w_ag; do compile_pid.do"     -> "COMPILE_OK" or ** Error
# ==============================================================================
if {![info exists LIB]} { set LIB work }
if {[file exists $LIB]} { vdel -lib $LIB -all }
vlib $LIB
vlog -work $LIB -incr +incdir+../rtl/pid \
    ../rtl/pid/q_mul.v ../rtl/pid/sat_addsub.v ../rtl/pid/clamp_cmp.v \
    ../rtl/pid/pid_core.v ../rtl/pid/pid_mmio.v \
    tb_pid_mmio.v tb_pid_core.v
echo "COMPILE_OK"
quit -f
