# ==============================================================================
#  tb/run_pid.do - F4, F5, F6 of the PID Engine (Week 6)
#  Usage (from the tb/ directory, after `python model/gen_vectors.py` and
#  `python model/gen_core_vectors.py`):
#     vsim -c -do run_pid.do
#  Prints one RESULT line and [PASS]/[FAIL] per testbench; summary parsed by
#  python model/parse_pid_log.py tb/transcript
# ==============================================================================
if {![info exists LIB]} { set LIB work }
if {![info exists CPC]} { set CPC 14 }   ;# P2 variants: cycles per channel expected by tb_pid_core
if {[file exists $LIB]} { vdel -lib $LIB -all }
vlib $LIB

vlog -work $LIB -incr +incdir+../rtl/pid \
    ../rtl/pid/q_mul.v \
    ../rtl/pid/sat_addsub.v \
    ../rtl/pid/clamp_cmp.v \
    ../rtl/pid/pid_core.v \
    ../rtl/pid/pid_mmio.v \
    tb_pid_mmio.v \
    tb_pid_core.v

foreach tb {tb_pid_mmio tb_pid_core} {
    vsim -c -onfinish stop $LIB.$tb +cpc=$CPC
    run -all
    quit -sim
}
quit -f
