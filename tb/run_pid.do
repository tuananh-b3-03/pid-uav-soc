# ==============================================================================
#  tb/run_pid.do - F4, F5, F6 of the PID Engine (Week 6)
#  Usage (from the tb/ directory, after `python model/gen_vectors.py` and
#  `python model/gen_core_vectors.py`):
#     vsim -c -do run_pid.do
#  Prints one RESULT line and [PASS]/[FAIL] per testbench; summary parsed by
#  python model/parse_pid_log.py tb/transcript
# ==============================================================================
if {[file exists work]} { vdel -lib work -all }
vlib work

vlog -work work -incr +incdir+../rtl/pid \
    ../rtl/pid/q_mul.v \
    ../rtl/pid/sat_addsub.v \
    ../rtl/pid/clamp_cmp.v \
    ../rtl/pid/pid_core.v \
    ../rtl/pid/pid_mmio.v \
    tb_pid_mmio.v \
    tb_pid_core.v

foreach tb {tb_pid_mmio tb_pid_core} {
    vsim -c -onfinish stop work.$tb
    run -all
    quit -sim
}
quit -f
