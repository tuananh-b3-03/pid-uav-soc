# ==============================================================================
#  tb/run_unit.do - unit tests of the PID Engine arithmetic blocks (Week 5)
#  Usage (from the tb/ directory, after `python model/gen_unit_vectors.py`):
#     vsim -c -do run_unit.do
#  Prints one RESULT line and [PASS]/[FAIL] per testbench; summary parsed by
#  python model/parse_unit_log.py tb/transcript
# ==============================================================================
if {![info exists LIB]} { set LIB work }
if {![info exists QLAT]} { set QLAT 2 }   ;# P2: q_mul latency expected by tb_q_mul
if {[file exists $LIB]} { vdel -lib $LIB -all }
vlib $LIB

vlog -work $LIB -incr \
    ../rtl/pid/q_mul.v \
    ../rtl/pid/sat_addsub.v \
    ../rtl/pid/clamp_cmp.v \
    tb_q_mul.v \
    tb_sat_add.v \
    tb_clamp_cmp.v

foreach tb {tb_q_mul tb_sat_add tb_clamp_cmp} {
    vsim -c -onfinish stop $LIB.$tb +lat=$QLAT
    run -all
    quit -sim
}
quit -f
