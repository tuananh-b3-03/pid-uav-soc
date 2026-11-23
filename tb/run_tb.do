# ==============================================================================
#  tb/run_tb.do - ModelSim-Intel FPGA Edition / Questa
#  Usage (from the tb/ directory):
#     vsim -c -do run_tb.do                       ; embedded self-test, [PASS]/[FAIL]
#     vsim -c -do "set FW 1; do run_tb.do"        ; run sw firmware.hex (make install)
#     vsim -c -do "set FW 1; set CYC 3000000; do run_tb.do"  ; longer run (bench firmware)
#     vsim -c -do "set FW 1; set IMEM_AW 13; set CYC 6000000; do run_tb.do"
#                                                 ; 32 KB IMEM, simulation only (soft-float bench)
#     vsim -c -do "set PID 1; do run_tb.do"       ; same, with the real PID engine
#     vsim -c -do "set PID 1; set FW 1; do run_tb.do"   (Week 7: rtl/pid + PID_MMIO_PRESENT)
#     vsim -c -do "set PID 1; set FW 1; set STIM hil_stim.hex; set BAUD 8; do run_tb.do"
#                                                 ; Week 9 HIL replay (hil/hil_host.py --backend sim)
# ==============================================================================
if {![info exists FW]} { set FW 0 }
if {![info exists CYC]} { set CYC 2000000 }
if {![info exists IMEM_AW]} { set IMEM_AW 12 }
if {![info exists PID]} { set PID 0 }
if {![info exists STIM]} { set STIM "" }
if {![info exists BAUD]} { set BAUD 434 }
if {![info exists UOUT]} { set UOUT "hil_tx.hex" }

set PID_DEF ""
set PID_SRC ""
if {$PID} {
    set PID_DEF "+define+PID_MMIO_PRESENT +incdir+../rtl/pid"
    set PID_SRC "../rtl/pid/q_mul.v ../rtl/pid/sat_addsub.v ../rtl/pid/clamp_cmp.v ../rtl/pid/pid_core.v ../rtl/pid/pid_mmio.v"
}

if {![info exists LIB]} { set LIB work }
if {[file exists $LIB]} { vdel -lib $LIB -all }
vlib $LIB

eval vlog -work $LIB +incdir+../rtl/core $PID_DEF $PID_SRC \
    ../rtl/core/regfile.v \
    ../rtl/core/imm_gen.v \
    ../rtl/core/alu.v \
    ../rtl/core/control_unit.v \
    ../rtl/core/forwarding_unit.v \
    ../rtl/core/hazard_unit.v \
    ../rtl/core/riscv_core.v \
    ../rtl/periph/imem.v \
    ../rtl/periph/dmem.v \
    ../rtl/periph/uart_tx.v \
    ../rtl/periph/uart_rx.v \
    ../rtl/periph/uart.v \
    ../rtl/periph/cyc_cnt.v \
    ../rtl/soc_top.v \
    tb_soc.v

if {$FW && $STIM ne ""} {
    vsim -c -onfinish stop -gIMEM_AW=$IMEM_AW $LIB.tb_soc +firmware +cycles=$CYC +baud=$BAUD +uart_in=$STIM +uart_out=$UOUT
} elseif {$FW} {
    vsim -c -onfinish stop -gIMEM_AW=$IMEM_AW $LIB.tb_soc +firmware +cycles=$CYC
} else {
    vsim -c -onfinish stop $LIB.tb_soc
}
run -all
quit -f
