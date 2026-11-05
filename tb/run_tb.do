# ==============================================================================
#  tb/run_tb.do - ModelSim-Intel FPGA Edition / Questa
#  Usage (from the tb/ directory):
#     vsim -c -do run_tb.do                       ; embedded self-test, [PASS]/[FAIL]
#     vsim -c -do "set FW 1; do run_tb.do"        ; run sw firmware.hex (make install)
#     vsim -c -do "set FW 1; set CYC 3000000; do run_tb.do"  ; longer run (bench firmware)
#     vsim -c -do "set FW 1; set IMEM_AW 13; set CYC 6000000; do run_tb.do"
#                                                 ; 32 KB IMEM, simulation only (soft-float bench)
# ==============================================================================
if {![info exists FW]} { set FW 0 }
if {![info exists CYC]} { set CYC 2000000 }
if {![info exists IMEM_AW]} { set IMEM_AW 12 }

if {[file exists work]} { vdel -lib work -all }
vlib work

vlog -work work +incdir+../rtl/core \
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

if {$FW} {
    vsim -c -onfinish stop -gIMEM_AW=$IMEM_AW work.tb_soc +firmware +cycles=$CYC
} else {
    vsim -c -onfinish stop work.tb_soc
}
run -all
quit -f
