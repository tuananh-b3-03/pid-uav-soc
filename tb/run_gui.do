# ==============================================================================
#  tb/run_gui.do - ModelSim GUI: compile, load tb_soc, add pipeline waveforms
#  ModelSim: File > Change Directory... -> chọn thư mục tb, rồi gõ:
#     do run_gui.do
# ==============================================================================
if {[file exists work]} { vdel -lib work -all }
vlib work

vlog -work work +incdir+../rtl/core \
    ../rtl/core/regfile.v ../rtl/core/imm_gen.v ../rtl/core/alu.v \
    ../rtl/core/control_unit.v ../rtl/core/forwarding_unit.v \
    ../rtl/core/hazard_unit.v ../rtl/core/riscv_core.v \
    ../rtl/periph/imem.v ../rtl/periph/dmem.v ../rtl/periph/uart_tx.v \
    ../rtl/periph/uart_rx.v ../rtl/periph/uart.v ../rtl/periph/cyc_cnt.v \
    ../rtl/soc_top.v tb_soc.v

# -onfinish stop: keep the GUI open when tb_soc calls $finish
vsim -voptargs=+acc -onfinish stop work.tb_soc

add wave -divider "Clock / reset"
add wave          /tb_soc/clk
add wave          /tb_soc/rst_n

add wave -divider "IF / ID"
add wave -radix hex /tb_soc/dut/u_core/pc
add wave -radix hex /tb_soc/dut/u_core/if_id_pc
add wave -radix hex /tb_soc/dut/u_core/if_id_instr

add wave -divider "EX"
add wave -radix hex /tb_soc/dut/u_core/id_ex_pc
add wave -radix hex /tb_soc/dut/u_core/id_ex_instr
add wave -radix hex /tb_soc/dut/u_core/ex_rs1_val
add wave -radix hex /tb_soc/dut/u_core/ex_rs2_val
add wave -radix hex /tb_soc/dut/u_core/ex_alu_result
add wave            /tb_soc/dut/u_core/fwd_a
add wave            /tb_soc/dut/u_core/fwd_b

add wave -divider "MEM / WB"
add wave -radix hex /tb_soc/dut/u_core/ex_mem_instr
add wave -radix hex /tb_soc/dut/u_core/mem_wb_instr
add wave -radix hex /tb_soc/dut/u_core/mem_wb_rd
add wave -radix hex /tb_soc/dut/u_core/wb_data

add wave -divider "Hazards"
add wave            /tb_soc/dut/u_core/load_use_stall
add wave            /tb_soc/dut/u_core/redirect
add wave            /tb_soc/dut/u_core/mem_stall

add wave -divider "Data / MMIO bus"
add wave -radix hex /tb_soc/dut/dmem_addr
add wave -radix hex /tb_soc/dut/dmem_wdata
add wave            /tb_soc/dut/dmem_wstrb
add wave            /tb_soc/dut/dmem_we
add wave            /tb_soc/dut/dmem_re
add wave -radix hex /tb_soc/dut/dmem_rdata

add wave -divider "Peripherals"
add wave            /tb_soc/uart_txd
add wave -radix hex /tb_soc/gpio_out

run -all
wave zoom full
