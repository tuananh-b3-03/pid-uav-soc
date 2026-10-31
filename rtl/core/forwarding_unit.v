//==============================================================================
// File        : forwarding_unit.v
// Project     : PID-UAV-SoC
// Description : Data-forwarding (bypass) control for the EX stage.
//               Selects, for each EX operand (rs1 / rs2), the most recent
//               producer of the register:
//                 1) EX/MEM  (instruction one ahead)   -> `FWD_MEM
//                 2) MEM/WB  (instruction two ahead)   -> `FWD_WB
//                 3) ID/EX latched register-file value -> `FWD_NONE
//               The same forwarded operands feed the ALU, the branch
//               comparator, the JALR target adder and the store-data path.
//
//               WB -> ID forwarding is handled inside regfile.v (write-through).
//               A load in EX/MEM is never forwarded from here: the hazard unit
//               guarantees a 1-cycle bubble, so the value arrives via MEM/WB.
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none
`include "riscv_defines.vh"

module forwarding_unit (
    // Source registers of the instruction in EX
    input  wire [4:0] ex_rs1,
    input  wire [4:0] ex_rs2,

    // Producer in MEM stage (EX/MEM register)
    input  wire       mem_reg_write,
    input  wire [4:0] mem_rd,

    // Producer in WB stage (MEM/WB register)
    input  wire       wb_reg_write,
    input  wire [4:0] wb_rd,

    output reg  [1:0] fwd_a,
    output reg  [1:0] fwd_b
);

    wire mem_hit_a = mem_reg_write && (mem_rd != 5'd0) && (mem_rd == ex_rs1);
    wire mem_hit_b = mem_reg_write && (mem_rd != 5'd0) && (mem_rd == ex_rs2);
    wire wb_hit_a  = wb_reg_write  && (wb_rd  != 5'd0) && (wb_rd  == ex_rs1);
    wire wb_hit_b  = wb_reg_write  && (wb_rd  != 5'd0) && (wb_rd  == ex_rs2);

    // EX/MEM has priority (newer value) over MEM/WB
    always @(*) begin
        if (mem_hit_a)      fwd_a = `FWD_MEM;
        else if (wb_hit_a)  fwd_a = `FWD_WB;
        else                fwd_a = `FWD_NONE;

        if (mem_hit_b)      fwd_b = `FWD_MEM;
        else if (wb_hit_b)  fwd_b = `FWD_WB;
        else                fwd_b = `FWD_NONE;
    end

endmodule

`default_nettype wire
