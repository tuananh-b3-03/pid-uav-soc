//==============================================================================
// File        : imm_gen.v
// Project     : PID-UAV-SoC
// Description : RV32I immediate generator. Produces the sign-extended
//               32-bit immediate for I, S, B, U and J instruction formats.
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none
`include "riscv_defines.vh"

module imm_gen (
    input  wire [31:0] instr,
    input  wire [2:0]  imm_type,     // `IMM_I / `IMM_S / `IMM_B / `IMM_U / `IMM_J
    output reg  [31:0] imm
);

    always @(*) begin
        case (imm_type)
            // I-type : OP-IMM, LOAD, JALR
            `IMM_I : imm = {{20{instr[31]}}, instr[31:20]};

            // S-type : STORE
            `IMM_S : imm = {{20{instr[31]}}, instr[31:25], instr[11:7]};

            // B-type : BRANCH (offset in multiples of 2 bytes)
            `IMM_B : imm = {{19{instr[31]}}, instr[31], instr[7],
                            instr[30:25], instr[11:8], 1'b0};

            // U-type : LUI, AUIPC
            `IMM_U : imm = {instr[31:12], 12'h000};

            // J-type : JAL (offset in multiples of 2 bytes)
            `IMM_J : imm = {{11{instr[31]}}, instr[31], instr[19:12],
                            instr[20], instr[30:21], 1'b0};

            default: imm = 32'h0000_0000;
        endcase
    end

endmodule

`default_nettype wire
