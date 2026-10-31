//==============================================================================
// File        : alu.v
// Project     : PID-UAV-SoC
// Description : 32-bit RV32I integer ALU.
//               ADD, SUB, SLL, SLT, SLTU, XOR, SRL, SRA, OR, AND
//               Operation code = {funct7[5], funct3} (see riscv_defines.vh).
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none
`include "riscv_defines.vh"

module alu (
    input  wire [31:0] a,
    input  wire [31:0] b,
    input  wire [3:0]  alu_ctrl,
    output reg  [31:0] result,
    output wire        zero
);

    wire [4:0] shamt = b[4:0];

    always @(*) begin
        case (alu_ctrl)
            `ALU_ADD : result = a + b;
            `ALU_SUB : result = a - b;
            `ALU_SLL : result = a << shamt;
            `ALU_SLT : result = {31'b0, ($signed(a) < $signed(b))};
            `ALU_SLTU: result = {31'b0, (a < b)};
            `ALU_XOR : result = a ^ b;
            `ALU_SRL : result = a >> shamt;
            `ALU_SRA : result = $signed(a) >>> shamt;
            `ALU_OR  : result = a | b;
            `ALU_AND : result = a & b;
            default  : result = a + b;
        endcase
    end

    assign zero = (result == 32'h0000_0000);

endmodule

`default_nettype wire
