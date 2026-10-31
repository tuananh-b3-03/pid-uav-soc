//==============================================================================
// File        : control_unit.v
// Project     : PID-UAV-SoC
// Description : RV32I main decoder + ALU-control decoder (Decode stage).
//
//   Main control outputs
//     reg_write  : instruction writes rd
//     mem_read   : load
//     mem_write  : store
//     mem_to_reg : write-back value comes from data memory
//     alu_src    : ALU operand B = immediate (1) / rs2 (0)
//     alu_src_a  : ALU operand A = rs1 / PC (AUIPC) / zero (LUI)
//     branch     : conditional branch (BEQ..BGEU)
//     jump       : unconditional jump (JAL / JALR), rd <= PC+4
//     jalr       : jump target = (rs1 + imm) & ~1
//     alu_op     : ALUOp class (ADD / BRANCH / R-type / I-type)
//     alu_ctrl   : final 4-bit ALU operation (decoded from alu_op/funct3/funct7)
//     imm_type   : immediate format for imm_gen
//     uses_rs1/2 : instruction really reads rs1/rs2 (for exact hazard detection)
//     illegal    : unsupported encoding -> all side-effects suppressed (NOP)
//
//   FENCE / FENCE.I / ECALL / EBREAK are accepted and executed as NOPs
//   (no CSR / trap support in this core).
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none
`include "riscv_defines.vh"

module control_unit (
    input  wire [31:0] instr,

    output reg         reg_write,
    output reg         mem_read,
    output reg         mem_write,
    output reg         mem_to_reg,
    output reg         alu_src,
    output reg  [1:0]  alu_src_a,
    output reg         branch,
    output reg         jump,
    output reg         jalr,
    output reg  [1:0]  alu_op,
    output reg  [3:0]  alu_ctrl,
    output reg  [2:0]  imm_type,
    output reg         uses_rs1,
    output reg         uses_rs2,
    output reg         illegal
);

    wire [6:0] opcode = instr[6:0];
    wire [2:0] funct3 = instr[14:12];
    wire [6:0] funct7 = instr[31:25];

    //--------------------------------------------------------------------------
    // Main decoder
    //--------------------------------------------------------------------------
    always @(*) begin
        // Safe defaults (= NOP)
        reg_write  = 1'b0;
        mem_read   = 1'b0;
        mem_write  = 1'b0;
        mem_to_reg = 1'b0;
        alu_src    = 1'b0;
        alu_src_a  = `ASRC_RS1;
        branch     = 1'b0;
        jump       = 1'b0;
        jalr       = 1'b0;
        alu_op     = `ALUOP_ADD;
        imm_type   = `IMM_I;
        uses_rs1   = 1'b0;
        uses_rs2   = 1'b0;
        illegal    = 1'b0;

        case (opcode)
            `OPC_LUI: begin
                reg_write = 1'b1;
                alu_src   = 1'b1;
                alu_src_a = `ASRC_ZERO;       // rd = 0 + imm_u
                imm_type  = `IMM_U;
            end

            `OPC_AUIPC: begin
                reg_write = 1'b1;
                alu_src   = 1'b1;
                alu_src_a = `ASRC_PC;         // rd = PC + imm_u
                imm_type  = `IMM_U;
            end

            `OPC_JAL: begin
                reg_write = 1'b1;             // rd = PC + 4
                jump      = 1'b1;             // target = PC + imm_j
                imm_type  = `IMM_J;
            end

            `OPC_JALR: begin
                reg_write = 1'b1;             // rd = PC + 4
                jump      = 1'b1;
                jalr      = 1'b1;             // target = (rs1 + imm_i) & ~1
                alu_src   = 1'b1;
                imm_type  = `IMM_I;
                uses_rs1  = 1'b1;
                if (funct3 != 3'b000) illegal = 1'b1;
            end

            `OPC_BRANCH: begin
                branch    = 1'b1;             // target = PC + imm_b
                alu_op    = `ALUOP_BRANCH;
                imm_type  = `IMM_B;
                uses_rs1  = 1'b1;
                uses_rs2  = 1'b1;
                if ((funct3 == 3'b010) || (funct3 == 3'b011)) illegal = 1'b1;
            end

            `OPC_LOAD: begin
                reg_write  = 1'b1;
                mem_read   = 1'b1;
                mem_to_reg = 1'b1;
                alu_src    = 1'b1;            // addr = rs1 + imm_i
                imm_type   = `IMM_I;
                uses_rs1   = 1'b1;
                if ((funct3 == 3'b011) || (funct3 == 3'b110) || (funct3 == 3'b111))
                    illegal = 1'b1;
            end

            `OPC_STORE: begin
                mem_write = 1'b1;
                alu_src   = 1'b1;             // addr = rs1 + imm_s
                imm_type  = `IMM_S;
                uses_rs1  = 1'b1;
                uses_rs2  = 1'b1;
                if (funct3[2] || (funct3[1:0] == 2'b11)) illegal = 1'b1;
            end

            `OPC_OP_IMM: begin
                reg_write = 1'b1;
                alu_src   = 1'b1;
                alu_op    = `ALUOP_ITYPE;
                imm_type  = `IMM_I;
                uses_rs1  = 1'b1;
                // Shift-immediates: funct7 must be 0000000 (SLLI/SRLI) or 0100000 (SRAI)
                if (funct3 == `F3_SLL && funct7 != `F7_BASE) illegal = 1'b1;
                if (funct3 == `F3_SRL_SRA &&
                    funct7 != `F7_BASE && funct7 != `F7_ALT) illegal = 1'b1;
            end

            `OPC_OP: begin
                reg_write = 1'b1;
                alu_op    = `ALUOP_RTYPE;
                uses_rs1  = 1'b1;
                uses_rs2  = 1'b1;
                // Only ADD/SUB and SRL/SRA have an alternate funct7
                if (funct7 == `F7_ALT) begin
                    if (funct3 != `F3_ADD_SUB && funct3 != `F3_SRL_SRA) illegal = 1'b1;
                end else if (funct7 != `F7_BASE) begin
                    illegal = 1'b1;           // e.g. M-extension (funct7=0000001)
                end
            end

            `OPC_MISC_MEM: begin
                // FENCE / FENCE.I : in-order single-issue core -> NOP
            end

            `OPC_SYSTEM: begin
                // ECALL / EBREAK / CSR* : not implemented -> NOP
            end

            default: begin
                illegal = 1'b1;
            end
        endcase

        // Illegal instruction => behave exactly like a NOP
        if (illegal) begin
            reg_write  = 1'b0;
            mem_read   = 1'b0;
            mem_write  = 1'b0;
            mem_to_reg = 1'b0;
            branch     = 1'b0;
            jump       = 1'b0;
            jalr       = 1'b0;
            uses_rs1   = 1'b0;
            uses_rs2   = 1'b0;
        end
    end

    //--------------------------------------------------------------------------
    // ALU-control decoder (ALUOp + funct3 + funct7[5] -> alu_ctrl)
    //--------------------------------------------------------------------------
    always @(*) begin
        case (alu_op)
            `ALUOP_ADD   : alu_ctrl = `ALU_ADD;
            `ALUOP_BRANCH: alu_ctrl = `ALU_SUB;                 // not used for branching
            `ALUOP_RTYPE : alu_ctrl = {funct7[5], funct3};
            `ALUOP_ITYPE : alu_ctrl = (funct3 == `F3_SRL_SRA) ? {funct7[5], funct3}
                                                              : {1'b0,      funct3};
            default      : alu_ctrl = `ALU_ADD;
        endcase
    end

endmodule

`default_nettype wire
