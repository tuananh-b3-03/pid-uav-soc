//==============================================================================
// File        : riscv_defines.vh
// Project     : PID-UAV-SoC  (RV32I 5-stage core for Cyclone V / DE10-Standard)
// Description : Global definitions for the RV32I pipeline:
//               opcodes, funct3/funct7 fields, ALU operations, ALUOp classes,
//               immediate formats, operand-select codes, forwarding codes.
// Standard    : Verilog-2001
//==============================================================================
`ifndef RISCV_DEFINES_VH
`define RISCV_DEFINES_VH

//------------------------------------------------------------------------------
// Base opcodes (instr[6:0]) - RV32I
//------------------------------------------------------------------------------
`define OPC_LUI        7'b0110111
`define OPC_AUIPC      7'b0010111
`define OPC_JAL        7'b1101111
`define OPC_JALR       7'b1100111
`define OPC_BRANCH     7'b1100011
`define OPC_LOAD       7'b0000011
`define OPC_STORE      7'b0100011
`define OPC_OP_IMM     7'b0010011
`define OPC_OP         7'b0110011
`define OPC_MISC_MEM   7'b0001111   // FENCE / FENCE.I  -> executed as NOP
`define OPC_SYSTEM     7'b1110011   // ECALL / EBREAK   -> executed as NOP (no CSRs)

//------------------------------------------------------------------------------
// funct3 : conditional branches (branch types)
//------------------------------------------------------------------------------
`define F3_BEQ         3'b000
`define F3_BNE         3'b001
`define F3_BLT         3'b100
`define F3_BGE         3'b101
`define F3_BLTU        3'b110
`define F3_BGEU        3'b111

//------------------------------------------------------------------------------
// funct3 : loads / stores (access width + sign)
//------------------------------------------------------------------------------
`define F3_LB          3'b000
`define F3_LH          3'b001
`define F3_LW          3'b010
`define F3_LBU         3'b100
`define F3_LHU         3'b101

`define F3_SB          3'b000
`define F3_SH          3'b001
`define F3_SW          3'b010

//------------------------------------------------------------------------------
// funct3 : integer ALU (OP / OP-IMM)
//------------------------------------------------------------------------------
`define F3_ADD_SUB     3'b000
`define F3_SLL         3'b001
`define F3_SLT         3'b010
`define F3_SLTU        3'b011
`define F3_XOR         3'b100
`define F3_SRL_SRA     3'b101
`define F3_OR          3'b110
`define F3_AND         3'b111

//------------------------------------------------------------------------------
// funct7
//------------------------------------------------------------------------------
`define F7_BASE        7'b0000000
`define F7_ALT         7'b0100000   // SUB / SRA / SRAI

//------------------------------------------------------------------------------
// ALU operation codes (4 bit) = {funct7[5], funct3} for R-type
//------------------------------------------------------------------------------
`define ALU_ADD        4'b0000
`define ALU_SLL        4'b0001
`define ALU_SLT        4'b0010
`define ALU_SLTU       4'b0011
`define ALU_XOR        4'b0100
`define ALU_SRL        4'b0101
`define ALU_OR         4'b0110
`define ALU_AND        4'b0111
`define ALU_SUB        4'b1000
`define ALU_SRA        4'b1101

//------------------------------------------------------------------------------
// ALUOp : class produced by the main decoder, refined by the ALU-control logic
//------------------------------------------------------------------------------
`define ALUOP_ADD      2'b00        // address / LUI / AUIPC / JALR : force ADD
`define ALUOP_BRANCH   2'b01        // branches (compare done by branch unit)
`define ALUOP_RTYPE    2'b10        // OP      : use funct3 + funct7[5]
`define ALUOP_ITYPE    2'b11        // OP-IMM  : use funct3 (+ funct7[5] for shifts)

//------------------------------------------------------------------------------
// Immediate formats
//------------------------------------------------------------------------------
`define IMM_I          3'd0
`define IMM_S          3'd1
`define IMM_B          3'd2
`define IMM_U          3'd3
`define IMM_J          3'd4

//------------------------------------------------------------------------------
// ALU operand-A select
//------------------------------------------------------------------------------
`define ASRC_RS1       2'b00
`define ASRC_PC        2'b01        // AUIPC
`define ASRC_ZERO      2'b10        // LUI

//------------------------------------------------------------------------------
// Forwarding mux select (EX stage operands)
//------------------------------------------------------------------------------
`define FWD_NONE       2'b00        // value latched in ID/EX (register file)
`define FWD_WB         2'b01        // MEM/WB write-back value
`define FWD_MEM        2'b10        // EX/MEM result

//------------------------------------------------------------------------------
// Misc
//------------------------------------------------------------------------------
`define INSTR_NOP      32'h0000_0013   // ADDI x0, x0, 0

`endif // RISCV_DEFINES_VH
