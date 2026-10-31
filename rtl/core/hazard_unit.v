//==============================================================================
// File        : hazard_unit.v
// Project     : PID-UAV-SoC
// Description : Pipeline hazard / stall / flush controller.
//
//   Priority (highest first):
//   1) Memory stall  : MEM stage has a load/store and dmem_ready = 0
//                      -> freeze PC, IF/ID, ID/EX, EX/MEM
//                      -> insert bubble into MEM/WB (WB instruction retires)
//   2) Control hazard: taken branch / JAL / JALR resolved in EX
//                      -> redirect PC to target
//                      -> flush IF/ID and ID/EX (2-cycle penalty)
//   3) Load-use      : load in EX, dependent instruction in ID
//                      -> freeze PC and IF/ID
//                      -> insert bubble into ID/EX (1-cycle penalty)
//
//   Cases 2 and 3 are mutually exclusive (both need a different instruction
//   in EX). A redirect is only taken when the pipeline advances, so a branch
//   held in EX by a memory stall is (re)evaluated on the cycle it leaves EX.
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module hazard_unit (
    // Decode-stage operands
    input  wire [4:0] id_rs1,
    input  wire [4:0] id_rs2,
    input  wire       id_uses_rs1,
    input  wire       id_uses_rs2,

    // Execute-stage instruction
    input  wire       ex_mem_read,     // instruction in EX is a load
    input  wire [4:0] ex_rd,
    input  wire       ex_redirect,     // taken branch or jump in EX

    // Memory-stage handshake
    input  wire       mem_req,         // load/store present in MEM
    input  wire       dmem_ready,

    // Pipeline control
    output reg        pc_en,
    output reg        if_id_en,
    output reg        if_id_flush,
    output reg        id_ex_en,
    output reg        id_ex_flush,
    output reg        ex_mem_en,
    output reg        mem_wb_flush,
    output reg        redirect,

    // Status (debug / performance counters)
    output wire       load_use_stall,
    output wire       mem_stall
);

    assign mem_stall = mem_req & ~dmem_ready;

    assign load_use_stall = ex_mem_read && (ex_rd != 5'd0) &&
                            ((id_uses_rs1 && (id_rs1 == ex_rd)) ||
                             (id_uses_rs2 && (id_rs2 == ex_rd)));

    always @(*) begin
        // Default: everything advances
        pc_en        = 1'b1;
        if_id_en     = 1'b1;
        if_id_flush  = 1'b0;
        id_ex_en     = 1'b1;
        id_ex_flush  = 1'b0;
        ex_mem_en    = 1'b1;
        mem_wb_flush = 1'b0;
        redirect     = 1'b0;

        if (mem_stall) begin
            pc_en        = 1'b0;
            if_id_en     = 1'b0;
            id_ex_en     = 1'b0;
            ex_mem_en    = 1'b0;
            mem_wb_flush = 1'b1;
        end else if (ex_redirect) begin
            redirect     = 1'b1;
            if_id_flush  = 1'b1;
            id_ex_flush  = 1'b1;
        end else if (load_use_stall) begin
            pc_en        = 1'b0;
            if_id_en     = 1'b0;
            id_ex_flush  = 1'b1;
        end
    end

endmodule

`default_nettype wire
