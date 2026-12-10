//==============================================================================
// File        : q_mul_synth_top.v
// Project     : PID-UAV-SoC — Week 5 stand-alone synthesis of q_mul (REQ-03)
// Description : q_mul wrapped between registers so that Timing Analyzer sees
//               register-to-register paths only:
//                 operand mux model -> [issue regs] -> q_mul (2 stages) -> pins
//               The issue registers stand in for the working registers of
//               pid_core; a 2:1 operand mux per input models the real mux in
//               front of the multiplier (so its delay is part of the path).
//               All I/O are virtual pins (q_mul_synth.qsf) except clk.
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module q_mul_synth_top (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [31:0] a0_in, a1_in, b0_in, b1_in,
    input  wire        sel_in,
    input  wire        sh31_in,
    input  wire        valid_in,
    input  wire [3:0]  tag_in,
    output wire [31:0] y_out,
    output wire        ovf_out,
    output wire        valid_out,
    output wire [3:0]  tag_out
);

    reg [31:0] a0, a1, b0, b1;
    reg        sel, sh31, v;
    reg [3:0]  tag;
    always @(posedge clk) begin
        a0 <= a0_in;  a1 <= a1_in;  b0 <= b0_in;  b1 <= b1_in;
        sel <= sel_in; sh31 <= sh31_in; v <= valid_in; tag <= tag_in;
    end

    q_mul #(.TAG_W(4)) u_mul (
        .clk      (clk),
        .rst_n    (rst_n),
        .in_valid (v),
        .a        (sel ? a1 : a0),
        .b        (sel ? b1 : b0),
        .sh31     (sh31),
        .in_tag   (tag),
        .out_valid(valid_out),
        .y        (y_out),
        .ovf      (ovf_out),
        .out_tag  (tag_out)
    );

endmodule

`default_nettype wire
