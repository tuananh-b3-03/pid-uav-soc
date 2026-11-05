//==============================================================================
// File        : clamp_cmp.v
// Project     : PID-UAV-SoC — PID Engine
// Description : Signed compare / clamp, combinational
//               (docs/microarch.md 2.2, the "CMP" unit).
//
//   lt = (x < lo)    gt = (x > hi)          signed 32-bit compares
//   y  = lt ? lo : gt ? hi : x              = model/fixed.py clamp(x, lo, hi)
//
//   Used by pid_core for the three CMP ops of the schedule:
//     frz   : x = v,     lo = OUT_MIN, hi = OUT_MAX  -> frz = AW_EN & ((gt & e>0) | (lt & e<0))
//     I_new : x = I_c,   lo = I_MIN,   hi = I_MAX    -> I_new = frz ? I_STATE : y
//     u     : x = u_sum, lo = OUT_MIN, hi = OUT_MAX  -> u = y, SAT = lt | gt
//   lo <= hi is guaranteed by CFG_ERR (START refused otherwise); if lo > hi
//   the output is still deterministic (lo wins), matching clamp() in Python.
//
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module clamp_cmp (
    input  wire signed [31:0] x,
    input  wire signed [31:0] lo,
    input  wire signed [31:0] hi,
    output wire               lt,
    output wire               gt,
    output wire signed [31:0] y
);

    assign lt = (x < lo);                   // all operands signed -> signed compare
    assign gt = (x > hi);
    assign y  = lt ? lo : (gt ? hi : x);

endmodule

`default_nettype wire
