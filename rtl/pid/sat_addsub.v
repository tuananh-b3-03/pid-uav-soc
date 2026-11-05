//==============================================================================
// File        : sat_addsub.v
// Project     : PID-UAV-SoC — PID Engine
// Description : 32-bit saturating add / subtract, combinational
//               (docs/microarch.md 2.2, the "ALU").
//
//   y = sat32(a + b)  (sub = 0)      y = sat32(a - b)  (sub = 1)
//   ovf = 1 when the exact result does not fit int32 (y is then clamped).
//
//   Bit-exact with model/fixed.py q_add() / q_sub(): both operands are sign-
//   extended to 33 bits, the 33-bit result is exact, and it fits int32 iff
//   s[32] == s[31]. The result register lives in pid_core (latency 1 there).
//
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module sat_addsub (
    input  wire signed [31:0] a,
    input  wire signed [31:0] b,
    input  wire               sub,
    output wire signed [31:0] y,
    output wire               ovf
);

    wire [32:0] ax = {a[31], a};
    wire [32:0] bx = {b[31], b};
    wire [32:0] s  = sub ? (ax - bx) : (ax + bx);

    assign ovf = s[32] ^ s[31];
    assign y   = ovf ? (s[32] ? 32'h8000_0000 : 32'h7FFF_FFFF) : s[31:0];

endmodule

`default_nettype wire
