//==============================================================================
// File        : q_mul.v
// Project     : PID-UAV-SoC — PID Engine
// Description : Fixed-point multiplier, 2-stage pipeline (docs/microarch.md 2.1)
//
//   y = sat32( (a * b + 2^(sh-1)) >>> sh ),   sh = 16 (sh31 = 0) or 31 (sh31 = 1)
//
//   Q16.16 x Q16.16 -> Q16.16 : sh = 16  (P = KP*e, t_db = KD_B*dy)
//   Q1.31  x Q16.16 -> Q16.16 : sh = 31  (t_i = KI_TS*e, t_da = KD_A*D_STATE)
//
//   Bit-exact with model/fixed.py q_mul(): round-half-up, arithmetic shift,
//   saturation. Overflow rule (decisions D5, test_overflow_bit_rule_matches_q_mul):
//     sh = 16 : result fits int32  <=>  r[63:47] all equal
//     sh = 31 : result fits int32  <=>  r[63] == r[62]
//   where r = a*b + 2^(sh-1) as a 64-bit two's complement word. |a*b| <= 2^62,
//   so adding 2^30 never wraps the 64-bit word.
//
//   Timing: operands issued in cycle c (in_valid = 1) -> y/ovf/out_tag valid
//   in cycle c+2 (out_valid = 1). One issue per cycle, no stall.
//     stage 1: p_q = a * b                  (Cyclone V DSP block)
//     stage 2: round, shift, saturate        (ALM logic, registered)
//
//   Data registers have no reset so Quartus can pack p_q into the DSP output
//   registers; only the valid bits are reset (async, active low, as elsewhere).
//
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module q_mul #(
    parameter TAG_W = 4                     // destination tag carried with the op
)(
    input  wire                    clk,
    input  wire                    rst_n,

    input  wire                    in_valid,
    input  wire signed [31:0]      a,
    input  wire signed [31:0]      b,
    input  wire                    sh31,       // 0: shift 16, 1: shift 31
    input  wire        [TAG_W-1:0] in_tag,

    output reg                     out_valid,
    output reg  signed [31:0]      y,
    output reg                     ovf,        // 1 = result saturated
    output reg         [TAG_W-1:0] out_tag
);

    //--------------------------------------------------------------------------
    // Stage 1: full 64-bit signed product
    //--------------------------------------------------------------------------
    reg signed [63:0]  p_q;
    reg                sh31_q;
    reg [TAG_W-1:0]    tag_q;
    reg                v_q;

    always @(posedge clk) begin
        p_q    <= a * b;                     // both operands signed -> signed 64-bit
        sh31_q <= sh31;
        tag_q  <= in_tag;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) v_q <= 1'b0;
        else        v_q <= in_valid;
    end

    //--------------------------------------------------------------------------
    // Stage 2: round half up, arithmetic shift, saturate
    //--------------------------------------------------------------------------
    wire [63:0] rnd   = sh31_q ? 64'h0000_0000_4000_0000 : 64'h0000_0000_0000_8000;
    wire [63:0] r     = p_q + rnd;           // two's complement add, no wrap (see header)

    wire        fit16 = (&r[63:47]) | ~(|r[63:47]);
    wire        fit31 = ~(r[63] ^ r[62]);
    wire        fit   = sh31_q ? fit31 : fit16;

    wire [31:0] y_sh  = sh31_q ? r[62:31] : r[47:16];
    wire [31:0] y_sat = r[63] ? 32'h8000_0000 : 32'h7FFF_FFFF;

    always @(posedge clk) begin
        y       <= fit ? y_sh : y_sat;
        ovf     <= ~fit;
        out_tag <= tag_q;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) out_valid <= 1'b0;
        else        out_valid <= v_q;
    end

endmodule

`default_nettype wire
