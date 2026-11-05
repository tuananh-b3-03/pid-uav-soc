//==============================================================================
// File        : tb_clamp_cmp.v
// Project     : PID-UAV-SoC — PID Engine, vplan F3 (unit level)
// Description : Self-checking testbench for rtl/pid/clamp_cmp.v (combinational)
//
//   Vectors : vectors/clamp_vec.hex (python model/gen_unit_vectors.py)
//             word 0 = N, then 5 words per vector: x, lo, hi, y, flags
//             flags bit0 = (x < lo), bit1 = (x > hi); y = fixed.py clamp(x, lo, hi)
//   Output  : "RESULT tb_clamp_cmp ..." + [PASS]/[FAIL]
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module tb_clamp_cmp;

    localparam MAXW = 300_000;
    reg [31:0] mem [0:MAXW-1];

    reg  signed [31:0] x = 32'sd0, lo = 32'sd0, hi = 32'sd0;
    wire               lt, gt;
    wire signed [31:0] y;

    clamp_cmp dut (.x(x), .lo(lo), .hi(hi), .lt(lt), .gt(gt), .y(y));

    integer n, i, err, n_lt, n_gt;
    reg [31:0] ey, ef;

    initial begin
        $readmemh("vectors/clamp_vec.hex", mem);
        n = mem[0];
        if (n <= 0 || 1 + 5*n > MAXW) begin
            $display("[FAIL] tb_clamp_cmp: bad vector file (N = %0d)", n);
            $finish;
        end
        err = 0; n_lt = 0; n_gt = 0;
        for (i = 0; i < n; i = i + 1) begin
            x  = mem[1 + 5*i];
            lo = mem[1 + 5*i + 1];
            hi = mem[1 + 5*i + 2];
            ey = mem[1 + 5*i + 3];
            ef = mem[1 + 5*i + 4];
            #1;
            n_lt = n_lt + lt;
            n_gt = n_gt + gt;
            if (y !== ey || {30'd0, gt, lt} !== ef) begin
                err = err + 1;
                if (err <= 10)
                    $display("  ERR  vec %0d: x=%h lo=%h hi=%h -> y=%h lt=%b gt=%b, exp y=%h flags=%0d",
                             i, x, lo, hi, y, lt, gt, ey, ef);
            end
        end
        $display("RESULT tb_clamp_cmp vectors=%0d checked=%0d mismatches=%0d lt_cases=%0d gt_cases=%0d",
                 n, n, err, n_lt, n_gt);
        if (err == 0) $display("[PASS] tb_clamp_cmp");
        else          $display("[FAIL] tb_clamp_cmp");
        $finish;
    end

endmodule

`default_nettype wire
