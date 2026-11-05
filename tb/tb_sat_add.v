//==============================================================================
// File        : tb_sat_add.v
// Project     : PID-UAV-SoC — PID Engine, vplan F2
// Description : Self-checking testbench for rtl/pid/sat_addsub.v (combinational)
//
//   Vectors : vectors/satadd_vec.hex (python model/gen_unit_vectors.py)
//             word 0 = N, then 5 words per vector: a, b, sub, y, ovf
//             expected values from model/fixed.py q_add() / q_sub().
//   Output  : "RESULT tb_sat_add ..." + [PASS]/[FAIL]
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module tb_sat_add;

    localparam MAXW = 600_000;
    reg [31:0] mem [0:MAXW-1];

    reg  signed [31:0] a = 32'sd0, b = 32'sd0;
    reg                sub = 1'b0;
    wire signed [31:0] y;
    wire               ovf;

    sat_addsub dut (.a(a), .b(b), .sub(sub), .y(y), .ovf(ovf));

    integer n, i, err, n_ovf;
    reg [31:0] ey, eo;

    initial begin
        $readmemh("vectors/satadd_vec.hex", mem);
        n = mem[0];
        if (n <= 0 || 1 + 5*n > MAXW) begin
            $display("[FAIL] tb_sat_add: bad vector file (N = %0d)", n);
            $finish;
        end
        err = 0; n_ovf = 0;
        for (i = 0; i < n; i = i + 1) begin
            a   = mem[1 + 5*i];
            b   = mem[1 + 5*i + 1];
            sub = mem[1 + 5*i + 2][0];
            ey  = mem[1 + 5*i + 3];
            eo  = mem[1 + 5*i + 4];
            #1;
            if (ovf) n_ovf = n_ovf + 1;
            if (y !== ey || {31'd0, ovf} !== eo) begin
                err = err + 1;
                if (err <= 10)
                    $display("  ERR  vec %0d: a=%h b=%h sub=%0d -> y=%h ovf=%b, exp y=%h ovf=%0d",
                             i, a, b, sub, y, ovf, ey, eo[0]);
            end
        end
        $display("RESULT tb_sat_add vectors=%0d checked=%0d mismatches=%0d ovf_cases=%0d", n, n, err, n_ovf);
        if (err == 0) $display("[PASS] tb_sat_add");
        else          $display("[FAIL] tb_sat_add");
        $finish;
    end

endmodule

`default_nettype wire
