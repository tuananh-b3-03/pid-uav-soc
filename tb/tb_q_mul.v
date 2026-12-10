//==============================================================================
// File        : tb_q_mul.v
// Project     : PID-UAV-SoC — PID Engine, vplan F1
// Description : Self-checking testbench for rtl/pid/q_mul.v
//
//   Vectors : vectors/qmul_vec.hex (python model/gen_unit_vectors.py)
//             word 0 = N, then 5 words per vector: a, b, sh31, y, ovf
//             expected values come from model/fixed.py q_mul().
//   Checks  : y and ovf of every vector (0 mismatch), latency exactly 2 cycles,
//             every issued op comes out exactly once, back-to-back issue with
//             random bubbles (1 in 8 cycles); garbage operands during bubbles.
//   Output  : one line "RESULT tb_q_mul ..." + [PASS]/[FAIL] for parse_unit_log.py
//
//   Run (from tb/): vsim -c -do run_unit.do
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module tb_q_mul;

    localparam MAXW  = 1_100_000;          // >= 1 + 5*N
    localparam MAXN  = 220_000;
    localparam TAG_W = 18;                 // vector index travels as the tag
    integer LAT;                               // +lat=<n> (P2: 3-stage q_mul), default 2
    initial if (!$value$plusargs("lat=%d", LAT)) LAT = 2;

    reg [31:0] mem  [0:MAXW-1];
    reg [31:0] icyc [0:MAXN-1];            // issue cycle of each vector
    reg        seen [0:MAXN-1];

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #10 clk = ~clk;                 // 50 MHz

    reg                     in_valid = 1'b0;
    reg  signed [31:0]      a = 32'sd0, b = 32'sd0;
    reg                     sh31 = 1'b0;
    reg         [TAG_W-1:0] in_tag = {TAG_W{1'b0}};
    wire                    out_valid;
    wire signed [31:0]      y;
    wire                    ovf;
    wire        [TAG_W-1:0] out_tag;

    q_mul #(.TAG_W(TAG_W)) dut (
        .clk(clk), .rst_n(rst_n),
        .in_valid(in_valid), .a(a), .b(b), .sh31(sh31), .in_tag(in_tag),
        .out_valid(out_valid), .y(y), .ovf(ovf), .out_tag(out_tag)
    );

    integer n, i, cyc, issued, checked, err_val, err_lat, err_dup, bubbles, seed, idx, k;
    reg [31:0] ey, eo;

    // Check outputs on the falling edge (outputs of the last rising edge are stable)
    task check_out;
        begin
            if (out_valid) begin
                idx = out_tag;
                ey  = mem[1 + 5*idx + 3];
                eo  = mem[1 + 5*idx + 4];
                if (seen[idx]) err_dup = err_dup + 1;
                seen[idx] = 1'b1;
                if (cyc - icyc[idx] != LAT) begin
                    err_lat = err_lat + 1;
                    if (err_lat <= 5) $display("  LAT  vec %0d: issued c%0d, out c%0d", idx, icyc[idx], cyc);
                end
                if (y !== ey || {31'd0, ovf} !== eo) begin
                    err_val = err_val + 1;
                    if (err_val <= 10)
                        $display("  ERR  vec %0d: a=%h b=%h sh31=%0d -> y=%h ovf=%b, exp y=%h ovf=%0d",
                                 idx, mem[1+5*idx], mem[1+5*idx+1], mem[1+5*idx+2][0], y, ovf, ey, eo[0]);
                end
                checked = checked + 1;
            end
        end
    endtask

    initial begin
        $readmemh("vectors/qmul_vec.hex", mem);
        n = mem[0];
        if (n <= 0 || n > MAXN || 1 + 5*n > MAXW) begin
            $display("[FAIL] tb_q_mul: bad vector file (N = %0d)", n);
            $finish;
        end
        for (k = 0; k < n; k = k + 1) seen[k] = 1'b0;
        cyc = 0; issued = 0; checked = 0; err_val = 0; err_lat = 0; err_dup = 0; bubbles = 0;
        seed = 20261112;

        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        @(negedge clk);

        i = 0;
        while (i < n || checked < issued) begin
            check_out;
            // drive the next op (or a bubble) for the coming rising edge
            if (i < n && ($random(seed) & 7) != 0) begin
                in_valid = 1'b1;
                a        = mem[1 + 5*i];
                b        = mem[1 + 5*i + 1];
                sh31     = mem[1 + 5*i + 2][0];
                in_tag   = i;
                icyc[i]  = cyc;
                i = i + 1;
                issued = issued + 1;
            end else begin
                in_valid = 1'b0;
                a = $random(seed); b = $random(seed);        // garbage must not leak out
                if (i < n) bubbles = bubbles + 1;
            end
            @(negedge clk);
            cyc = cyc + 1;
            if (cyc > 4 * n + 100) begin
                $display("  TIMEOUT: issued %0d, checked %0d", issued, checked);
                i = n; issued = checked;
            end
        end
        in_valid = 1'b0;
        repeat (4) begin                                       // nothing more may come out
            check_out;
            @(negedge clk);
            cyc = cyc + 1;
        end

        $display("RESULT tb_q_mul vectors=%0d checked=%0d mismatches=%0d latency_err=%0d dup=%0d bubbles=%0d cycles=%0d",
                 n, checked, err_val, err_lat, err_dup, bubbles, cyc);
        if (checked == n && err_val == 0 && err_lat == 0 && err_dup == 0)
            $display("[PASS] tb_q_mul");
        else
            $display("[FAIL] tb_q_mul");
        $finish;
    end

endmodule

`default_nettype wire
