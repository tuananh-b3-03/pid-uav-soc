//==============================================================================
// File        : cyc_cnt.v
// Project     : PID-UAV-SoC
// Description : 64-bit free-running cycle counter (MMIO). The core has no
//               Zicsr / rdcycle, so firmware measures latency through this.
//
//   Register map (byte offset):
//   0x00 CYC_LO  R  counter[31:0]   (reading CYC_LO snapshots counter[63:32])
//                W  any write clears the counter to 0
//   0x04 CYC_HI  R  counter[63:32] captured at the last CYC_LO read
//                   (read LO then HI for a consistent 64-bit value)
//
//   Bus timing: single-cycle accept, registered read data (+1 cycle).
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module cyc_cnt (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        sel,
    input  wire        we,
    input  wire        re,
    input  wire [2:0]  addr,          // byte offset [2:0]
    output reg  [31:0] rdata
);

    reg [63:0] count;
    reg [31:0] hi_snap;

    wire rd_lo = sel & re & (addr[2] == 1'b0);
    wire rd_hi = sel & re & (addr[2] == 1'b1);
    wire clr   = sel & we & (addr[2] == 1'b0);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            count   <= 64'd0;
            hi_snap <= 32'd0;
            rdata   <= 32'd0;
        end else begin
            count <= clr ? 64'd0 : count + 64'd1;
            if (rd_lo) begin
                rdata   <= count[31:0];
                hi_snap <= count[63:32];
            end else if (rd_hi) begin
                rdata   <= hi_snap;
            end
        end
    end

endmodule

`default_nettype wire
