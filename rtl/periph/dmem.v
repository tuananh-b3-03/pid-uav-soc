//==============================================================================
// File        : dmem.v
// Project     : PID-UAV-SoC
// Description : 16 KB data memory (4096 x 32-bit) with byte write strobes.
//               - wstrb[3:0] selects byte lanes (SB / SH / SW)
//               - synchronous read: rdata is valid the cycle after addr
//                 (matches riscv_core DMEM_SYNC_READ = 1, dmem_ready = 1)
//               Built from four 4096 x 8 byte banks so that Quartus infers
//               plain M10K RAM with one write enable per bank (portable
//               Verilog-2001 byte-enable inference, 16 x M10K in total).
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module dmem #(
    parameter ADDR_WIDTH = 12                 // 2^12 words = 16 KB
)(
    input  wire                  clk,
    input  wire                  cs,          // chip select (address decoded)
    input  wire                  we,
    input  wire [3:0]            wstrb,
    input  wire [ADDR_WIDTH-1:0] addr,        // word address
    input  wire [31:0]           wdata,
    output wire [31:0]           rdata
);

    localparam DEPTH = (1 << ADDR_WIDTH);

    (* ramstyle = "M10K" *) reg [7:0] bank0 [0:DEPTH-1];
    (* ramstyle = "M10K" *) reg [7:0] bank1 [0:DEPTH-1];
    (* ramstyle = "M10K" *) reg [7:0] bank2 [0:DEPTH-1];
    (* ramstyle = "M10K" *) reg [7:0] bank3 [0:DEPTH-1];

    reg [7:0] q0, q1, q2, q3;

    wire wr = cs & we;

    always @(posedge clk) begin
        if (wr && wstrb[0]) bank0[addr] <= wdata[7:0];
        q0 <= bank0[addr];
    end

    always @(posedge clk) begin
        if (wr && wstrb[1]) bank1[addr] <= wdata[15:8];
        q1 <= bank1[addr];
    end

    always @(posedge clk) begin
        if (wr && wstrb[2]) bank2[addr] <= wdata[23:16];
        q2 <= bank2[addr];
    end

    always @(posedge clk) begin
        if (wr && wstrb[3]) bank3[addr] <= wdata[31:24];
        q3 <= bank3[addr];
    end

    assign rdata = {q3, q2, q1, q0};

endmodule

`default_nettype wire
