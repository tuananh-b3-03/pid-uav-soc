//==============================================================================
// File        : regfile.v
// Project     : PID-UAV-SoC
// Description : 32 x 32-bit integer register file for RV32I.
//               - x0 hard-wired to zero (writes ignored, reads return 0)
//               - 2 asynchronous read ports (Decode stage)
//               - 1 synchronous write port (Write-Back stage)
//               - Internal write-through bypass: if WB writes the register that
//                 ID is reading in the same cycle, the new value is returned.
//                 This removes the WB->ID structural/RAW hazard without needing
//                 a "write on negedge" register file.
// Standard    : Verilog-2001
// Notes       : Asynchronous reads + reset => implemented in logic/FFs on
//               Cyclone V (~1 K registers), which is fine for this device.
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module regfile (
    input  wire        clk,
    input  wire        rst_n,

    // Read port 1
    input  wire [4:0]  rs1_addr,
    output wire [31:0] rs1_data,

    // Read port 2
    input  wire [4:0]  rs2_addr,
    output wire [31:0] rs2_data,

    // Write port
    input  wire        we,
    input  wire [4:0]  rd_addr,
    input  wire [31:0] rd_data
);

    reg [31:0] regs [0:31];
    integer    i;

    wire wr_valid = we && (rd_addr != 5'd0);

    // Synchronous write, asynchronous active-low reset
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 32; i = i + 1)
                regs[i] <= 32'h0000_0000;
        end else if (wr_valid) begin
            regs[rd_addr] <= rd_data;
        end
    end

    // Asynchronous read with write-through bypass
    assign rs1_data = (rs1_addr == 5'd0)                  ? 32'h0000_0000 :
                      (wr_valid && (rd_addr == rs1_addr)) ? rd_data       :
                                                            regs[rs1_addr];

    assign rs2_data = (rs2_addr == 5'd0)                  ? 32'h0000_0000 :
                      (wr_valid && (rd_addr == rs2_addr)) ? rd_data       :
                                                            regs[rs2_addr];

endmodule

`default_nettype wire
