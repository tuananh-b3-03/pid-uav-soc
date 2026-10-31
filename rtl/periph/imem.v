//==============================================================================
// File        : imem.v
// Project     : PID-UAV-SoC
// Description : 16 KB instruction memory (4096 x 32-bit), dual read port ROM.
//                 Port I : instruction fetch (riscv_core imem bus)
//                 Port D : read-only data access (lw/lh/lb of .rodata and the
//                          .data load image copied to DMEM by crt0.S)
//               Both ports are synchronous: q <= mem[addr] on every clock,
//               matching riscv_core IMEM_SYNC_READ = 1 / DMEM_SYNC_READ = 1.
//               Inferred by Quartus as a 2-port ROM in Cyclone V M10K blocks
//               (16 x M10K), initialised from INIT_FILE.
// Standard    : Verilog-2001
// Notes       : INIT_FILE holds one 32-bit hex word per line (word 0 at
//               address 0x0000_0000), e.g. produced by sw/bin2hex.py.
//               In Quartus the file is looked up relative to the project dir.
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module imem #(
    parameter INIT_FILE  = "firmware.hex",
    parameter ADDR_WIDTH = 12                 // 2^12 words = 16 KB
)(
    input  wire                  clk,

    // Port I : instruction fetch
    input  wire [ADDR_WIDTH-1:0] i_addr,      // word address
    output reg  [31:0]           i_rdata,

    // Port D : data-bus read
    input  wire [ADDR_WIDTH-1:0] d_addr,      // word address
    output reg  [31:0]           d_rdata
);

    localparam DEPTH = (1 << ADDR_WIDTH);

    (* ramstyle = "M10K" *) reg [31:0] mem [0:DEPTH-1];

    integer k;
    initial begin
        // Unused words decode as NOP (ADDI x0,x0,0)
        for (k = 0; k < DEPTH; k = k + 1)
            mem[k] = 32'h0000_0013;
        $readmemh(INIT_FILE, mem);
    end

    always @(posedge clk) begin
        i_rdata <= mem[i_addr];
    end

    always @(posedge clk) begin
        d_rdata <= mem[d_addr];
    end

endmodule

`default_nettype wire
