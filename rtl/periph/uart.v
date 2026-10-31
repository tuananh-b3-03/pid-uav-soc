//==============================================================================
// File        : uart.v
// Project     : PID-UAV-SoC
// Description : MMIO UART (8N1) = uart_tx + uart_rx + register interface.
//
//   Register map (byte offset from UART base 0x0002_0100):
//   0x00 TXDATA  W  [7:0] byte to send. Accepted only when STATUS.TX_READY=1
//                   (writes while full are dropped). Reads as 0.
//   0x04 RXDATA  R  [7:0] last received byte. Reading clears STATUS.RX_VALID.
//   0x08 STATUS  R  bit0 TX_READY  : holding register empty, TXDATA can be written
//                   bit1 TX_BUSY   : a byte is being shifted out or is waiting
//                   bit2 RX_VALID  : RXDATA holds an unread byte
//                   bit3 RX_OVERRUN: (sticky) byte received while RX_VALID=1
//                   bit4 RX_FRAME  : (sticky) stop bit was 0
//                W  write 1 to bit3 / bit4 clears the sticky flag
//   0x0C BAUDDIV RW [15:0] clocks per bit (reset = CLK_FREQ_HZ / BAUD_RATE)
//
//   Bus timing: single-cycle accept (ready = 1), registered read data valid
//   the cycle after the access (riscv_core DMEM_SYNC_READ = 1).
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module uart #(
    parameter CLK_FREQ_HZ = 50_000_000,
    parameter BAUD_RATE   = 115_200
)(
    input  wire        clk,
    input  wire        rst_n,

    // MMIO slave
    input  wire        sel,
    input  wire        we,
    input  wire        re,
    input  wire [3:0]  addr,          // byte offset [3:0]
    input  wire [31:0] wdata,
    input  wire [3:0]  wstrb,
    output reg  [31:0] rdata,

    // Serial pins
    input  wire        rxd,
    output wire        txd
);

    localparam [15:0] DEFAULT_DIV = (CLK_FREQ_HZ + BAUD_RATE / 2) / BAUD_RATE;

    localparam [1:0] REG_TXDATA  = 2'd0,
                     REG_RXDATA  = 2'd1,
                     REG_STATUS  = 2'd2,
                     REG_BAUDDIV = 2'd3;

    wire [1:0] reg_idx = addr[3:2];
    wire       wr      = sel & we;
    wire       rd      = sel & re;

    //--------------------------------------------------------------------------
    // Registers
    //--------------------------------------------------------------------------
    reg  [15:0] baud_div;
    reg  [7:0]  tx_hold;
    reg         tx_hold_full;
    reg  [7:0]  rx_buf;
    reg         rx_valid_q;
    reg         rx_overrun;
    reg         rx_frame;

    wire        tx_core_busy;
    wire        tx_start = tx_hold_full & ~tx_core_busy;
    wire        rx_strobe;
    wire [7:0]  rx_byte;
    wire        rx_ferr;

    wire tx_ready = ~tx_hold_full;
    wire tx_busy  = tx_hold_full | tx_core_busy;

    //--------------------------------------------------------------------------
    // TX / RX engines
    //--------------------------------------------------------------------------
    uart_tx u_tx (
        .clk          (clk),
        .rst_n        (rst_n),
        .clks_per_bit (baud_div),
        .tx_start     (tx_start),
        .tx_data      (tx_hold),
        .tx_busy      (tx_core_busy),
        .txd          (txd)
    );

    uart_rx u_rx (
        .clk          (clk),
        .rst_n        (rst_n),
        .clks_per_bit (baud_div),
        .rxd          (rxd),
        .rx_valid     (rx_strobe),
        .rx_data      (rx_byte),
        .rx_frame_err (rx_ferr)
    );

    //--------------------------------------------------------------------------
    // Register writes / status update
    //--------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            baud_div     <= DEFAULT_DIV;
            tx_hold      <= 8'h00;
            tx_hold_full <= 1'b0;
            rx_buf       <= 8'h00;
            rx_valid_q   <= 1'b0;
            rx_overrun   <= 1'b0;
            rx_frame     <= 1'b0;
        end else begin
            // TX holding register -> shifter
            if (tx_start)
                tx_hold_full <= 1'b0;
            if (wr && reg_idx == REG_TXDATA && wstrb[0] && !tx_hold_full) begin
                tx_hold      <= wdata[7:0];
                tx_hold_full <= 1'b1;
            end

            // Baud divisor
            if (wr && reg_idx == REG_BAUDDIV) begin
                if (wstrb[0]) baud_div[7:0]  <= wdata[7:0];
                if (wstrb[1]) baud_div[15:8] <= wdata[15:8];
            end

            // Sticky error clear (write-1-to-clear)
            if (wr && reg_idx == REG_STATUS && wstrb[0]) begin
                if (wdata[3]) rx_overrun <= 1'b0;
                if (wdata[4]) rx_frame   <= 1'b0;
            end

            // RX: reading RXDATA clears RX_VALID; a new byte has priority
            if (rd && reg_idx == REG_RXDATA)
                rx_valid_q <= 1'b0;
            if (rx_strobe) begin
                rx_buf     <= rx_byte;
                rx_valid_q <= 1'b1;
                if (rx_valid_q && !(rd && reg_idx == REG_RXDATA))
                    rx_overrun <= 1'b1;
            end
            if (rx_ferr)
                rx_frame <= 1'b1;
        end
    end

    //--------------------------------------------------------------------------
    // Registered read data
    //--------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rdata <= 32'h0000_0000;
        end else if (rd) begin
            case (reg_idx)
                REG_RXDATA : rdata <= {24'h000000, rx_buf};
                REG_STATUS : rdata <= {27'd0, rx_frame, rx_overrun, rx_valid_q,
                                       tx_busy, tx_ready};
                REG_BAUDDIV: rdata <= {16'h0000, baud_div};
                default    : rdata <= 32'h0000_0000;
            endcase
        end
    end

endmodule

`default_nettype wire
