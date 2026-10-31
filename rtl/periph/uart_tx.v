//==============================================================================
// File        : uart_tx.v
// Project     : PID-UAV-SoC
// Description : UART transmitter, 8N1, LSB first.
//               Bit period = clks_per_bit clock cycles
//               (434 -> 115200 baud @ 50 MHz, error +0.01 %).
//               A byte is accepted when tx_start = 1 and tx_busy = 0.
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module uart_tx (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [15:0] clks_per_bit,   // >= 2
    input  wire        tx_start,
    input  wire [7:0]  tx_data,
    output wire        tx_busy,
    output reg         txd
);

    localparam S_IDLE  = 2'd0,
               S_START = 2'd1,
               S_DATA  = 2'd2,
               S_STOP  = 2'd3;

    reg [1:0]  state;
    reg [15:0] baud_cnt;
    reg [2:0]  bit_idx;
    reg [7:0]  shreg;

    wire bit_done = (baud_cnt == 16'd0);

    assign tx_busy = (state != S_IDLE);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= S_IDLE;
            baud_cnt <= 16'd0;
            bit_idx  <= 3'd0;
            shreg    <= 8'h00;
            txd      <= 1'b1;               // line idles high
        end else begin
            case (state)
                S_IDLE: begin
                    txd <= 1'b1;
                    if (tx_start) begin
                        shreg    <= tx_data;
                        baud_cnt <= clks_per_bit - 16'd1;
                        txd      <= 1'b0;   // start bit
                        state    <= S_START;
                    end
                end

                S_START: begin
                    if (bit_done) begin
                        baud_cnt <= clks_per_bit - 16'd1;
                        txd      <= shreg[0];
                        bit_idx  <= 3'd0;
                        state    <= S_DATA;
                    end else begin
                        baud_cnt <= baud_cnt - 16'd1;
                    end
                end

                S_DATA: begin
                    if (bit_done) begin
                        baud_cnt <= clks_per_bit - 16'd1;
                        if (bit_idx == 3'd7) begin
                            txd   <= 1'b1;  // stop bit
                            state <= S_STOP;
                        end else begin
                            bit_idx <= bit_idx + 3'd1;
                            shreg   <= {1'b0, shreg[7:1]};
                            txd     <= shreg[1];
                        end
                    end else begin
                        baud_cnt <= baud_cnt - 16'd1;
                    end
                end

                S_STOP: begin
                    if (bit_done) begin
                        state <= S_IDLE;
                    end else begin
                        baud_cnt <= baud_cnt - 16'd1;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
