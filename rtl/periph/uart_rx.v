//==============================================================================
// File        : uart_rx.v
// Project     : PID-UAV-SoC
// Description : UART receiver, 8N1, LSB first, mid-bit sampling.
//               - 2-FF synchroniser on rxd
//               - start bit re-checked at its centre (glitch rejection)
//               - rx_valid    : 1-cycle pulse, rx_data holds the byte
//               - rx_frame_err: 1-cycle pulse when the stop bit is 0
//               Bit period = clks_per_bit clock cycles (434 = 115200 @ 50 MHz)
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module uart_rx (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [15:0] clks_per_bit,   // >= 4
    input  wire        rxd,
    output reg         rx_valid,
    output reg  [7:0]  rx_data,
    output reg         rx_frame_err
);

    localparam S_IDLE  = 2'd0,
               S_START = 2'd1,
               S_DATA  = 2'd2,
               S_STOP  = 2'd3;

    // Synchroniser (line idles high)
    reg rxd_m, rxd_s;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rxd_m <= 1'b1;
            rxd_s <= 1'b1;
        end else begin
            rxd_m <= rxd;
            rxd_s <= rxd_m;
        end
    end

    reg [1:0]  state;
    reg [15:0] baud_cnt;
    reg [2:0]  bit_idx;
    reg [7:0]  shreg;

    wire sample = (baud_cnt == 16'd0);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= S_IDLE;
            baud_cnt     <= 16'd0;
            bit_idx      <= 3'd0;
            shreg        <= 8'h00;
            rx_data      <= 8'h00;
            rx_valid     <= 1'b0;
            rx_frame_err <= 1'b0;
        end else begin
            rx_valid     <= 1'b0;
            rx_frame_err <= 1'b0;

            case (state)
                S_IDLE: begin
                    if (!rxd_s) begin                       // falling edge
                        baud_cnt <= {1'b0, clks_per_bit[15:1]} - 16'd1;  // half bit
                        state    <= S_START;
                    end
                end

                S_START: begin
                    if (sample) begin
                        if (!rxd_s) begin                   // still low: valid start
                            baud_cnt <= clks_per_bit - 16'd1;
                            bit_idx  <= 3'd0;
                            state    <= S_DATA;
                        end else begin
                            state    <= S_IDLE;             // glitch
                        end
                    end else begin
                        baud_cnt <= baud_cnt - 16'd1;
                    end
                end

                S_DATA: begin
                    if (sample) begin
                        shreg    <= {rxd_s, shreg[7:1]};
                        baud_cnt <= clks_per_bit - 16'd1;
                        if (bit_idx == 3'd7)
                            state <= S_STOP;
                        else
                            bit_idx <= bit_idx + 3'd1;
                    end else begin
                        baud_cnt <= baud_cnt - 16'd1;
                    end
                end

                S_STOP: begin
                    if (sample) begin
                        if (rxd_s) begin
                            rx_data  <= shreg;
                            rx_valid <= 1'b1;
                        end else begin
                            rx_frame_err <= 1'b1;
                        end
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
