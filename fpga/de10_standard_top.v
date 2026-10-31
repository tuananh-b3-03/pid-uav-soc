//==============================================================================
// File        : de10_standard_top.v
// Project     : PID-UAV-SoC
// Description : Board wrapper for Terasic DE10-Standard (5CSXFC6D6F31C6).
//                 CLOCK_50  -> SoC clock (50 MHz)
//                 KEY[0]    -> reset (active low: press = reset)
//                 SW[9:0]   -> GPIO_IN
//                 LEDR[9:0] <- GPIO_OUT
//                 UART_TXD  -> GPIO header GPIO[0] (PIN_W15)
//                 UART_RXD  <- GPIO header GPIO[1] (PIN_AK2), weak pull-up
//               Connect a 3.3 V USB-UART adapter: adapter RX <- UART_TXD,
//               adapter TX -> UART_RXD, GND <-> GND. 115200 8N1.
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module de10_standard_top (
    input  wire       CLOCK_50,
    input  wire [3:0] KEY,
    input  wire [9:0] SW,
    output wire [9:0] LEDR,
    output wire       UART_TXD,
    input  wire       UART_RXD
);

    soc_top #(
        .IMEM_INIT_FILE ("firmware.hex"),     // fpga/firmware.hex (sw: make install)
        .CLK_FREQ_HZ    (50_000_000),
        .UART_BAUD      (115_200)
    ) u_soc (
        .clk      (CLOCK_50),
        .rst_n    (KEY[0]),
        .uart_rxd (UART_RXD),
        .uart_txd (UART_TXD),
        .gpio_in  (SW),
        .gpio_out (LEDR)
    );

endmodule

`default_nettype wire
