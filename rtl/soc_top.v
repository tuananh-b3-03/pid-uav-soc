//==============================================================================
// File        : soc_top.v
// Project     : PID-UAV-SoC  (Intel Cyclone V 5CSXFC6D6F31C6N, DE10-Standard)
// Description : SoC top level: RV32I core + IMEM + DMEM + UART + GPIO +
//               cycle counter + MMIO slave port for the PID accelerator.
//
//------------------------------------------------------------------------------
// MEMORY MAP
//------------------------------------------------------------------------------
//  0x0000_0000 - 0x0000_3FFF  IMEM 16 KB  (instruction fetch + read-only data)
//  0x0001_0000 - 0x0001_3FFF  DMEM 16 KB  (read/write, byte strobes)
//  0x0002_0000 - 0x0002_00FF  PID engine MMIO (256 B, see "PID SLAVE PORT")
//  0x0002_0100 - 0x0002_01FF  UART & GPIO MMIO
//      0x0002_0100  UART_TXDATA   W
//      0x0002_0104  UART_RXDATA   R
//      0x0002_0108  UART_STATUS   R/W1C
//      0x0002_010C  UART_BAUDDIV  R/W
//      0x0002_0140  GPIO_OUT      R/W  [9:0] -> gpio_out (LEDR)
//      0x0002_0144  GPIO_IN       R    [9:0] <- gpio_in  (SW), synchronised
//      0x0002_0150  CYC_LO        R (W = clear)
//      0x0002_0154  CYC_HI        R
//  Anything else: writes ignored, reads return 0, no stall.
//
//------------------------------------------------------------------------------
// PID SLAVE PORT  (0x0002_0000 - 0x0002_00FF)
//------------------------------------------------------------------------------
//  Define the macro PID_MMIO_PRESENT (Quartus: Assignments > Settings >
//  Verilog HDL Input > Macros, ModelSim: vlog +define+PID_MMIO_PRESENT)
//  and add rtl/pid/pid_mmio.v (plus its sub-modules) to the project:
//
//    module pid_mmio (           // rtl/pid/pid_mmio.v
//        input  wire        clk,
//        input  wire        rst_n,
//        input  wire        sel,     // address is inside the PID window
//        input  wire        we,      // write request  (qualified by sel)
//        input  wire        re,      // read  request  (qualified by sel)
//        input  wire [7:0]  addr,    // byte offset inside the window
//        input  wire [31:0] wdata,   // lane-aligned write data
//        input  wire [3:0]  wstrb,   // byte enables (0000 on reads)
//        output wire [31:0] rdata,   // read data, valid the cycle AFTER accept
//        output wire        ready    // 1 = request accepted on this edge
//    );
//
//    Handshake: sel/we/re/addr/wdata/wstrb are held stable by the core until
//    the rising edge where ready = 1. Drive ready = 1 for single-cycle
//    registers; drive it low to insert wait states (the whole CPU pipeline
//    stalls). Write side effects (e.g. START) happen on the accept edge.
//    Suggested register layout (Q16.16 unless noted):
//      0x00 CTRL (bit0 START, bit1 CLEAR_STATE)   0x04 STATUS (bit0 BUSY, bit1 DONE)
//      0x10.. ROLL  : KP, KI*Ts (Q1.31), KD, SETPOINT, MEASURE, OUTPUT, ...
//      0x40.. PITCH : same layout             0x70.. YAW : same layout
//
//  Without PID_MMIO_PRESENT, a 64 x 32-bit read/write register bank answers
//  in the window (same handshake, ready = 1), so firmware and the testbench
//  can exercise the PID MMIO path before the accelerator exists.
//
//------------------------------------------------------------------------------
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module soc_top #(
    parameter IMEM_INIT_FILE = "firmware.hex",
    parameter CLK_FREQ_HZ    = 50_000_000,
    parameter UART_BAUD      = 115_200,
    // IMEM size = 2^IMEM_AW words. 12 = 16 KB (FPGA build, default).
    // 13 = 32 KB is for simulation only (sw/link_sim32k.ld), used to measure the
    // soft-float baseline, which does not fit 16 KB. Never set 13 in Quartus.
    parameter IMEM_AW        = 12
)(
    input  wire       clk,            // 50 MHz (DE10-Standard CLOCK_50)
    input  wire       rst_n,          // active-low reset (e.g. KEY[0])

    input  wire       uart_rxd,       // UART RX (GPIO header / USB-UART dongle)
    output wire       uart_txd,       // UART TX

    input  wire [9:0] gpio_in,        // e.g. SW[9:0]
    output wire [9:0] gpio_out        // e.g. LEDR[9:0]
);

    //==========================================================================
    // Reset synchroniser: asynchronous assert, synchronous de-assert
    //==========================================================================
    reg [1:0] rst_sync;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) rst_sync <= 2'b00;
        else        rst_sync <= {rst_sync[0], 1'b1};
    end
    wire sys_rst_n = rst_sync[1];

    //==========================================================================
    // RISC-V core
    //==========================================================================
    wire [31:0] imem_addr;
    wire [31:0] imem_rdata;
    wire [31:0] dmem_addr;
    wire [31:0] dmem_wdata;
    wire [3:0]  dmem_wstrb;
    wire        dmem_we;
    wire        dmem_re;
    reg  [31:0] dmem_rdata;
    wire        dmem_ready;

    riscv_core #(
        .RESET_VECTOR   (32'h0000_0000),
        .IMEM_SYNC_READ (1),
        .DMEM_SYNC_READ (1)
    ) u_core (
        .clk        (clk),
        .rst_n      (sys_rst_n),
        .imem_addr  (imem_addr),
        .imem_rdata (imem_rdata),
        .dmem_addr  (dmem_addr),
        .dmem_wdata (dmem_wdata),
        .dmem_wstrb (dmem_wstrb),
        .dmem_we    (dmem_we),
        .dmem_re    (dmem_re),
        .dmem_rdata (dmem_rdata),
        .dmem_ready (dmem_ready)
    );

    //==========================================================================
    // Address decoder
    //==========================================================================
    wire sel_imem = (dmem_addr[31:IMEM_AW+2] == {(30-IMEM_AW){1'b0}}); // 0x0000_0000 +16K (IMEM_AW = 12)
    wire sel_dmem = (dmem_addr[31:14] == 18'h00004);       // 0x0001_0000 +16K
    wire sel_pid  = (dmem_addr[31:8]  == 24'h000200);      // 0x0002_0000 +256
    wire sel_io   = (dmem_addr[31:8]  == 24'h000201);      // 0x0002_0100 +256
    wire sel_uart = sel_io & (dmem_addr[7:4] == 4'h0);     // 0x0002_0100 +16
    wire sel_gpio = sel_io & (dmem_addr[7:4] == 4'h4);     // 0x0002_0140 +16
    wire sel_cyc  = sel_io & (dmem_addr[7:4] == 4'h5);     // 0x0002_0150 +16

    localparam [2:0] RS_NONE = 3'd0,
                     RS_IMEM = 3'd1,
                     RS_DMEM = 3'd2,
                     RS_PID  = 3'd3,
                     RS_UART = 3'd4,
                     RS_GPIO = 3'd5,
                     RS_CYC  = 3'd6;

    wire pid_ready;

    // Only the PID window may insert wait states
    assign dmem_ready = sel_pid ? pid_ready : 1'b1;

    // Remember which slave answers the read accepted on this edge
    reg [2:0] rsel_q;
    always @(posedge clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            rsel_q <= RS_NONE;
        end else if (dmem_re && dmem_ready) begin
            if      (sel_imem) rsel_q <= RS_IMEM;
            else if (sel_dmem) rsel_q <= RS_DMEM;
            else if (sel_pid)  rsel_q <= RS_PID;
            else if (sel_uart) rsel_q <= RS_UART;
            else if (sel_gpio) rsel_q <= RS_GPIO;
            else if (sel_cyc)  rsel_q <= RS_CYC;
            else               rsel_q <= RS_NONE;
        end
    end

    //==========================================================================
    // IMEM (instruction port + read-only data port)
    //==========================================================================
    wire [31:0] imem_d_rdata;

    imem #(
        .INIT_FILE  (IMEM_INIT_FILE),
        .ADDR_WIDTH (IMEM_AW)
    ) u_imem (
        .clk     (clk),
        .i_addr  (imem_addr[IMEM_AW+1:2]),
        .i_rdata (imem_rdata),
        .d_addr  (dmem_addr[IMEM_AW+1:2]),
        .d_rdata (imem_d_rdata)
    );

    //==========================================================================
    // DMEM
    //==========================================================================
    wire [31:0] dmem_q;

    dmem #(
        .ADDR_WIDTH (12)
    ) u_dmem (
        .clk   (clk),
        .cs    (sel_dmem),
        .we    (dmem_we),
        .wstrb (dmem_wstrb),
        .addr  (dmem_addr[13:2]),
        .wdata (dmem_wdata),
        .rdata (dmem_q)
    );

    //==========================================================================
    // UART
    //==========================================================================
    wire [31:0] uart_rdata;

    uart #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .BAUD_RATE   (UART_BAUD)
    ) u_uart (
        .clk   (clk),
        .rst_n (sys_rst_n),
        .sel   (sel_uart),
        .we    (dmem_we),
        .re    (dmem_re),
        .addr  (dmem_addr[3:0]),
        .wdata (dmem_wdata),
        .wstrb (dmem_wstrb),
        .rdata (uart_rdata),
        .rxd   (uart_rxd),
        .txd   (uart_txd)
    );

    //==========================================================================
    // GPIO (0x0002_0140 OUT, 0x0002_0144 IN)
    //==========================================================================
    reg  [9:0]  gpio_out_q;
    reg  [9:0]  gpio_in_m, gpio_in_s;
    reg  [31:0] gpio_rdata;

    always @(posedge clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            gpio_out_q <= 10'd0;
            gpio_in_m  <= 10'd0;
            gpio_in_s  <= 10'd0;
            gpio_rdata <= 32'd0;
        end else begin
            gpio_in_m <= gpio_in;
            gpio_in_s <= gpio_in_m;

            if (sel_gpio && dmem_we && dmem_addr[3:2] == 2'd0) begin
                if (dmem_wstrb[0]) gpio_out_q[7:0] <= dmem_wdata[7:0];
                if (dmem_wstrb[1]) gpio_out_q[9:8] <= dmem_wdata[9:8];
            end

            if (sel_gpio && dmem_re) begin
                case (dmem_addr[3:2])
                    2'd0   : gpio_rdata <= {22'd0, gpio_out_q};
                    2'd1   : gpio_rdata <= {22'd0, gpio_in_s};
                    default: gpio_rdata <= 32'd0;
                endcase
            end
        end
    end

    assign gpio_out = gpio_out_q;

    //==========================================================================
    // Cycle counter (0x0002_0150 CYC_LO, 0x0002_0154 CYC_HI)
    //==========================================================================
    wire [31:0] cyc_rdata;

    cyc_cnt u_cyc (
        .clk   (clk),
        .rst_n (sys_rst_n),
        .sel   (sel_cyc),
        .we    (dmem_we),
        .re    (dmem_re),
        .addr  (dmem_addr[2:0]),
        .rdata (cyc_rdata)
    );

    //==========================================================================
    // PID ENGINE MMIO SLAVE PORT (0x0002_0000 - 0x0002_00FF)
    //==========================================================================
    wire        pid_sel   = sel_pid;
    wire        pid_we    = sel_pid & dmem_we;
    wire        pid_re    = sel_pid & dmem_re;
    wire [7:0]  pid_addr  = dmem_addr[7:0];
    wire [31:0] pid_wdata = dmem_wdata;
    wire [3:0]  pid_wstrb = dmem_wstrb;
    wire [31:0] pid_rdata;

`ifdef PID_MMIO_PRESENT
    pid_mmio u_pid (
        .clk   (clk),
        .rst_n (sys_rst_n),
        .sel   (pid_sel),
        .we    (pid_we),
        .re    (pid_re),
        .addr  (pid_addr),
        .wdata (pid_wdata),
        .wstrb (pid_wstrb),
        .rdata (pid_rdata),
        .ready (pid_ready)
    );
`else
    // Default slave: 64 x 32-bit scratch registers with byte strobes
    reg [31:0] pid_regs [0:63];
    reg [31:0] pid_rdata_q;

    always @(posedge clk) begin
        if (pid_sel && pid_we) begin
            if (pid_wstrb[0]) pid_regs[pid_addr[7:2]][7:0]   <= pid_wdata[7:0];
            if (pid_wstrb[1]) pid_regs[pid_addr[7:2]][15:8]  <= pid_wdata[15:8];
            if (pid_wstrb[2]) pid_regs[pid_addr[7:2]][23:16] <= pid_wdata[23:16];
            if (pid_wstrb[3]) pid_regs[pid_addr[7:2]][31:24] <= pid_wdata[31:24];
        end
        if (pid_sel && pid_re)
            pid_rdata_q <= pid_regs[pid_addr[7:2]];
    end

    assign pid_rdata = pid_rdata_q;
    assign pid_ready = 1'b1;
`endif

    //==========================================================================
    // Read-data return mux (registered slave outputs, selected by rsel_q)
    //==========================================================================
    always @(*) begin
        case (rsel_q)
            RS_IMEM: dmem_rdata = imem_d_rdata;
            RS_DMEM: dmem_rdata = dmem_q;
            RS_PID : dmem_rdata = pid_rdata;
            RS_UART: dmem_rdata = uart_rdata;
            RS_GPIO: dmem_rdata = gpio_rdata;
            RS_CYC : dmem_rdata = cyc_rdata;
            default: dmem_rdata = 32'h0000_0000;
        endcase
    end

endmodule

`default_nettype wire
