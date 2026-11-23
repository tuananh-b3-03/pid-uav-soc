//==============================================================================
// File        : tb_pid_mmio.v
// Project     : PID-UAV-SoC — PID Engine, vplan F6
// Description : Directed tests of pid_mmio (register map, access types, wstrb,
//               writes while BUSY, CFG_ERR, SOFT_RST, CH_EN, DONE/BUSY timing).
//               The 8 mandatory cases of docs/vplan.md; the scenarios are the
//               MMIO tests of model/test_pid_arch.py.
//   Output : "RESULT tb_pid_mmio cases=8 failed=<n> checks=<m>" + [PASS]/[FAIL]
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module tb_pid_mmio;
    // P2: cycles per channel of the RTL under test (+cpc=<n>, default = locked v1.1 schedule)
    integer cpc;
    initial if (!$value$plusargs("cpc=%d", cpc)) cpc = 14;

    reg        clk = 1'b0, rst_n = 1'b0;
    reg        sel = 1'b0, we = 1'b0, re = 1'b0;
    reg  [7:0] addr = 8'd0;
    reg [31:0] wdata = 32'd0;
    reg  [3:0] wstrb = 4'hF;
    wire [31:0] rdata;
    wire       ready;

    pid_mmio dut (.clk(clk), .rst_n(rst_n), .sel(sel), .we(we), .re(re), .addr(addr), .wdata(wdata),
                  .wstrb(wstrb), .rdata(rdata), .ready(ready));

    always #5 clk = ~clk;

    localparam [7:0] CTRL = 8'h00, STAT = 8'h04, CYC = 8'h08, IDR = 8'h0C;

    task bwrs(input [7:0] a, input [31:0] d, input [3:0] s);
        begin
            sel = 1; we = 1; re = 0; addr = a; wdata = d; wstrb = s;
            @(posedge clk); #1; sel = 0; we = 0; wstrb = 4'hF;
        end
    endtask
    task bwr(input [7:0] a, input [31:0] d);
        begin bwrs(a, d, 4'hF); end
    endtask
    reg [31:0] rd;
    task brd(input [7:0] a);
        begin
            sel = 1; we = 0; re = 1; addr = a;
            @(posedge clk); #1; sel = 0; re = 0;
            rd = rdata;
        end
    endtask
    function [7:0] ca(input integer k, input integer w);
        ca = 8'h40 * (k + 1) + 4 * w;
    endfunction

    integer checks, cerr, total_fail, cas;
    task check(input [31:0] got, input [31:0] exp, input [8*40-1:0] what);
        begin
            checks = checks + 1;
            if (got !== exp) begin
                cerr = cerr + 1;
                $display("  ERR case %0d %0s: got %h exp %h", cas, what, got, exp);
            end
        end
    endtask
    task begin_case(input integer n);
        begin cas = n; cerr = 0; end
    endtask
    task end_case;
        begin
            if (cerr == 0) $display("  case %0d ok", cas);
            else begin $display("  case %0d FAILED (%0d errors)", cas, cerr); total_fail = total_fail + 1; end
        end
    endtask

    task hw_reset;
        begin
            rst_n = 0; repeat (3) @(posedge clk); #1; rst_n = 1; @(posedge clk); #1;
        end
    endtask

    task setup_ch(input integer k);
        begin
            bwr(ca(k, 0), 32'h0001_0000);   // KP    1.0
            bwr(ca(k, 1), 32'h1000_0000);   // KI_TS Q1.31
            bwr(ca(k, 2), 32'h4000_0000);   // KD_A
            bwr(ca(k, 3), 32'h0000_8000);   // KD_B
            bwr(ca(k, 4), 32'h0064_0000);   // OUT_MAX  100.0
            bwr(ca(k, 5), 32'hFF9C_0000);   // OUT_MIN -100.0
            bwr(ca(k, 6), 32'h0032_0000);   // I_MAX     50.0
            bwr(ca(k, 7), 32'hFFCE_0000);   // I_MIN    -50.0
            bwr(ca(k, 8), 32'h000A_0000);   // SP        10.0
            bwr(ca(k, 9), 32'h0002_0000);   // MEAS       2.0
        end
    endtask

    task wait_done;
        integer g;
        begin
            g = 0; rd = 0;
            while (!rd[1] && g < 500) begin brd(STAT); g = g + 1; end
            if (!rd[1]) begin $display("  DONE never set"); cerr = cerr + 1; end
        end
    endtask

    task start(input [2:0] en);
        begin bwr(CTRL, {17'd0, 3'b111, 1'b0, 3'b111, 1'b0, en, 4'd0} | 32'h1); end
    endtask

    integer i, k, w, polls;
    reg [31:0] r1_out, r1_i, r1_d, r2_d, o_ch1, i_ch1;
    reg [31:0] cl_ref;

    initial begin
        checks = 0; total_fail = 0; cerr = 0; cas = 0;
        repeat (3) @(posedge clk);
        #1 rst_n = 1; @(posedge clk); #1;

        //---------------------------------------------------------------- 1: reset values
        begin_case(1);
        brd(CTRL); check(rd, 32'h0000_7770, "CTRL reset");
        brd(STAT); check(rd, 32'h0000_0070, "STATUS reset");
        brd(IDR);  check(rd, 32'h5049_4411, "ID");
        brd(CYC);  check(rd, 32'h0, "CYCLE_LAST reset");
        for (i = 4; i < 16; i = i + 1) begin brd(4 * i); check(rd, 0, "reserved global = 0"); end
        for (k = 0; k < 3; k = k + 1) for (w = 0; w < 16; w = w + 1) begin brd(ca(k, w)); check(rd, 0, "channel reg = 0"); end
        end_case;

        //---------------------------------------------------------------- 2: RO / reserved writes ignored
        begin_case(2);
        setup_ch(0);
        for (k = 0; k < 3; k = k + 1) begin
            bwr(ca(k, 10), 32'hFFFF_FFFF);   // OUT
            bwr(ca(k, 12), 32'hFFFF_FFFF);   // D_STATE
            bwr(ca(k, 13), 32'hFFFF_FFFF);   // Y_PREV
            bwr(ca(k, 14), 32'hFFFF_FFFF);   // P_DBG
            bwr(ca(k, 15), 32'hFFFF_FFFF);   // E_PREV
        end
        for (k = 0; k < 3; k = k + 1) for (w = 12; w < 16; w = w + 1) begin brd(ca(k, w)); check(rd, 0, "RO unchanged"); end
        for (k = 0; k < 3; k = k + 1) begin brd(ca(k, 10)); check(rd, 0, "OUT unchanged"); end
        bwr(IDR, 32'h0); brd(IDR); check(rd, 32'h5049_4411, "ID unchanged");
        bwr(CYC, 32'hFFFF_FFFF); brd(CYC); check(rd, 0, "CYCLE_LAST unchanged");
        for (i = 4; i < 16; i = i + 1) if (i < 8 || i > 12) begin  // v1.1: 0x20-0x30 are EXT_CTRL/FF0-2/EXT_STATUS
            bwr(4 * i, 32'hFFFF_FFFF); brd(4 * i); check(rd, 0, "reserved reads 0"); end
        brd(ca(0, 0)); check(rd, 32'h0001_0000, "RW KP kept");
        brd(CTRL); check(rd, 32'h0000_7770, "CTRL kept");
        brd(STAT); check(rd, 32'h0000_0070, "STATUS clean");
        // RW registers of every channel do store (I_STATE is RW too)
        for (k = 0; k < 3; k = k + 1) for (w = 0; w < 12; w = w + 1) if (w != 10) begin
            bwr(ca(k, w), 32'hA5A5_0000 + 256 * k + w); brd(ca(k, w)); check(rd, 32'hA5A5_0000 + 256 * k + w, "RW stores");
        end
        end_case;

        //---------------------------------------------------------------- 3: byte strobes
        hw_reset; begin_case(3);
        bwr(ca(0, 0), 32'h1122_3344);
        bwrs(ca(0, 0), 32'hAABB_CCDD, 4'b0001); brd(ca(0, 0)); check(rd, 32'h1122_33DD, "wstrb 0001");
        bwrs(ca(0, 0), 32'hAABB_CCDD, 4'b1000); brd(ca(0, 0)); check(rd, 32'hAA22_33DD, "wstrb 1000");
        bwrs(ca(0, 0), 32'hAABB_CCDD, 4'b0110); brd(ca(0, 0)); check(rd, 32'hAABB_CCDD, "wstrb 0110");
        bwrs(ca(0, 0), 32'h5555_5555, 4'b0000); brd(ca(0, 0)); check(rd, 32'hAABB_CCDD, "wstrb 0000");
        bwrs(CTRL, 32'h0000_0101, 4'b0010);                       // byte 1 only: START (bit 0) must NOT fire
        repeat (3) @(posedge clk); #1;
        brd(STAT); check(rd, 32'h0000_0070, "no START from byte 1");
        brd(CTRL); check(rd, 32'h0000_0170, "CTRL byte 1 merged");
        end_case;

        //---------------------------------------------------------------- 4: write while BUSY dropped, WERR, W1C
        hw_reset; begin_case(4);
        setup_ch(0);
        start(3'b001);
        bwr(ca(0, 8), 32'h0000_1234);                             // SP while BUSY
        wait_done;
        brd(ca(0, 8)); check(rd, 32'h000A_0000, "SP kept (dropped)");
        brd(STAT); check(rd[3], 1'b1, "WERR set");
        check(rd[1], 1'b1, "DONE set");
        bwr(STAT, 32'h0000_000A);                                 // W1C DONE + WERR
        brd(STAT); check(rd[3], 1'b0, "WERR cleared"); check(rd[1], 1'b0, "DONE cleared");
        bwr(ca(0, 8), 32'h0000_1234); brd(ca(0, 8)); check(rd, 32'h0000_1234, "SP writable when idle");
        end_case;

        //---------------------------------------------------------------- 5: CFG_ERR, START_ERR
        hw_reset; begin_case(5);
        setup_ch(0); setup_ch(1);
        bwr(ca(1, 6), 32'h0001_0000);                             // I_MAX 1.0
        bwr(ca(1, 7), 32'h0002_0000);                             // I_MIN 2.0 > I_MAX
        for (i = 0; i < 3; i = i + 1) begin brd(STAT); check(rd[21], 1'b1, "CFG_ERR[1] steady"); check(rd[20], 1'b0, "CFG_ERR[0] clear"); end
        start(3'b011);
        wait_done;
        check(rd[1], 1'b1, "DONE"); check(rd[2], 1'b1, "START_ERR");
        brd(CYC); check(rd, 0, "CYCLE_LAST = 0");
        for (k = 0; k < 2; k = k + 1) begin
            brd(ca(k, 10)); check(rd, 0, "OUT untouched"); brd(ca(k, 11)); check(rd, 0, "I_STATE untouched");
        end
        brd(STAT); check(rd[5:4], 2'b11, "FIRST untouched");
        bwr(STAT, 32'h0000_0006);                                 // clear DONE, START_ERR
        brd(STAT); check(rd[2:1], 2'b00, "flags cleared");
        start(3'b001);
        wait_done;
        check(rd[2], 1'b0, "no START_ERR for ch0 only");
        brd(CYC); check(rd, cpc, "CYCLE_LAST = cpc");
        brd(ca(0, 10)); check(rd != 0, 1'b1, "ch0 computed (OUT != 0)");
        end_case;

        //---------------------------------------------------------------- 6: CH_EN = 101 and 000
        hw_reset; begin_case(6);
        setup_ch(0); setup_ch(1); setup_ch(2);
        start(3'b101);
        wait_done;
        brd(CYC); check(rd, 2 * cpc, "CYCLE_LAST = 2 cpc");
        brd(ca(1, 10)); check(rd, 0, "ch1 OUT kept"); brd(ca(1, 11)); check(rd, 0, "ch1 I kept");
        brd(ca(0, 10)); check(rd != 0, 1'b1, "ch0 computed"); brd(ca(2, 10)); check(rd != 0, 1'b1, "ch2 computed");
        brd(STAT); check(rd[6:4], 3'b010, "FIRST: only ch1 still set");
        bwr(STAT, 32'h2);
        start(3'b000);
        brd(STAT); check(rd[1], 1'b1, "DONE at once (CH_EN = 0)"); check(rd[0], 1'b0, "never BUSY");
        brd(CYC); check(rd, 0, "CYCLE_LAST = 0");
        end_case;

        //---------------------------------------------------------------- 7: SOFT_RST + START, I_STATE write
        hw_reset; begin_case(7);
        setup_ch(0);
        start(3'b001); wait_done; bwr(STAT, 32'h2);
        brd(ca(0, 10)); r1_out = rd; brd(ca(0, 11)); r1_i = rd; brd(ca(0, 12)); r1_d = rd;
        bwr(ca(0, 9), 32'h0007_0000);                             // MEAS changes -> D_STATE != 0 (D_SRC = 1)
        start(3'b001); wait_done; bwr(STAT, 32'h2);
        brd(ca(0, 12)); r2_d = rd;
        check(r2_d != 0, 1'b1, "run 2 gives D_STATE != 0");
        bwr(ca(0, 11), 32'h0000_1234);                            // I_STATE alone
        brd(ca(0, 11)); check(rd, 32'h0000_1234, "I_STATE written");
        brd(ca(0, 12)); check(rd, r2_d, "D_STATE unchanged by I_STATE write");
        brd(STAT); check(rd[4], 1'b0, "FIRST unchanged by I_STATE write");
        bwr(ca(0, 9), 32'h0002_0000);                             // back to the run-1 inputs
        bwr(CTRL, {17'd0, 3'b111, 1'b0, 3'b111, 1'b0, 3'b001, 4'd0} | 32'h3);   // SOFT_RST + START together
        wait_done; bwr(STAT, 32'h2);
        brd(ca(0, 10)); check(rd, r1_out, "OUT = first-run OUT");
        brd(ca(0, 11)); check(rd, r1_i, "I_STATE = first-run I_STATE");
        brd(ca(0, 12)); check(rd, r1_d, "D_STATE = first-run D_STATE");
        end_case;

        //---------------------------------------------------------------- 8: DONE / BUSY timing, registered rdata
        hw_reset; begin_case(8);
        setup_ch(0);
        start(3'b001);
        polls = 0; rd = 0;
        brd(STAT);
        while (!rd[1] && polls < 100) begin
            check(rd[0], 1'b1, "BUSY while DONE = 0");
            polls = polls + 1; brd(STAT);
        end
        check(polls, cpc, "cpc reads with DONE = 0");
        check(rd[0], 1'b0, "BUSY = 0 with DONE");
        brd(CYC); check(rd, cpc, "CYCLE_LAST");
        end_case;

        //---------------------------------------------------------------- 9: bank 1 read/write and reset values
        hw_reset; begin_case(9);
        bwr(8'h20, 32'h1);                                         // BANK = 1
        for (k = 0; k < 3; k = k + 1) begin
            brd(ca(k, 0)); check(rd, 32'h0001_0000, "BETA reset 1.0");
            brd(ca(k, 1)); check(rd, 32'h0, "SLEW_R reset 0");
            brd(ca(k, 2)); check(rd, 32'h0, "U_PREV reset 0");
            for (w = 3; w < 16; w = w + 1) begin
                brd(ca(k, w)); check(rd, 32'h0, "unused bank 1 = 0");
            end
        end
        bwr(ca(0, 0), 32'h0002_0000); brd(ca(0, 0)); check(rd, 32'h0002_0000, "BETA write");
        bwr(ca(0, 1), 32'h0000_1000); brd(ca(0, 1)); check(rd, 32'h0000_1000, "SLEW_R write");
        bwr(ca(0, 2), 32'h0005_0000); brd(ca(0, 2)); check(rd, 32'h0005_0000, "U_PREV write");
        bwr(8'h20, 32'h0);                                         // switch back to bank 0
        brd(ca(0, 0)); check(rd, 32'h0, "bank 0 KP clean");
        end_case;

        //---------------------------------------------------------------- 10: reserved global registers
        hw_reset; begin_case(10);
        for (i = 4; i < 8; i = i + 1) begin
            brd(4 * i); check(rd, 32'h0, "reserved global 0x10-0x1C reads 0");
            bwr(4 * i, 32'hFFFF_FFFF); brd(4 * i); check(rd, 32'h0, "reserved global write dropped");
        end
        for (i = 13; i < 16; i = i + 1) begin
            brd(4 * i); check(rd, 32'h0, "reserved global 0x34-0x3C reads 0");
            bwr(4 * i, 32'hFFFF_FFFF); brd(4 * i); check(rd, 32'h0, "reserved global write dropped");
        end
        brd(STAT); check(rd[3], 1'b0, "no WERR from reserved writes");
        end_case;

        //---------------------------------------------------------------- 11: SHADOW_EN and COMMIT
        hw_reset; begin_case(11);
        setup_ch(0);
        bwr(ca(0, 1), 32'h0);                                      // KI_TS = 0 (both copies): OUT depends on KP only
        bwr(8'h20, 32'h2);                                         // SHADOW_EN = 1
        start(3'b001); wait_done; bwr(STAT, 32'h2);
        brd(ca(0, 10)); r1_out = rd;                               // OUT with initial KP
        bwr(ca(0, 0), 32'h0005_0000);                              // new KP in shadow
        brd(ca(0, 0)); check(rd, 32'h0005_0000, "KP reads shadow");
        start(3'b001); wait_done; bwr(STAT, 32'h2);
        brd(ca(0, 10)); check(rd, r1_out, "OUT unchanged without COMMIT");
        bwr(8'h20, 32'h6);                                         // SHADOW_EN = 1, COMMIT = 1
        start(3'b001); wait_done; bwr(STAT, 32'h2);
        brd(ca(0, 10)); check(rd != r1_out, 1'b1, "OUT changed after COMMIT");
        end_case;

        //---------------------------------------------------------------- 12: COMMIT while BUSY
        hw_reset; begin_case(12);
        setup_ch(0);
        bwr(8'h20, 32'h2);                                         // SHADOW_EN = 1
        bwr(ca(0, 0), 32'h0005_0000);                              // new KP in shadow
        start(3'b001);
        bwr(8'h20, 32'h6);                                         // COMMIT while BUSY
        brd(8'h30); check(rd[4], 1'b1, "PEND set while BUSY");
        brd(STAT); check(rd[3], 1'b0, "no WERR from COMMIT while BUSY");
        wait_done;
        brd(8'h30); check(rd[4], 1'b0, "PEND cleared after DONE");
        bwr(STAT, 32'h2);
        end_case;

        //---------------------------------------------------------------- 13: CFG_ERR on SLEW_EN and SLEW_R < 0
        hw_reset; begin_case(13);
        setup_ch(0);
        bwr(8'h20, 32'h1);                                         // BANK = 1
        bwr(ca(0, 1), 32'hFFFF_FFFF);                              // SLEW_R = -1 < 0
        bwr(8'h20, 32'h0000_1000);                                 // SLEW_EN[0] = 1, BANK = 0
        brd(STAT); check(rd[20], 1'b1, "CFG_ERR set for negative SLEW_R");
        start(3'b001); wait_done;
        check(rd[1], 1'b1, "DONE set"); check(rd[2], 1'b1, "START_ERR set");
        brd(CYC); check(rd, 0, "CYCLE_LAST = 0 when refused");
        bwr(STAT, 32'h6);                                          // clear DONE, START_ERR
        end_case;

        //---------------------------------------------------------------- 14: SOFT_RST clears U_PREV
        hw_reset; begin_case(14);
        bwr(8'h20, 32'h1);                                         // BANK = 1
        bwr(ca(0, 2), 32'h0000_1234);                              // U_PREV preset
        brd(ca(0, 2)); check(rd, 32'h0000_1234, "U_PREV preset stored");
        bwr(8'h20, 32'h0);
        bwr(CTRL, {17'd0, 3'b111, 1'b0, 3'b111, 1'b0, 3'b001, 4'd0} | 32'h2);  // SOFT_RST
        bwr(8'h20, 32'h1);                                         // BANK = 1
        brd(ca(0, 2)); check(rd, 32'h0, "U_PREV cleared by SOFT_RST");
        bwr(8'h20, 32'h0);
        end_case;

        //---------------------------------------------------------------- 15: EXT_STATUS.SLW
        hw_reset; begin_case(15);
        setup_ch(0);
        start(3'b001); wait_done; bwr(STAT, 32'h2);                 // step 1 (FIRST)
        bwr(8'h20, 32'h1);                                         // BANK = 1
        bwr(ca(0, 1), 32'h0001_0000);                              // SLEW_R = 1.0
        bwr(8'h20, 32'h0000_1000);                                 // SLEW_EN[0] = 1, BANK = 0
        bwr(ca(0, 8), 32'h0064_0000);                              // SP = 100.0 (big step)
        start(3'b001); wait_done; bwr(STAT, 32'h2);
        brd(8'h30); check(rd[0], 1'b1, "EXT_STATUS.SLW set");
        end_case;

        $display("RESULT tb_pid_mmio cases=15 failed=%0d checks=%0d", total_fail, checks);
        if (total_fail == 0) $display("[PASS] tb_pid_mmio");
        else                 $display("[FAIL] tb_pid_mmio");
        $finish;
    end

    initial begin
        #20_000_000;
        $display("[FAIL] tb_pid_mmio: timeout");
        $finish;
    end

endmodule

`default_nettype wire
