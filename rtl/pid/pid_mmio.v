//==============================================================================
// File        : pid_mmio.v
// Project     : PID-UAV-SoC — PID Engine
// Description : MMIO slave of the PID engine at PID_BASE = 0x0002_0000 (256 B):
//               address decoder, 3-channel register file, CTRL / STATUS /
//               CYCLE_LAST / ID, and the pid_core instance.
//               Register map: docs/regmap.md (generated: rtl/pid/pid_regs.vh).
//               Semantics: decisions D14, D15; reference model model/pid_arch.py.
//
//   Bus      : request (sel, we/re, addr, wdata, wstrb) is held until the edge
//              where ready = 1; ready is always 1 (the CPU is never stalled).
//              rdata is registered: it shows the register value from BEFORE the
//              accept edge, one cycle after it (same as DMEM, DMEM_SYNC_READ = 1).
//   Writes   : while BUSY every write is dropped and STATUS.WERR is set.
//   START    : with CH_EN = 0 -> DONE at once (0 cycles); a CFG_ERR channel among
//              the enabled ones -> DONE + START_ERR, nothing computed, state kept.
//   SOFT_RST : I_STATE, D_STATE, Y_PREV, E_PREV <- 0, FIRST <- 1 for enabled
//              channels, before START when both are in the same write.
//
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none
`include "pid_regs.vh"

module pid_mmio (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        sel,
    input  wire        we,
    input  wire        re,
    input  wire [7:0]  addr,
    input  wire [31:0] wdata,
    input  wire [3:0]  wstrb,
    output reg  [31:0] rdata,
    output wire        ready
);

    assign ready = 1'b1;

    localparam [15:0] RW_MASK_P = `PID_CH_RW_MASK;
    wire       [15:0] rw_mask   = RW_MASK_P;     // plain wire: variable bit-select below

    //--------------------------------------------------------------------------
    // State
    //--------------------------------------------------------------------------
    reg [31:0] chreg [0:47];              // word = {channel (2 bit), index (4 bit)}

    reg [2:0]  ch_en, aw_en, d_src;       // CTRL fields
    reg        done, start_err, werr;
    reg [2:0]  first, sat, awf, ovf;
    reg [31:0] cycle_last;

    //--------------------------------------------------------------------------
    // Core
    //--------------------------------------------------------------------------
    wire [1535:0] ch_regs;
    genvar gi;
    generate
        for (gi = 0; gi < 48; gi = gi + 1) begin : g_flat
            assign ch_regs[gi*32 +: 32] = chreg[gi];
        end
    endgenerate

    wire        busy;
    wire        last_cycle;
    wire [7:0]  cyc_cnt;
    wire        commit;
    wire [1:0]  commit_ch;
    wire signed [31:0] c_u, c_i, c_d, c_e, c_p;
    wire        c_sat, c_awf, c_ovf;

    reg         core_start;
    reg  [2:0]  core_en;
    wire [2:0]  core_srst;      // channels cleared by SOFT_RST at this edge (operand pre-fetch, P2)

    pid_core u_core (
        .clk       (clk),
        .rst_n     (rst_n),
        .start     (core_start),
        .en        (core_en),
        .aw_en     (aw_en),
        .d_src     (d_src),
        .first     (first),
        .srst      (core_srst),
        .ch_regs   (ch_regs),
        .busy      (busy),
        .last_cycle(last_cycle),
        .cyc_cnt   (cyc_cnt),
        .commit    (commit),
        .commit_ch (commit_ch),
        .c_u       (c_u),
        .c_i       (c_i),
        .c_d       (c_d),
        .c_e       (c_e),
        .c_p       (c_p),
        .c_sat     (c_sat),
        .c_awf     (c_awf),
        .c_ovf     (c_ovf)
    );

    //--------------------------------------------------------------------------
    // CFG_ERR (combinational, signed compares): OUT_MIN > OUT_MAX or I_MIN > I_MAX
    //--------------------------------------------------------------------------
    wire [2:0] cfg_err;
    generate
        for (gi = 0; gi < 3; gi = gi + 1) begin : g_cfgerr
            wire signed [31:0] omax = chreg[gi*16 + `PID_CW_OUT_MAX];
            wire signed [31:0] omin = chreg[gi*16 + `PID_CW_OUT_MIN];
            wire signed [31:0] imax = chreg[gi*16 + `PID_CW_I_MAX];
            wire signed [31:0] imin = chreg[gi*16 + `PID_CW_I_MIN];
            assign cfg_err[gi] = (omin > omax) | (imin > imax);
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Bus decode
    //--------------------------------------------------------------------------
    wire        wr        = sel & we;
    wire        in_global = (addr[7:6] == 2'b00);
    wire [1:0]  ch_sel    = addr[7:6] - 2'd1;                 // valid when !in_global
    wire [3:0]  widx      = addr[5:2];
    wire [5:0]  cidx      = {ch_sel, widx};                   // index into chreg
    wire [3:0]  gword     = addr[5:2];                        // global word (0 CTRL .. 3 ID)

    // byte-merged write data for the addressed word
    function [31:0] merge;
        input [31:0] old;
        input [31:0] nw;
        input [3:0]  st;
        begin
            merge = { st[3] ? nw[31:24] : old[31:24],
                      st[2] ? nw[23:16] : old[23:16],
                      st[1] ? nw[15:8]  : old[15:8],
                      st[0] ? nw[7:0]   : old[7:0] };
        end
    endfunction

    wire [31:0] ctrl_word  = {17'd0, d_src, 1'b0, aw_en, 1'b0, ch_en, 4'd0};
    wire [31:0] ctrl_new   = merge(ctrl_word, wdata, wstrb);
    wire [2:0]  en_new     = ctrl_new[`PID_CTRL_CH_EN +: 3];

    wire w_ctrl   = wr & ~busy & in_global & (gword == `PID_W_CTRL);
    wire act_start = w_ctrl & wstrb[0] & wdata[`PID_CTRL_START];
    wire act_rst   = w_ctrl & wstrb[0] & wdata[`PID_CTRL_SOFT_RST];
    assign core_srst = act_rst ? en_new : 3'b000;

    wire [2:0] cfg_err_en = cfg_err & en_new;

    wire [31:0] status_word = {9'd0, cfg_err, 1'b0, ovf, 1'b0, awf, 1'b0, sat, 1'b0, first, werr, start_err, done, busy};
    // bit positions: BUSY0 DONE1 START_ERR2 WERR3 FIRST[6:4] SAT[10:8] AWF[14:12] OVF[18:16] CFG_ERR[22:20]
    // (checked against rtl/pid/pid_regs.vh by model/test_pid_rtl_static.py)

    //--------------------------------------------------------------------------
    // Sequential logic: registers, flags, commit
    //--------------------------------------------------------------------------
    integer i;
    always @(*) begin
        core_start = act_start & ~(|cfg_err_en) & (|en_new);
        core_en    = en_new;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 48; i = i + 1) chreg[i] <= 32'd0;
            ch_en      <= 3'b111;
            aw_en      <= 3'b111;
            d_src      <= 3'b111;
            done       <= 1'b0;
            start_err  <= 1'b0;
            werr       <= 1'b0;
            first      <= 3'b111;
            sat        <= 3'b000;
            awf        <= 3'b000;
            ovf        <= 3'b000;
            cycle_last <= 32'd0;
        end else begin
            //---------------------------------------------------------------
            // Bus writes
            //---------------------------------------------------------------
            if (wr && busy) begin
                werr <= 1'b1;                                   // dropped
            end else if (wr) begin
                if (in_global) begin
                    if (gword == `PID_W_CTRL) begin
                        ch_en <= ctrl_new[`PID_CTRL_CH_EN +: 3];
                        aw_en <= ctrl_new[`PID_CTRL_AW_EN +: 3];
                        d_src <= ctrl_new[`PID_CTRL_D_SRC +: 3];
                        if (act_rst) begin
                            for (i = 0; i < 3; i = i + 1) begin
                                if (en_new[i]) begin
                                    chreg[i*16 + `PID_CW_I_STATE] <= 32'd0;
                                    chreg[i*16 + `PID_CW_D_STATE] <= 32'd0;
                                    chreg[i*16 + `PID_CW_Y_PREV]  <= 32'd0;
                                    chreg[i*16 + `PID_CW_E_PREV]  <= 32'd0;
                                    first[i]                      <= 1'b1;
                                end
                            end
                        end
                        if (act_start) begin
                            if (!(|en_new)) begin                          // nothing to do
                                done       <= 1'b1;
                                cycle_last <= 32'd0;
                            end else if (|cfg_err_en) begin                // refused
                                done       <= 1'b1;
                                start_err  <= 1'b1;
                                cycle_last <= 32'd0;
                            end else begin
                                done       <= 1'b0;                        // accepted
                            end
                        end
                    end else if (gword == `PID_W_STATUS) begin
                        if (wstrb[0]) begin
                            if (wdata[`PID_STATUS_DONE])      done      <= 1'b0;
                            if (wdata[`PID_STATUS_START_ERR]) start_err <= 1'b0;
                            if (wdata[`PID_STATUS_WERR])      werr      <= 1'b0;
                        end
                    end
                    // CYCLE_LAST, ID and reserved words: read-only / ignored
                end else if (rw_mask[widx]) begin
                    chreg[cidx] <= merge(chreg[cidx], wdata, wstrb);
                end
            end

            //---------------------------------------------------------------
            // End of run, and commit of a channel (both only while BUSY, when
            // bus writes are dropped, so they never collide with the above)
            //---------------------------------------------------------------
            if (last_cycle) begin
                done       <= 1'b1;
                cycle_last <= {24'd0, cyc_cnt} + 32'd1;
            end
            if (commit) begin
                chreg[{commit_ch, `PID_CW_OUT}]     <= c_u;
                chreg[{commit_ch, `PID_CW_I_STATE}] <= c_i;
                chreg[{commit_ch, `PID_CW_D_STATE}] <= c_d;
                chreg[{commit_ch, `PID_CW_Y_PREV}]  <= chreg[{commit_ch, `PID_CW_MEAS}];
                chreg[{commit_ch, `PID_CW_E_PREV}]  <= c_e;
                chreg[{commit_ch, `PID_CW_P_DBG}]   <= c_p;
                first[commit_ch] <= 1'b0;
                sat[commit_ch]   <= c_sat;
                awf[commit_ch]   <= c_awf;
                ovf[commit_ch]   <= c_ovf;
            end
        end
    end

    //--------------------------------------------------------------------------
    // Read path (registered)
    //--------------------------------------------------------------------------
    reg [31:0] rd_mux;
    always @(*) begin
        if (in_global) begin
            case (gword)
                `PID_W_CTRL:       rd_mux = ctrl_word;
                `PID_W_STATUS:     rd_mux = status_word;
                `PID_W_CYCLE_LAST: rd_mux = cycle_last;
                `PID_W_ID:         rd_mux = `PID_ID_VALUE;
                default:           rd_mux = 32'd0;
            endcase
        end else begin
            rd_mux = chreg[cidx];
        end
    end

    always @(posedge clk) begin
        if (sel & re) rdata <= rd_mux;
    end

endmodule

`default_nettype wire
