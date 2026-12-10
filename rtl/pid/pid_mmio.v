//==============================================================================
// File        : pid_mmio.v
// Project     : PID-UAV-SoC — PID Engine
// Description : MMIO slave of the PID engine at PID_BASE = 0x0002_0000 (256 B):
//               address decoder, 3-channel register file, CTRL / STATUS /
//               CYCLE_LAST / ID / EXT_CTRL / FF0-2 / EXT_STATUS, and the pid_core instance.
//               Register map: docs/regmap.md (generated: rtl/pid/pid_regs.vh).
//               Semantics: decisions D14, D15; reference model model/pid_arch.py.
//
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none
`include "pid_regs.vh"

module pid_mmio #(
    parameter SHADOW = 1
)(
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
    // State: Bank 0 registers
    //--------------------------------------------------------------------------
    reg [31:0] chreg [0:47];              // word = {channel (2 bit), index (4 bit)}, ACTIVE copy
    reg [31:0] chreg_sh [0:23];           // words 0..7 (shadowed), SHADOW copy

    //--------------------------------------------------------------------------
    // State: Bank 1 registers
    //--------------------------------------------------------------------------
    reg [31:0] beta_act  [0:2];
    reg [31:0] beta_sh   [0:2];
    reg [31:0] slewr_act [0:2];
    reg [31:0] slewr_sh  [0:2];
    reg [31:0] uprev     [0:2];

    //--------------------------------------------------------------------------
    // State: Global registers
    //--------------------------------------------------------------------------
    reg [2:0]  ch_en, aw_en, d_src;       // CTRL fields
    reg        done, start_err, werr;
    reg [2:0]  first, sat, awf, ovf;
    reg [31:0] cycle_last;

    reg        bank;
    reg        shadow_en;
    reg [2:0]  spw_en, ff_en, slew_en;
    reg [31:0] ff [0:2];
    reg [2:0]  slw;
    reg        pend;

    wire eff_shadow_en = SHADOW ? shadow_en : 1'b0;
    wire eff_pend      = SHADOW ? pend : 1'b0;

    //--------------------------------------------------------------------------
    // Core connections
    //--------------------------------------------------------------------------
    wire [1535:0] ch_regs;
    genvar gi;
    generate
        for (gi = 0; gi < 48; gi = gi + 1) begin : g_flat
            assign ch_regs[gi*32 +: 32] = chreg[gi];
        end
    endgenerate

    wire [95:0] beta_regs;
    wire [95:0] slewr_regs;
    wire [95:0] uprev_regs;
    wire [95:0] ff_regs;
    generate
        for (gi = 0; gi < 3; gi = gi + 1) begin : g_ext_flat
            assign beta_regs[gi*32 +: 32]  = beta_act[gi];
            assign slewr_regs[gi*32 +: 32] = slewr_act[gi];
            assign uprev_regs[gi*32 +: 32] = uprev[gi];
            assign ff_regs[gi*32 +: 32]    = ff[gi];
        end
    endgenerate

    wire        busy;
    wire        last_cycle;
    wire [7:0]  cyc_cnt;
    wire        commit;
    wire [1:0]  commit_ch;
    wire signed [31:0] c_u, c_i, c_d, c_e, c_p;
    wire        c_sat, c_awf, c_ovf, c_slw;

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
        .spw_en    (spw_en),
        .ff_en     (ff_en),
        .slew_en   (slew_en),
        .ch_regs   (ch_regs),
        .beta_regs (beta_regs),
        .slewr_regs(slewr_regs),
        .uprev_regs(uprev_regs),
        .ff_regs   (ff_regs),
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
        .c_ovf     (c_ovf),
        .c_slw     (c_slw)
    );

    //--------------------------------------------------------------------------
    // CFG_ERR (combinational, signed compares): OUT_MIN > OUT_MAX or I_MIN > I_MAX or SLEW_R < 0
    //--------------------------------------------------------------------------
    wire [2:0] cfg_err;
    generate
        for (gi = 0; gi < 3; gi = gi + 1) begin : g_cfgerr
            wire signed [31:0] omax = chreg[({gi[1:0], 4'd0} + {2'b00, `PID_CW_OUT_MAX})];
            wire signed [31:0] omin = chreg[({gi[1:0], 4'd0} + {2'b00, `PID_CW_OUT_MIN})];
            wire signed [31:0] imax = chreg[({gi[1:0], 4'd0} + {2'b00, `PID_CW_I_MAX})];
            wire signed [31:0] imin = chreg[({gi[1:0], 4'd0} + {2'b00, `PID_CW_I_MIN})];
            wire signed [31:0] slewr = slewr_act[gi];
            assign cfg_err[gi] = (omin > omax) | (imin > imax) | (slew_en[gi] & (slewr < 32'sd0));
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
    wire [5:0]  gword     = addr[7:2];                        // global word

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
    wire [31:0] ext_ctrl_word = {17'd0, slew_en, 1'b0, ff_en, 1'b0, spw_en, 1'b0, 1'b0, eff_shadow_en, bank};
    wire [31:0] ext_ctrl_new  = merge(ext_ctrl_word, wdata, wstrb);
    wire [31:0] ext_status_word = {27'd0, eff_pend, 1'b0, slw};

    //--------------------------------------------------------------------------
    // Sequential logic: registers, flags, commit
    //--------------------------------------------------------------------------
    integer i, j;
    always @(*) begin
        core_start = act_start & ~(|cfg_err_en) & (|en_new);
        core_en    = en_new;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 48; i = i + 1) chreg[i] <= 32'd0;
            for (i = 0; i < 24; i = i + 1) chreg_sh[i] <= 32'd0;
            for (i = 0; i < 3; i = i + 1) begin
                beta_act[i]  <= `PID_BETA_RESET;
                beta_sh[i]   <= `PID_BETA_RESET;
                slewr_act[i] <= 32'd0;
                slewr_sh[i]  <= 32'd0;
                uprev[i]     <= 32'd0;
                ff[i]        <= 32'd0;
            end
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
            bank       <= 1'b0;
            shadow_en  <= 1'b0;
            spw_en     <= 3'b000;
            ff_en      <= 3'b000;
            slew_en    <= 3'b000;
            slw        <= 3'b000;
            pend       <= 1'b0;
        end else begin
            //---------------------------------------------------------------
            // Bus writes
            //---------------------------------------------------------------
            if (wr && busy) begin
                if (in_global && (gword == `PID_W_EXT_CTRL)) begin
                    if (wstrb[0] && wdata[`PID_EXT_CTRL_COMMIT]) begin
                        if (SHADOW) pend <= 1'b1;
                    end else begin
                        werr <= 1'b1;
                    end
                end else begin
                    werr <= 1'b1;                                   // dropped
                end
            end else if (wr) begin
                if (in_global) begin
                    case (gword)
                        `PID_W_CTRL: begin
                            ch_en <= ctrl_new[`PID_CTRL_CH_EN +: 3];
                            aw_en <= ctrl_new[`PID_CTRL_AW_EN +: 3];
                            d_src <= ctrl_new[`PID_CTRL_D_SRC +: 3];
                            if (act_rst) begin
                                for (i = 0; i < 3; i = i + 1) begin
                                    if (en_new[i]) begin
                                        chreg[({i[1:0], 4'd0} + {2'b00, `PID_CW_I_STATE})] <= 32'd0;
                                        chreg[({i[1:0], 4'd0} + {2'b00, `PID_CW_D_STATE})] <= 32'd0;
                                        chreg[({i[1:0], 4'd0} + {2'b00, `PID_CW_Y_PREV})]  <= 32'd0;
                                        chreg[({i[1:0], 4'd0} + {2'b00, `PID_CW_E_PREV})]  <= 32'd0;
                                        first[i]                                            <= 1'b1;
                                        uprev[i]                                            <= 32'd0;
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
                        end
                        `PID_W_STATUS: begin
                            if (wstrb[0]) begin
                                if (wdata[`PID_STATUS_DONE])      done      <= 1'b0;
                                if (wdata[`PID_STATUS_START_ERR]) start_err <= 1'b0;
                                if (wdata[`PID_STATUS_WERR])      werr      <= 1'b0;
                            end
                        end
                        `PID_W_EXT_CTRL: begin
                            bank      <= ext_ctrl_new[`PID_EXT_CTRL_BANK];
                            if (SHADOW) shadow_en <= ext_ctrl_new[`PID_EXT_CTRL_SHADOW_EN];
                            spw_en    <= ext_ctrl_new[`PID_EXT_CTRL_SPW_EN +: 3];
                            ff_en     <= ext_ctrl_new[`PID_EXT_CTRL_FF_EN +: 3];
                            slew_en   <= ext_ctrl_new[`PID_EXT_CTRL_SLEW_EN +: 3];
                            if (wstrb[0] && wdata[`PID_EXT_CTRL_COMMIT]) begin
                                if (SHADOW) begin
                                    for (i = 0; i < 3; i = i + 1) begin
                                        for (j = 0; j < 8; j = j + 1) begin
                                            chreg[i*16 + j] <= chreg_sh[i*8 + j];
                                        end
                                        beta_act[i]  <= beta_sh[i];
                                        slewr_act[i] <= slewr_sh[i];
                                    end
                                end
                            end
                        end
                        `PID_W_FF0: ff[0] <= merge(ff[0], wdata, wstrb);
                        `PID_W_FF1: ff[1] <= merge(ff[1], wdata, wstrb);
                        `PID_W_FF2: ff[2] <= merge(ff[2], wdata, wstrb);
                        default: ; // CYCLE_LAST, ID, EXT_STATUS, and reserved: RO / ignored
                    endcase
                end else begin
                    if (bank == 1'b0) begin
                        if (widx < 4'd8) begin
                            if (SHADOW) begin
                                chreg_sh[{ch_sel, widx[2:0]}] <= merge(chreg_sh[{ch_sel, widx[2:0]}], wdata, wstrb);
                                if (!eff_shadow_en) begin
                                    chreg[cidx] <= merge(chreg[cidx], wdata, wstrb);
                                end
                            end else begin
                                chreg[cidx] <= merge(chreg[cidx], wdata, wstrb);
                            end
                        end else if (rw_mask[widx]) begin
                            chreg[cidx] <= merge(chreg[cidx], wdata, wstrb);
                        end
                    end else begin
                        case (widx)
                            `PID_CXW_BETA: begin
                                if (SHADOW) begin
                                    beta_sh[ch_sel] <= merge(beta_sh[ch_sel], wdata, wstrb);
                                    if (!eff_shadow_en) beta_act[ch_sel] <= merge(beta_act[ch_sel], wdata, wstrb);
                                end else begin
                                    beta_act[ch_sel] <= merge(beta_act[ch_sel], wdata, wstrb);
                                end
                            end
                            `PID_CXW_SLEW_R: begin
                                if (SHADOW) begin
                                    slewr_sh[ch_sel] <= merge(slewr_sh[ch_sel], wdata, wstrb);
                                    if (!eff_shadow_en) slewr_act[ch_sel] <= merge(slewr_act[ch_sel], wdata, wstrb);
                                end else begin
                                    slewr_act[ch_sel] <= merge(slewr_act[ch_sel], wdata, wstrb);
                                end
                            end
                            `PID_CXW_U_PREV: begin
                                uprev[ch_sel] <= merge(uprev[ch_sel], wdata, wstrb);
                            end
                            default: ;
                        endcase
                    end
                end
            end

            //---------------------------------------------------------------
            // End of run, and commit of a channel (both only while BUSY, when
            // bus writes are dropped, so they never collide with the above)
            //---------------------------------------------------------------
            if (last_cycle) begin
                done       <= 1'b1;
                cycle_last <= {24'd0, cyc_cnt} + 32'd1;
                if (SHADOW && pend) begin
                    for (i = 0; i < 3; i = i + 1) begin
                        for (j = 0; j < 8; j = j + 1) begin
                            chreg[i*16 + j] <= chreg_sh[i*8 + j];
                        end
                        beta_act[i]  <= beta_sh[i];
                        slewr_act[i] <= slewr_sh[i];
                    end
                    pend <= 1'b0;
                end
            end
            if (commit) begin
                chreg[{commit_ch, `PID_CW_OUT}]     <= c_u;
                chreg[{commit_ch, `PID_CW_I_STATE}] <= c_i;
                chreg[{commit_ch, `PID_CW_D_STATE}] <= c_d;
                chreg[{commit_ch, `PID_CW_Y_PREV}]  <= chreg[{commit_ch, `PID_CW_MEAS}];
                chreg[{commit_ch, `PID_CW_E_PREV}]  <= c_e;
                chreg[{commit_ch, `PID_CW_P_DBG}]   <= c_p;
                uprev[commit_ch] <= c_u;
                first[commit_ch] <= 1'b0;
                sat[commit_ch]   <= c_sat;
                awf[commit_ch]   <= c_awf;
                ovf[commit_ch]   <= c_ovf;
                slw[commit_ch]   <= c_slw;
            end
        end
    end

    //--------------------------------------------------------------------------
    // Read path (registered)
    //--------------------------------------------------------------------------
    reg [31:0] rd_mux;
    always @(*) begin
        rd_mux = 32'd0;
        if (in_global) begin
            case (gword)
                `PID_W_CTRL:       rd_mux = ctrl_word;
                `PID_W_STATUS:     rd_mux = status_word;
                `PID_W_CYCLE_LAST: rd_mux = cycle_last;
                `PID_W_ID:         rd_mux = `PID_ID_VALUE;
                `PID_W_EXT_CTRL:   rd_mux = ext_ctrl_word;
                `PID_W_FF0:        rd_mux = ff[0];
                `PID_W_FF1:        rd_mux = ff[1];
                `PID_W_FF2:        rd_mux = ff[2];
                `PID_W_EXT_STATUS: rd_mux = ext_status_word;
                default:           rd_mux = 32'd0;
            endcase
        end else begin
            if (bank == 1'b0) begin
                if (SHADOW && (widx < 4'd8)) begin
                    rd_mux = chreg_sh[{ch_sel, widx[2:0]}];
                end else begin
                    rd_mux = chreg[cidx];
                end
            end else begin
                case (widx)
                    `PID_CXW_BETA:   rd_mux = SHADOW ? beta_sh[ch_sel] : beta_act[ch_sel];
                    `PID_CXW_SLEW_R: rd_mux = SHADOW ? slewr_sh[ch_sel] : slewr_act[ch_sel];
                    `PID_CXW_U_PREV: rd_mux = uprev[ch_sel];
                    default:         rd_mux = 32'd0;
                endcase
            end
        end
    end

    always @(posedge clk) begin
        if (sel & re) rdata <= rd_mux;
    end

endmodule

`default_nettype wire
