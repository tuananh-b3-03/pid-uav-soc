//==============================================================================
// File        : pid_core.v
// Project     : PID-UAV-SoC — PID Engine
// Description : FSM + datapath of the PID engine (v1.1)
//
//   One q_mul (2-stage), one sat_addsub, one clamp_cmp, shared by the three
//   channels, which are computed one after the other (ROLL -> PITCH -> YAW,
//   skipping channels whose bit in `en` is 0). 14 cycles per channel.
//   Per-channel registers (config, SP, MEAS, state) live in pid_mmio and are
//   read here through flat buses; results go back through the `commit` strobe
//   in the last cycle of each channel.
//
//   Microcode (cycle s of a channel; MUL result usable 2 cycles after issue):
//     s0  ALU e    = SP − MEAS                      MUL rw   = BETA·SP >>16
//     s1  ALU dy   = FIRST ? 0 : D_SRC ? MEAS−Y_PREV : E_PREV−e
//                                                   MUL t_da = KD_A·D_STATE >>31
//     s2  ALU e_p  = SPW ? rw − MEAS : e            MUL t_db = KD_B·dy >>16
//     s3  ALU s_lo = U_PREV − SLEW_R                MUL P    = KP·e_p >>16
//     s4  ALU D    = t_da − t_db                    MUL t_i  = KI_TS·e >>31
//     s5  ALU pd   = P + D
//     s6  ALU I_c  = I_STATE + t_i
//     s7  ALU pdf  = pd + (FF_EN ? FF : 0)
//     s8  ALU v    = pdf + I_c
//     s9  CMP frz  = AW_EN & ((v > OUT_MAX & e > 0) | (v < OUT_MIN & e < 0))
//         ALU s_hi = U_PREV + SLEW_R
//     s10 CMP I_new = frz ? I_STATE : clamp(I_c, I_MIN, I_MAX)
//     s11 ALU u_sum = pdf + I_new
//     s12 CMP u_c  = clamp(u_sum, OUT_MIN, OUT_MAX)
//     s13 CMP u    = (SLEW_EN & ¬FIRST) ? clamp(u_c, s_lo, s_hi) : u_c -> commit
//
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none
`include "pid_regs.vh"

module pid_core (
    input  wire          clk,
    input  wire          rst_n,

    // control from pid_mmio
    input  wire          start,          // 1-cycle pulse, accepted on this edge
    input  wire [2:0]    en,             // channels to run (valid with start)
    input  wire [2:0]    aw_en,          // per-channel anti-windup enable
    input  wire [2:0]    d_src,          // per-channel D source (1 = measurement)
    input  wire [2:0]    first,          // per-channel FIRST flag (no calculation since SOFT_RST)
    input  wire [2:0]    srst,           // channels cleared by SOFT_RST at this edge (valid with start)
    input  wire [2:0]    spw_en,         // per-channel setpoint weighting enable
    input  wire [2:0]    ff_en,          // per-channel feedforward enable
    input  wire [2:0]    slew_en,        // per-channel slew rate limit enable
    input  wire [1535:0] ch_regs,        // 3 channels x 16 words x 32 bit, word = {ch, idx}
    input  wire [95:0]   beta_regs,      // 3 channels x 32 bit active BETA
    input  wire [95:0]   slewr_regs,     // 3 channels x 32 bit active SLEW_R
    input  wire [95:0]   uprev_regs,     // 3 channels x 32 bit U_PREV
    input  wire [95:0]   ff_regs,        // 3 channels x 32 bit FF

    output reg           busy,
    output wire          last_cycle,     // last busy cycle of the whole run (DONE is set at its edge)
    output reg  [7:0]    cyc_cnt,        // busy cycles completed so far in this run

    // commit of one channel (valid during the last cycle of the channel)
    output wire          commit,
    output wire [1:0]    commit_ch,
    output wire signed [31:0] c_u,
    output wire signed [31:0] c_i,
    output wire signed [31:0] c_d,
    output wire signed [31:0] c_e,
    output wire signed [31:0] c_p,
    output wire          c_sat,
    output wire          c_awf,
    output wire          c_ovf,
    output wire          c_slw
);

    //--------------------------------------------------------------------------
    // Sequencer
    //--------------------------------------------------------------------------
    localparam [3:0] S_LAST = 4'd13;

    reg  [3:0] s;                         // step inside the channel, 0..13
    reg  [1:0] ch;                        // channel being computed
    reg  [2:0] en_q;

    wire has_nxt = (ch == 2'd0 && (en_q[1] | en_q[2])) || (ch == 2'd1 && en_q[2]);
    wire [1:0] nxt = (ch == 2'd0 && en_q[1]) ? 2'd1 : 2'd2;
    wire [1:0] first_ch = en[0] ? 2'd0 : (en[1] ? 2'd1 : 2'd2);

    assign last_cycle = busy && (s == S_LAST) && !has_nxt;
    assign commit     = busy && (s == S_LAST);
    assign commit_ch  = ch;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy    <= 1'b0;
            s       <= 4'd0;
            ch      <= 2'd0;
            en_q    <= 3'd0;
            cyc_cnt <= 8'd0;
        end else if (start) begin
            busy    <= 1'b1;
            s       <= 4'd0;
            ch      <= first_ch;
            en_q    <= en;
            cyc_cnt <= 8'd0;
        end else if (busy) begin
            cyc_cnt <= cyc_cnt + 8'd1;
            if (s == S_LAST) begin
                s <= 4'd0;
                if (has_nxt) ch <= nxt;
                else         busy <= 1'b0;
            end else begin
                s <= s + 4'd1;
            end
        end
    end

    //--------------------------------------------------------------------------
    // Operands of the current channel (flat bus -> named words)
    //--------------------------------------------------------------------------
    wire       pf_load = start | (busy && (s == S_LAST) && has_nxt);
    wire [1:0] pf_ch   = start ? first_ch : nxt;
    wire       pf_clr  = start & srst[pf_ch];      // SOFT_RST + START in one write: state words read as 0
    reg signed [31:0] r_kp, r_kits, r_kda, r_kdb, r_omax, r_omin, r_imax, r_imin,
                      r_sp, r_meas, r_i, r_d, r_yprev, r_eprev;      // no reset: loaded before first use
    reg signed [31:0] r_beta, r_slewr, r_uprev, r_ff;

    always @(posedge clk) begin
        if (pf_load) begin
            r_kp    <= ch_regs[({pf_ch, 4'd0} + {2'b00, `PID_CW_KP})      * 32 +: 32];
            r_kits  <= ch_regs[({pf_ch, 4'd0} + {2'b00, `PID_CW_KI_TS})   * 32 +: 32];
            r_kda   <= ch_regs[({pf_ch, 4'd0} + {2'b00, `PID_CW_KD_A})    * 32 +: 32];
            r_kdb   <= ch_regs[({pf_ch, 4'd0} + {2'b00, `PID_CW_KD_B})    * 32 +: 32];
            r_omax  <= ch_regs[({pf_ch, 4'd0} + {2'b00, `PID_CW_OUT_MAX}) * 32 +: 32];
            r_omin  <= ch_regs[({pf_ch, 4'd0} + {2'b00, `PID_CW_OUT_MIN}) * 32 +: 32];
            r_imax  <= ch_regs[({pf_ch, 4'd0} + {2'b00, `PID_CW_I_MAX})   * 32 +: 32];
            r_imin  <= ch_regs[({pf_ch, 4'd0} + {2'b00, `PID_CW_I_MIN})   * 32 +: 32];
            r_sp    <= ch_regs[({pf_ch, 4'd0} + {2'b00, `PID_CW_SP})      * 32 +: 32];
            r_meas  <= ch_regs[({pf_ch, 4'd0} + {2'b00, `PID_CW_MEAS})    * 32 +: 32];
            r_i     <= pf_clr ? 32'sd0 : ch_regs[({pf_ch, 4'd0} + {2'b00, `PID_CW_I_STATE}) * 32 +: 32];
            r_d     <= pf_clr ? 32'sd0 : ch_regs[({pf_ch, 4'd0} + {2'b00, `PID_CW_D_STATE}) * 32 +: 32];
            r_yprev <= pf_clr ? 32'sd0 : ch_regs[({pf_ch, 4'd0} + {2'b00, `PID_CW_Y_PREV})  * 32 +: 32];
            r_eprev <= pf_clr ? 32'sd0 : ch_regs[({pf_ch, 4'd0} + {2'b00, `PID_CW_E_PREV})  * 32 +: 32];
            r_beta  <= beta_regs[pf_ch * 32 +: 32];
            r_slewr <= slewr_regs[pf_ch * 32 +: 32];
            r_uprev <= pf_clr ? 32'sd0 : uprev_regs[pf_ch * 32 +: 32];
            r_ff    <= ff_regs[pf_ch * 32 +: 32];
        end
    end

    wire aw_k    = aw_en[ch];
    wire dsrc_k  = d_src[ch];
    wire first_k = first[ch];
    wire spw_k   = spw_en[ch];
    wire ff_k    = ff_en[ch];
    wire slew_k  = slew_en[ch];

    //--------------------------------------------------------------------------
    // Working registers (no reset: always written before being read)
    //--------------------------------------------------------------------------
    reg signed [31:0] w_e, w_dy, w_P, w_ti, w_tda, w_tdb, w_D, w_Ic, w_pd, w_v, w_Inew, w_usum, w_u;
    reg signed [31:0] w_rw, w_ep, w_slo, w_shi, w_pdf, w_uc;
    reg               w_frz;
    reg               w_sat;
    reg               ovf_acc;

    //--------------------------------------------------------------------------
    // Multiplier issue (steps 0..4)
    //--------------------------------------------------------------------------
    localparam [3:0] T_RW = 4'd0, T_TDA = 4'd1, T_TDB = 4'd2, T_P = 4'd3, T_TI = 4'd4;

    reg                m_valid;
    reg signed [31:0]  m_a, m_b;
    reg                m_sh31;
    reg        [3:0]   m_tag;

    always @(*) begin
        m_valid = 1'b0;
        m_a     = 32'sd0;
        m_b     = 32'sd0;
        m_sh31  = 1'b0;
        m_tag   = 4'd0;
        if (busy) begin
            case (s)
                4'd0: begin m_valid = 1'b1; m_a = r_beta; m_b = r_sp;  m_sh31 = 1'b0; m_tag = T_RW;  end // @op 0 MUL rw
                4'd1: begin m_valid = 1'b1; m_a = r_kda;  m_b = r_d;   m_sh31 = 1'b1; m_tag = T_TDA; end // @op 1 MUL t_da
                4'd2: begin m_valid = 1'b1; m_a = r_kdb;  m_b = w_dy;  m_sh31 = 1'b0; m_tag = T_TDB; end // @op 2 MUL t_db
                4'd3: begin m_valid = 1'b1; m_a = r_kp;   m_b = w_ep;  m_sh31 = 1'b0; m_tag = T_P;   end // @op 3 MUL P
                4'd4: begin m_valid = 1'b1; m_a = r_kits; m_b = w_e;   m_sh31 = 1'b1; m_tag = T_TI;  end // @op 4 MUL t_i
                default: ;
            endcase
        end
    end

    wire               q_valid;
    wire signed [31:0] q_y;
    wire               q_ovf;
    wire        [3:0]  q_tag;

    q_mul #(.TAG_W(4)) u_mul (
        .clk       (clk),
        .rst_n     (rst_n),
        .in_valid  (m_valid),
        .a         (m_a),
        .b         (m_b),
        .sh31      (m_sh31),
        .in_tag    (m_tag),
        .out_valid (q_valid),
        .y         (q_y),
        .ovf       (q_ovf),
        .out_tag   (q_tag)
    );

    //--------------------------------------------------------------------------
    // ALU (add/sub, saturating) operand selection
    //--------------------------------------------------------------------------
    reg signed [31:0] a_a, a_b;
    reg               a_sub;
    reg               a_ovf_en;           // this step's ALU result counts for the OVF flag

    always @(*) begin
        a_a      = 32'sd0;
        a_b      = 32'sd0;
        a_sub    = 1'b0;
        a_ovf_en = 1'b0;
        case (s)
            4'd0:  begin a_a = r_sp;    a_b = r_meas;   a_sub = 1'b1; a_ovf_en = 1'b1; end                    // @op 0 ALU e
            4'd1:  begin                                                                                       // @op 1 ALU dy
                       if (dsrc_k) begin a_a = r_meas;  a_b = r_yprev; end
                       else        begin a_a = r_eprev; a_b = w_e;     end
                       a_sub = 1'b1; a_ovf_en = ~first_k;
                   end
            4'd2:  begin a_a = q_y;     a_b = r_meas;   a_sub = 1'b1; a_ovf_en = spw_k; end                   // @op 2 ALU e_p
            4'd3:  begin a_a = r_uprev; a_b = r_slewr;  a_sub = 1'b1; a_ovf_en = slew_k & ~first_k; end       // @op 3 ALU s_lo
            4'd4:  begin a_a = w_tda;   a_b = q_y;      a_sub = 1'b1; a_ovf_en = 1'b1; end                    // @op 4 ALU D
            4'd5:  begin a_a = q_y;     a_b = w_D;      a_sub = 1'b0; a_ovf_en = 1'b1; end                    // @op 5 ALU pd
            4'd6:  begin a_a = r_i;     a_b = q_y;      a_sub = 1'b0; a_ovf_en = 1'b1; end                    // @op 6 ALU I_c
            4'd7:  begin a_a = w_pd;    a_b = r_ff;     a_sub = 1'b0; a_ovf_en = ff_k; end                    // @op 7 ALU pdf
            4'd8:  begin a_a = w_pdf;   a_b = w_Ic;     a_sub = 1'b0; a_ovf_en = 1'b1; end                    // @op 8 ALU v
            4'd9:  begin a_a = r_uprev; a_b = r_slewr;  a_sub = 1'b0; a_ovf_en = slew_k & ~first_k; end       // @op 9 ALU s_hi
            4'd11: begin a_a = w_pdf;   a_b = w_Inew;   a_sub = 1'b0; a_ovf_en = 1'b1; end                    // @op 11 ALU u_sum
            default: ;
        endcase
    end

    wire signed [31:0] a_y;
    wire               a_ovf;

    sat_addsub u_alu (.a(a_a), .b(a_b), .sub(a_sub), .y(a_y), .ovf(a_ovf));

    //--------------------------------------------------------------------------
    // CMP / clamp operand selection
    //--------------------------------------------------------------------------
    reg signed [31:0] k_x, k_lo, k_hi;

    always @(*) begin
        k_x  = 32'sd0;
        k_lo = 32'sd0;
        k_hi = 32'sd0;
        case (s)
            4'd9:  begin k_x = w_v;    k_lo = r_omin; k_hi = r_omax; end                                   // @op 9 CMP frz
            4'd10: begin k_x = w_Ic;   k_lo = r_imin; k_hi = r_imax; end                                   // @op 10 CMP I_new
            4'd12: begin k_x = w_usum; k_lo = r_omin; k_hi = r_omax; end                                   // @op 12 CMP u_c
            4'd13: begin k_x = w_uc;   k_lo = w_slo;  k_hi = w_shi;  end                                   // @op 13 CMP u
            default: ;
        endcase
    end

    wire               k_lt, k_gt;
    wire signed [31:0] k_y;

    clamp_cmp u_cmp (.x(k_x), .lo(k_lo), .hi(k_hi), .lt(k_lt), .gt(k_gt), .y(k_y));

    wire e_pos = ~w_e[31] & (|w_e);
    wire e_neg = w_e[31];

    //--------------------------------------------------------------------------
    // Register updates
    //--------------------------------------------------------------------------
    wire q_ovf_en = (q_tag == T_RW) ? spw_k : 1'b1;

    always @(posedge clk) begin
        if (busy) begin
            case (s)
                4'd0:  w_e    <= a_y;
                4'd1:  w_dy   <= first_k ? 32'sd0 : a_y;
                4'd2:  w_ep   <= spw_k ? a_y : w_e;
                4'd3:  w_slo  <= a_y;
                4'd4:  w_D    <= a_y;
                4'd5:  w_pd   <= a_y;
                4'd6:  w_Ic   <= a_y;
                4'd7:  w_pdf  <= ff_k ? a_y : w_pd;
                4'd8:  w_v    <= a_y;
                4'd9:  begin
                    w_frz  <= aw_k & ((k_gt & e_pos) | (k_lt & e_neg));
                    w_shi  <= a_y;
                end
                4'd10: w_Inew <= w_frz ? r_i : k_y;
                4'd11: w_usum <= a_y;
                4'd12: begin
                    w_uc  <= k_y;
                    w_sat <= k_lt | k_gt;
                end
                4'd13: w_u    <= (slew_k && !first_k) ? k_y : w_uc;
                default: ;
            endcase
        end
        // multiplier results, steered by tag
        if (q_valid) begin
            case (q_tag)
                T_RW:  w_rw  <= q_y;
                T_TDA: w_tda <= q_y;
                T_TDB: w_tdb <= q_y;
                T_P:   w_P   <= q_y;
                T_TI:  w_ti  <= q_y;
                default: ;
            endcase
        end
        // OVF accumulation: cleared by step 0 of each channel
        ovf_acc <= ((busy && s == 4'd0) ? 1'b0 : ovf_acc)
                 | (busy & a_ovf_en & a_ovf)
                 | (q_valid & q_ovf_en & q_ovf);
    end

    //--------------------------------------------------------------------------
    // Commit data (consumed by pid_mmio in the last cycle of the channel)
    //--------------------------------------------------------------------------
    assign c_u   = (slew_k && !first_k) ? k_y : w_uc;
    assign c_i   = w_Inew;
    assign c_d   = w_D;
    assign c_e   = w_e;
    assign c_p   = w_P;
    assign c_sat = w_sat;
    assign c_awf = w_frz;
    assign c_ovf = ovf_acc;
    assign c_slw = (slew_k && !first_k) ? (k_lt | k_gt) : 1'b0;

endmodule

`default_nettype wire
