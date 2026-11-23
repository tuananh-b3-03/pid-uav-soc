//==============================================================================
// File        : pid_core.v
// Project     : PID-UAV-SoC — PID Engine
// Description : FSM + datapath of the PID engine (docs/microarch.md sections 2, 3)
//
//   One q_mul (2-stage), one sat_addsub, one clamp_cmp, shared by the three
//   channels, which are computed one after the other (ROLL -> PITCH -> YAW,
//   skipping channels whose bit in `en` is 0). 12 cycles per channel.
//   Per-channel registers (config, SP, MEAS, state) live in pid_mmio and are
//   read here through the flat bus `ch_regs`; results go back through the
//   `commit` strobe in the last cycle of each channel.
//
//   Microcode (cycle s of a channel; MUL result usable 2 cycles after issue):
//     s0  MUL t_da = KD_A*D_STATE >>31        ALU e    = SP - MEAS
//     s1  MUL P    = KP*e         >>16        ALU dy   = FIRST ? 0 : D_SRC ? MEAS-Y_PREV : E_PREV-e
//     s2  MUL t_db = KD_B*dy      >>16
//     s3  MUL t_i  = KI_TS*e      >>31
//     s4                                      ALU D    = t_da - t_db   (t_db read from q_mul.y, bypass)
//     s5                                      ALU I_c  = I_STATE + t_i (t_i  read from q_mul.y, bypass)
//     s6                                      ALU pd   = P + D
//     s7                                      ALU v    = pd + I_c
//     s8  CMP frz   = AW_EN & ((v > OUT_MAX & e > 0) | (v < OUT_MIN & e < 0))
//     s9  CMP I_new = frz ? I_STATE : clamp(I_c, I_MIN, I_MAX)
//     s10                                     ALU u_sum = pd + I_new
//     s11 CMP u     = clamp(u_sum, OUT_MIN, OUT_MAX)       -> commit
//   The lines marked "@op" below are parsed by model/test_pid_rtl_static.py and
//   compared with the schedule of model/pid_arch.py (same cycle, same unit).
//
//   q_mul results are valid on its output for exactly one cycle; they are also
//   captured into w_tda / w_P / w_tdb / w_ti (tag-steered), so these registers
//   hold the value from the next cycle on. The model's working registers equal
//   w_* at the cycle after `commit` (all 12 TRACE_KEYS), which tb_pid_core checks.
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
    input  wire [1535:0] ch_regs,        // 3 channels x 16 words x 32 bit, word = {ch, idx}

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
    output wire          c_ovf
);

    //--------------------------------------------------------------------------
    // Sequencer
    //--------------------------------------------------------------------------
    localparam [3:0] S_LAST = 4'd11;

    reg  [3:0] s;                         // step inside the channel, 0..11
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
    // Operand pre-fetch (P2): the 14 words of the channel about to run are registered at the edge that
    // starts it (START for the first channel, the last step of the previous channel otherwise), so the
    // 1536-bit channel mux feeds only these registers and is off the MUL/ALU paths. No extra cycle: the bus
    // cannot write while BUSY (D15) and a channel's own words are only written by its commit, after use.
    wire       pf_load = start | (busy && (s == S_LAST) && has_nxt);
    wire [1:0] pf_ch   = start ? first_ch : nxt;
    wire       pf_clr  = start & srst[pf_ch];      // SOFT_RST + START in one write: state words read as 0
    reg signed [31:0] r_kp, r_kits, r_kda, r_kdb, r_omax, r_omin, r_imax, r_imin,
                      r_sp, r_meas, r_i, r_d, r_yprev, r_eprev;      // no reset: loaded before first use
    always @(posedge clk) begin
        if (pf_load) begin
            r_kp    <= ch_regs[({pf_ch, 4'd0} + `PID_CW_KP)      * 32 +: 32];
            r_kits  <= ch_regs[({pf_ch, 4'd0} + `PID_CW_KI_TS)   * 32 +: 32];
            r_kda   <= ch_regs[({pf_ch, 4'd0} + `PID_CW_KD_A)    * 32 +: 32];
            r_kdb   <= ch_regs[({pf_ch, 4'd0} + `PID_CW_KD_B)    * 32 +: 32];
            r_omax  <= ch_regs[({pf_ch, 4'd0} + `PID_CW_OUT_MAX) * 32 +: 32];
            r_omin  <= ch_regs[({pf_ch, 4'd0} + `PID_CW_OUT_MIN) * 32 +: 32];
            r_imax  <= ch_regs[({pf_ch, 4'd0} + `PID_CW_I_MAX)   * 32 +: 32];
            r_imin  <= ch_regs[({pf_ch, 4'd0} + `PID_CW_I_MIN)   * 32 +: 32];
            r_sp    <= ch_regs[({pf_ch, 4'd0} + `PID_CW_SP)      * 32 +: 32];
            r_meas  <= ch_regs[({pf_ch, 4'd0} + `PID_CW_MEAS)    * 32 +: 32];
            r_i     <= pf_clr ? 32'sd0 : ch_regs[({pf_ch, 4'd0} + `PID_CW_I_STATE) * 32 +: 32];
            r_d     <= pf_clr ? 32'sd0 : ch_regs[({pf_ch, 4'd0} + `PID_CW_D_STATE) * 32 +: 32];
            r_yprev <= pf_clr ? 32'sd0 : ch_regs[({pf_ch, 4'd0} + `PID_CW_Y_PREV)  * 32 +: 32];
            r_eprev <= pf_clr ? 32'sd0 : ch_regs[({pf_ch, 4'd0} + `PID_CW_E_PREV)  * 32 +: 32];
        end
    end

    wire aw_k    = aw_en[ch];
    wire dsrc_k  = d_src[ch];
    wire first_k = first[ch];

    //--------------------------------------------------------------------------
    // Working registers (no reset: always written before being read)
    //--------------------------------------------------------------------------
    reg signed [31:0] w_e, w_dy, w_P, w_ti, w_tda, w_tdb, w_D, w_Ic, w_pd, w_v, w_Inew, w_usum, w_u;
    reg               w_frz;
    reg               ovf_acc;

    //--------------------------------------------------------------------------
    // Multiplier issue (steps 0..3)
    //--------------------------------------------------------------------------
    localparam [3:0] T_TDA = 4'd0, T_P = 4'd1, T_TDB = 4'd2, T_TI = 4'd3;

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
                4'd0: begin m_valid = 1'b1; m_a = r_kda;  m_b = r_d;   m_sh31 = 1'b1; m_tag = T_TDA; end // @op 0 MUL t_da
                4'd1: begin m_valid = 1'b1; m_a = r_kp;   m_b = w_e;   m_sh31 = 1'b0; m_tag = T_P;   end // @op 1 MUL P
                4'd2: begin m_valid = 1'b1; m_a = r_kdb;  m_b = w_dy;  m_sh31 = 1'b0; m_tag = T_TDB; end // @op 2 MUL t_db
                4'd3: begin m_valid = 1'b1; m_a = r_kits; m_b = w_e;   m_sh31 = 1'b1; m_tag = T_TI;  end // @op 3 MUL t_i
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
            4'd0:  begin a_a = r_sp;  a_b = r_meas; a_sub = 1'b1; a_ovf_en = 1'b1; end                  // @op 0 ALU e
            4'd1:  begin                                                                                  // @op 1 ALU dy
                       if (dsrc_k) begin a_a = r_meas;  a_b = r_yprev; end
                       else        begin a_a = r_eprev; a_b = w_e;     end
                       a_sub = 1'b1; a_ovf_en = ~first_k;
                   end
            4'd4:  begin a_a = w_tda; a_b = q_y;   a_sub = 1'b1; a_ovf_en = 1'b1; end                    // @op 4 ALU D
            4'd5:  begin a_a = r_i;   a_b = q_y;   a_sub = 1'b0; a_ovf_en = 1'b1; end                    // @op 5 ALU I_c
            4'd6:  begin a_a = w_P;   a_b = w_D;   a_sub = 1'b0; a_ovf_en = 1'b1; end                    // @op 6 ALU pd
            4'd7:  begin a_a = w_pd;  a_b = w_Ic;  a_sub = 1'b0; a_ovf_en = 1'b1; end                    // @op 7 ALU v
            4'd10: begin a_a = w_pd;  a_b = w_Inew; a_sub = 1'b0; a_ovf_en = 1'b1; end                   // @op 10 ALU u_sum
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
            4'd8:  begin k_x = w_v;    k_lo = r_omin; k_hi = r_omax; end                                   // @op 8 CMP frz
            4'd9:  begin k_x = w_Ic;   k_lo = r_imin; k_hi = r_imax; end                                   // @op 9 CMP I_new
            4'd11: begin k_x = w_usum; k_lo = r_omin; k_hi = r_omax; end                                   // @op 11 CMP u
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
    always @(posedge clk) begin
        if (busy) begin
            case (s)
                4'd0:  w_e    <= a_y;
                4'd1:  w_dy   <= first_k ? 32'sd0 : a_y;
                4'd4:  w_D    <= a_y;
                4'd5:  w_Ic   <= a_y;
                4'd6:  w_pd   <= a_y;
                4'd7:  w_v    <= a_y;
                4'd8:  w_frz  <= aw_k & ((k_gt & e_pos) | (k_lt & e_neg));
                4'd9:  w_Inew <= w_frz ? r_i : k_y;
                4'd10: w_usum <= a_y;
                4'd11: w_u    <= k_y;
                default: ;
            endcase
        end
        // multiplier results, steered by tag (also read directly from q_y at s4 / s5)
        if (q_valid) begin
            case (q_tag)
                T_TDA: w_tda <= q_y;
                T_P:   w_P   <= q_y;
                T_TDB: w_tdb <= q_y;
                T_TI:  w_ti  <= q_y;
                default: ;
            endcase
        end
        // OVF accumulation: cleared by step 0 of each channel
        ovf_acc <= ((busy && s == 4'd0) ? 1'b0 : ovf_acc)
                 | (busy & a_ovf_en & a_ovf)
                 | (q_valid & q_ovf);
    end

    //--------------------------------------------------------------------------
    // Commit data (consumed by pid_mmio in the last cycle of the channel)
    //--------------------------------------------------------------------------
    assign c_u   = k_y;                    // clamp of u_sum, same value as w_u after this edge
    assign c_i   = w_Inew;
    assign c_d   = w_D;
    assign c_e   = w_e;
    assign c_p   = w_P;
    assign c_sat = k_lt | k_gt;
    assign c_awf = w_frz;
    assign c_ovf = ovf_acc;

endmodule

`default_nettype wire
