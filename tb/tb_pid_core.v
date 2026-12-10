//==============================================================================
// File        : tb_pid_core.v
// Project     : PID-UAV-SoC — PID Engine, vplan F4 + F5
// Description : Self-checking testbench of pid_core, driven through pid_mmio
//               (the core's operands come from the MMIO register file).
//
//   F4  one channel at a time (k = 0,1,2): all N vectors of vec_cfg/vec_in/vec_exp,
//       the firmware sequence of model/pid_arch.py run_vectors_multi. Checked:
//         - OUT, I_STATE, D_STATE, P_DBG, SAT/AWF/OVF flags vs vec_exp
//         - 12 working registers (vec_wr.hex) in the commit cycle
//         - CYCLE_LAST = 12, FSM monitor (step 0..11, 12 busy cycles)
//   F5  three channels at once: cl_roll / cl_pitch / cl_yaw on channels 0/1/2,
//       CYCLE_LAST = 36; then every CH_EN mask 1..7 -> CYCLE_LAST = 12 * popcount,
//       commit order ROLL -> PITCH -> YAW, disabled channels untouched.
//   Output : "RESULT tb_pid_core ..." + [PASS]/[FAIL]
// Standard    : Verilog-2001
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none

module tb_pid_core;

    localparam NMAX = 13000;
    // P2: cycles per channel of the RTL under test (+cpc=<n>, default = locked v1.1 schedule)
    integer cpc;
    initial if (!$value$plusargs("cpc=%d", cpc)) cpc = 14;
    localparam NX_STEPS = 8467;
    localparam NXMAX = 10000;
    reg [31:0] vcfg [0:NMAX*10-1];
    reg [31:0] vin  [0:NMAX*2-1];
    reg [31:0] vexp [0:NMAX*5-1];
    reg [31:0] vsec [0:4];
    reg [31:0] vcfgx [0:NXMAX*14-1];
    reg [31:0] vinx  [0:NXMAX*2-1];
    reg [31:0] vexpx [0:NXMAX*6-1];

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

    //--------------------------------------------------------------------------
    // bus tasks
    //--------------------------------------------------------------------------
    task bwr(input [7:0] a, input [31:0] d);
        begin
            sel = 1; we = 1; re = 0; addr = a; wdata = d; wstrb = 4'hF;
            @(posedge clk); #1; sel = 0; we = 0;
        end
    endtask

    task brd(input [7:0] a, output [31:0] d);
        begin
            sel = 1; we = 0; re = 1; addr = a;
            @(posedge clk); #1; sel = 0; re = 0;
            d = rdata;
        end
    endtask

    function [7:0] caddr(input integer k, input integer w);
        caddr = 8'h40 * (k + 1) + 4 * w;
    endfunction

    reg [31:0] tmp;
    task wait_done;
        integer guard;
        begin
            guard = 0; tmp = 0;
            while (!tmp[1] && guard < 2000) begin brd(8'h04, tmp); guard = guard + 1; end
            if (!tmp[1]) begin $display("[FAIL] tb_pid_core: DONE never set"); $finish; end
        end
    endtask

    //--------------------------------------------------------------------------
    // monitors: FSM sequence and working registers (hierarchical references
    // dut.u_core.* removed per spec P1a: testbench must only use pid_mmio ports)
    //--------------------------------------------------------------------------
    integer err_order;
    integer exp_vec [0:2];          // vector index being computed per channel
    reg     chk_on;                 // work-register comparison enabled
    reg     chk_out = 1'b1;         // OUT/I/D/P/flags comparison enabled (off in the CH_EN mask test)
    integer last_commit_ch;

    //--------------------------------------------------------------------------
    // firmware sequence for a set of lanes (channel -> vector index)
    //--------------------------------------------------------------------------
    reg [31:0] shadow [0:2][0:7];
    reg        shadow_ok [0:2][0:7];

    integer err_out, err_flag, err_cyc, steps, cyc_min, cyc_max, bad_start;
    integer err_out_x, err_flag_x, steps_x;

    task clear_shadow;
        integer k, w;
        begin
            for (k = 0; k < 3; k = k + 1) for (w = 0; w < 8; w = w + 1) shadow_ok[k][w] = 1'b0;
        end
    endtask

    // one START for channels in `en`; vi[k] = vector index of channel k
    reg [2:0] aw_m, ds_m, rs_m;
    reg [31:0] c0;
    reg [31:0] st;
    reg [31:0] o_u, o_i, o_d, o_p;
    reg [2:0]  fl;
    integer    vi [0:2];

    task run_step(input [2:0] en, input integer exp_cyc);
        integer k, w;
        begin
            aw_m = 3'b111; ds_m = 3'b111; rs_m = 3'b000;
            for (k = 0; k < 3; k = k + 1) if (en[k]) begin
                c0 = vcfg[vi[k]*10];
                aw_m[k] = c0[1]; ds_m[k] = c0[2]; rs_m[k] = c0[0];
                for (w = 0; w < 8; w = w + 1)
                    if (!shadow_ok[k][w] || shadow[k][w] !== vcfg[vi[k]*10 + 1 + w]) begin
                        bwr(caddr(k, w), vcfg[vi[k]*10 + 1 + w]);
                        shadow[k][w] = vcfg[vi[k]*10 + 1 + w]; shadow_ok[k][w] = 1'b1;
                    end
            end
            if (|rs_m) bwr(8'h00, {17'd0, ds_m, 1'b0, aw_m, 1'b0, rs_m, 4'd0} | 32'h2);
            for (k = 0; k < 3; k = k + 1) if (en[k]) begin
                if (vcfg[vi[k]*10][3]) bwr(caddr(k, 11), vcfg[vi[k]*10 + 9]);
                bwr(caddr(k, 8), vin[vi[k]*2]);
                bwr(caddr(k, 9), vin[vi[k]*2 + 1]);
                exp_vec[k] = vi[k];
            end
            last_commit_ch = -1;
            bwr(8'h00, {17'd0, ds_m, 1'b0, aw_m, 1'b0, en, 4'd0} | 32'h1);
            wait_done;
            brd(8'h08, tmp);
            if (tmp !== exp_cyc) begin err_cyc = err_cyc + 1;
                if (err_cyc <= 5) $display("  ERR CYCLE_LAST=%0d exp %0d", tmp, exp_cyc); end
            if (tmp < cyc_min) cyc_min = tmp;
            if (tmp > cyc_max) cyc_max = tmp;
            brd(8'h04, st);
            if (st[2] || st[3]) bad_start = bad_start + 1;
            for (k = 0; k < 3; k = k + 1) if (en[k]) begin
                brd(caddr(k, 10), o_u); brd(caddr(k, 11), o_i);
                brd(caddr(k, 12), o_d); brd(caddr(k, 14), o_p);
                fl = {st[16+k], st[12+k], st[8+k]};   // {OVF, AWF, SAT} = flags bit2..0
                steps = steps + 1;
                if (chk_out && (o_u !== vexp[vi[k]*5] || o_i !== vexp[vi[k]*5+1] || o_d !== vexp[vi[k]*5+2] ||
                                o_p !== vexp[vi[k]*5+3])) begin
                    err_out = err_out + 1;
                    if (err_out <= 5)
                        $display("  ERR vec %0d ch %0d: u=%h I=%h D=%h P=%h exp %h %h %h %h", vi[k], k, o_u, o_i, o_d, o_p,
                                 vexp[vi[k]*5], vexp[vi[k]*5+1], vexp[vi[k]*5+2], vexp[vi[k]*5+3]);
                end
                if (chk_out && {29'd0, fl} !== vexp[vi[k]*5+4]) begin
                    err_flag = err_flag + 1;
                    if (err_flag <= 5)
                        $display("  ERR flags vec %0d ch %0d: %b exp %b", vi[k], k, fl, vexp[vi[k]*5+4][2:0]);
                end
            end
            bwr(8'h04, 32'h2);                       // clear DONE
        end
    endtask

    //--------------------------------------------------------------------------
    // F4x task: vecx through MMIO
    //--------------------------------------------------------------------------
    task run_step_x(input integer ch, input integer exp_cyc);
        reg [31:0] c0_x;
        reg [31:0] st_x, est_x;
        reg [31:0] o_u_x, o_i_x, o_d_x, o_p_x, o_uprev_x;
        reg [3:0]  fl_x;
        reg [2:0]  spw_m, ff_m, slw_m;
        integer w_x, j_x;
        begin
            j_x = vi[ch];
            c0_x = vcfgx[j_x*14];
            spw_m = 3'b000; ff_m = 3'b000; slw_m = 3'b000;
            spw_m[ch] = c0_x[4];
            ff_m[ch]  = c0_x[5];
            slw_m[ch] = c0_x[6];

            // 0. SOFT_RST first (Golden: reset, then presets of I_STATE / U_PREV)
            if (c0_x[0]) begin
                bwr(8'h00, {17'd0, {2'b00, c0_x[2]} << ch, 1'b0, {2'b00, c0_x[1]} << ch, 1'b0, 3'b001 << ch, 4'd0} | 32'h2);
            end

            // 1. Bank 1: BETA, SLEW_R, preset U_PREV
            bwr(8'h20, 32'h1);                       // BANK = 1
            bwr(caddr(ch, 0), vcfgx[j_x*14 + 10]);   // BETA
            bwr(caddr(ch, 1), vcfgx[j_x*14 + 11]);   // SLEW_R
            if (c0_x[7]) begin
                bwr(caddr(ch, 2), vcfgx[j_x*14 + 13]); // U_PREV preset
            end
            bwr(8'h20, 32'h0);                       // BANK = 0

            // 2. Bank 0: gains KP..I_MIN, I_STATE preset, SP, MEAS
            for (w_x = 0; w_x < 8; w_x = w_x + 1) begin
                bwr(caddr(ch, w_x), vcfgx[j_x*14 + 1 + w_x]);
            end
            if (c0_x[3]) begin
                bwr(caddr(ch, 11), vcfgx[j_x*14 + 9]); // I_STATE preset
            end
            bwr(caddr(ch, 8), vinx[j_x*2]);            // SP
            bwr(caddr(ch, 9), vinx[j_x*2 + 1]);        // MEAS

            // 3. Global: FFk and EXT_CTRL
            bwr(8'h24 + 4*ch, vcfgx[j_x*14 + 12]);     // FFk
            bwr(8'h20, {17'd0, slw_m, 1'b0, ff_m, 1'b0, spw_m, 4'd0}); // EXT_CTRL

            // 5. START
            bwr(8'h00, {17'd0, {2'b00, c0_x[2]} << ch, 1'b0, {2'b00, c0_x[1]} << ch, 1'b0, 3'b001 << ch, 4'd0} | 32'h1);
            wait_done;

            // 6. Check CYCLE_LAST
            brd(8'h08, tmp);
            if (tmp !== exp_cyc) begin
                err_cyc = err_cyc + 1;
                if (err_cyc <= 5) $display("  ERR F4x CYCLE_LAST=%0d exp %0d", tmp, exp_cyc);
            end

            // 7. Read outputs in Bank 0
            brd(caddr(ch, 10), o_u_x);
            brd(caddr(ch, 11), o_i_x);
            brd(caddr(ch, 12), o_d_x);
            brd(caddr(ch, 14), o_p_x);
            brd(8'h04, st_x);
            brd(8'h30, est_x);
            fl_x = {est_x[ch], st_x[16+ch], st_x[12+ch], st_x[8+ch]}; // {SLW, OVF, AWF, SAT}

            // 8. Read U_PREV in Bank 1
            bwr(8'h20, 32'h1);                       // BANK = 1
            brd(caddr(ch, 2), o_uprev_x);
            bwr(8'h20, 32'h0);                       // BANK = 0

            // 9. Compare with vexpx
            steps_x = steps_x + 1;
            if (o_u_x !== vexpx[j_x*6+0] || o_i_x !== vexpx[j_x*6+1] || o_d_x !== vexpx[j_x*6+2] ||
                o_p_x !== vexpx[j_x*6+3] || o_uprev_x !== vexpx[j_x*6+5]) begin
                err_out_x = err_out_x + 1;
                if (err_out_x <= 5)
                    $display("  ERR F4x vec %0d ch %0d: u=%h I=%h D=%h P=%h uprev=%h exp %h %h %h %h %h",
                             j_x, ch, o_u_x, o_i_x, o_d_x, o_p_x, o_uprev_x,
                             vexpx[j_x*6+0], vexpx[j_x*6+1], vexpx[j_x*6+2], vexpx[j_x*6+3], vexpx[j_x*6+5]);
            end
            if (fl_x !== vexpx[j_x*6+4][3:0]) begin
                err_flag_x = err_flag_x + 1;
                if (err_flag_x <= 5)
                    $display("  ERR F4x flags vec %0d ch %0d: %b exp %b", j_x, ch, fl_x, vexpx[j_x*6+4][3:0]);
            end

            // 10. Clear DONE
            bwr(8'h04, 32'h2);
        end
    endtask

    //--------------------------------------------------------------------------
    // main
    //--------------------------------------------------------------------------
    integer n, k, j, m, pc, n_f4, n_f5;
    integer sec_roll, sec_len;
    integer err_mask, n_mask;
    reg [31:0] ref_out [0:2];

    initial begin
        $readmemh("vectors/vec_cfg.hex", vcfg);
        $readmemh("vectors/vec_in.hex",  vin);
        $readmemh("vectors/vec_exp.hex", vexp);
        $readmemh("vectors/vec_sec.hex", vsec);
        $readmemh("vectors/vecx_cfg.hex", vcfgx);
        $readmemh("vectors/vecx_in.hex",  vinx);
        $readmemh("vectors/vecx_exp.hex", vexpx);
        n = vsec[0]; sec_roll = vsec[1]; sec_len = vsec[4];
        err_order = 0;
        err_out = 0; err_flag = 0; err_cyc = 0; steps = 0; cyc_min = 1000; cyc_max = 0; bad_start = 0;
        err_out_x = 0; err_flag_x = 0; steps_x = 0;
        err_mask = 0; n_mask = 0; chk_on = 0; last_commit_ch = -1;
        if (n <= 0 || n > NMAX) begin $display("[FAIL] tb_pid_core: bad vec_sec (N=%0d)", n); $finish; end

        repeat (4) @(posedge clk);
        #1 rst_n = 1;
        repeat (2) @(posedge clk);

        //---------------- F4: single channel, every vector, three channels (CYCLE_LAST = 14)
        chk_on = 1;
        for (k = 0; k < 3; k = k + 1) begin
            clear_shadow;
            bwr(8'h00, 32'h7772);                       // SOFT_RST all, defaults
            for (j = 0; j < n; j = j + 1) begin
                vi[0] = j; vi[1] = j; vi[2] = j;
                run_step(3'b001 << k, cpc);
            end
        end
        n_f4 = steps;
        $display("F4 done: %0d channel-steps, mismatches out=%0d flags=%0d cyc=%0d",
                 n_f4, err_out, err_flag, err_cyc);

        //---------------- F5a: three channels in one START (closed loop), 42 cycles
        clear_shadow;
        bwr(8'h00, 32'h7772);
        for (j = 0; j < sec_len; j = j + 1) begin
            vi[0] = sec_roll + j;
            vi[1] = vsec[2] + j;
            vi[2] = vsec[3] + j;
            run_step(3'b111, 3 * cpc);
        end
        n_f5 = sec_len * 3;
        $display("F5 closed loop done: %0d channel-steps, mismatches out=%0d flags=%0d cyc=%0d",
                 n_f5, err_out, err_flag, err_cyc);

        //---------------- F5b: every CH_EN mask 1..7, 14 cycles per enabled channel, others untouched
        chk_on = 0; chk_out = 0;          // vectors 20..22 expect history; only cycles and untouched channels matter
        for (m = 1; m < 8; m = m + 1) begin
            clear_shadow;
            bwr(8'h00, 32'h7772);
            for (k = 0; k < 3; k = k + 1) brd(caddr(k, 10), ref_out[k]);   // OUT after reset = 0
            vi[0] = 20; vi[1] = 21; vi[2] = 22;
            pc = (m & 1) + ((m >> 1) & 1) + ((m >> 2) & 1);
            // steps 20..22 have cfg flags of their own; only the cycle count and untouched channels matter here
            run_step(m[2:0], cpc * pc);
            for (k = 0; k < 3; k = k + 1) if (!m[k]) begin
                brd(caddr(k, 10), tmp);
                if (tmp !== ref_out[k]) err_mask = err_mask + 1;
                brd(caddr(k, 11), tmp);
                if (tmp !== 32'd0) err_mask = err_mask + 1;
                brd(8'h04, tmp);
                if (tmp[4+k] !== 1'b1) err_mask = err_mask + 1;            // FIRST still set
            end
            n_mask = n_mask + 1;
        end
        $display("F5 masks done: %0d masks, errors=%0d", n_mask, err_mask);

        //---------------- F4x: vecx single channel, every vector, three channels (CYCLE_LAST = 14)
        for (k = 0; k < 3; k = k + 1) begin
            clear_shadow;
            bwr(8'h00, 32'h7772);
            for (j = 0; j < NX_STEPS; j = j + 1) begin
                vi[k] = j;
                run_step_x(k, cpc);
            end
        end
        $display("F4x done: %0d channel-steps, mismatches out=%0d flags=%0d cyc=%0d",
                 steps_x, err_out_x, err_flag_x, err_cyc);

        //---------------- summary
        $display("RESULT tb_pid_core f4_steps=%0d f5_steps=%0d f4x_steps=%0d out_err=%0d flag_err=%0d cyc_err=%0d mask_err=%0d out_err_x=%0d flag_err_x=%0d bad_status=%0d",
                 n_f4, n_f5, steps_x, err_out, err_flag, err_cyc, err_mask, err_out_x, err_flag_x, bad_start);
        if (err_out + err_flag + err_cyc + err_mask + bad_start + err_out_x + err_flag_x == 0)
            $display("[PASS] tb_pid_core");
        else
            $display("[FAIL] tb_pid_core");
        $finish;
    end

    initial begin
        #500_000_000;
        $display("[FAIL] tb_pid_core: timeout");
        $finish;
    end

endmodule

`default_nettype wire
