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
    reg [31:0] vcfg [0:NMAX*10-1];
    reg [31:0] vin  [0:NMAX*2-1];
    reg [31:0] vexp [0:NMAX*5-1];
    reg [31:0] vwr  [0:NMAX*12-1];
    reg [31:0] vsec [0:4];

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
    // monitors: FSM sequence and commit-cycle comparison of the working regs
    //--------------------------------------------------------------------------
    integer err_fsm, err_wr, n_commit, err_order;
    integer busy_cycles;
    reg [3:0] s_prev;
    reg       busy_prev;
    integer   exp_vec [0:2];          // vector index being computed per channel
    reg       chk_on;                 // work-register comparison enabled
    reg       chk_out = 1'b1;         // OUT/I/D/P/flags comparison enabled (off in the CH_EN mask test)
    integer   last_commit_ch;

    wire [3:0] f_s  = dut.u_core.s;
    wire       f_b  = dut.u_core.busy;

    always @(negedge clk) begin
        // FSM: s counts 0..11 consecutively while busy
        if (f_b) begin
            busy_cycles = busy_cycles + 1;
            if (busy_prev && s_prev != 4'd11 && f_s != s_prev + 4'd1) begin
                err_fsm = err_fsm + 1;
                if (err_fsm <= 5) $display("  ERR fsm: s %0d -> %0d", s_prev, f_s);
            end
            if ((!busy_prev || s_prev == 4'd11) && f_s != 4'd0) begin
                err_fsm = err_fsm + 1;
                if (err_fsm <= 5) $display("  ERR fsm: step start at s=%0d", f_s);
            end
        end
        busy_prev = f_b;
        s_prev    = f_s;
        // commit cycle: all 11 registers valid, u visible as c_u
        if (dut.u_core.commit) begin
            n_commit = n_commit + 1;
            if (chk_on) begin : cmp
                integer v, ch;
                ch = dut.u_core.commit_ch;
                v  = exp_vec[ch];
                if (dut.u_core.w_e    !== vwr[v*12+0]  || dut.u_core.w_dy   !== vwr[v*12+1] ||
                    dut.u_core.w_P    !== vwr[v*12+2]  || dut.u_core.w_ti   !== vwr[v*12+3] ||
                    dut.u_core.w_tda  !== vwr[v*12+4]  || dut.u_core.w_tdb  !== vwr[v*12+5] ||
                    dut.u_core.w_D    !== vwr[v*12+6]  || dut.u_core.w_Ic   !== vwr[v*12+7] ||
                    dut.u_core.w_pd   !== vwr[v*12+8]  || dut.u_core.w_v    !== vwr[v*12+9] ||
                    dut.u_core.w_Inew !== vwr[v*12+10] || dut.u_core.c_u    !== vwr[v*12+11]) begin
                    err_wr = err_wr + 1;
                    if (err_wr <= 5)
                        $display("  ERR work regs vec %0d ch %0d: e=%h dy=%h P=%h ti=%h tda=%h tdb=%h D=%h Ic=%h pd=%h v=%h In=%h u=%h",
                                 v, ch, dut.u_core.w_e, dut.u_core.w_dy, dut.u_core.w_P, dut.u_core.w_ti,
                                 dut.u_core.w_tda, dut.u_core.w_tdb, dut.u_core.w_D, dut.u_core.w_Ic,
                                 dut.u_core.w_pd, dut.u_core.w_v, dut.u_core.w_Inew, dut.u_core.c_u);
                end
            end
            // channel order inside a run must be increasing
            if (last_commit_ch >= 0 && dut.u_core.commit_ch <= last_commit_ch && dut.u_core.s == 4'd11 &&
                last_commit_ch != 9) begin
                err_order = err_order + 1;
            end
            last_commit_ch = dut.u_core.commit_ch;
        end
    end

    //--------------------------------------------------------------------------
    // firmware sequence for a set of lanes (channel -> vector index)
    //--------------------------------------------------------------------------
    reg [31:0] shadow [0:2][0:7];
    reg        shadow_ok [0:2][0:7];

    integer err_out, err_flag, err_cyc, steps, cyc_min, cyc_max, bad_start;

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
        $readmemh("vectors/vec_wr.hex",  vwr);
        $readmemh("vectors/vec_sec.hex", vsec);
        n = vsec[0]; sec_roll = vsec[1]; sec_len = vsec[4];
        err_fsm = 0; err_wr = 0; err_order = 0; n_commit = 0; busy_cycles = 0; busy_prev = 0; s_prev = 0;
        err_out = 0; err_flag = 0; err_cyc = 0; steps = 0; cyc_min = 1000; cyc_max = 0; bad_start = 0;
        err_mask = 0; n_mask = 0; chk_on = 0; last_commit_ch = -1;
        if (n <= 0 || n > NMAX) begin $display("[FAIL] tb_pid_core: bad vec_sec (N=%0d)", n); $finish; end

        repeat (4) @(posedge clk);
        #1 rst_n = 1;
        repeat (2) @(posedge clk);

        //---------------- F4: single channel, every vector, three channels
        chk_on = 1;
        for (k = 0; k < 3; k = k + 1) begin
            clear_shadow;
            bwr(8'h00, 32'h7772);                       // SOFT_RST all, defaults
            for (j = 0; j < n; j = j + 1) begin
                vi[0] = j; vi[1] = j; vi[2] = j;
                run_step(3'b001 << k, 12);
            end
        end
        n_f4 = steps;
        $display("F4 done: %0d channel-steps, mismatches out=%0d flags=%0d work=%0d fsm=%0d cyc=%0d",
                 n_f4, err_out, err_flag, err_wr, err_fsm, err_cyc);

        //---------------- F5a: three channels in one START (closed loop), 36 cycles
        clear_shadow;
        bwr(8'h00, 32'h7772);
        for (j = 0; j < sec_len; j = j + 1) begin
            vi[0] = sec_roll + j;
            vi[1] = vsec[2] + j;
            vi[2] = vsec[3] + j;
            run_step(3'b111, 36);
        end
        n_f5 = sec_len * 3;
        $display("F5 closed loop done: %0d channel-steps, mismatches out=%0d flags=%0d work=%0d order=%0d cyc=%0d",
                 n_f5, err_out, err_flag, err_wr, err_order, err_cyc);

        //---------------- F5b: every CH_EN mask 1..7, 12 cycles per enabled channel, others untouched
        chk_on = 0; chk_out = 0;          // vectors 20..22 expect history; only cycles and untouched channels matter
        for (m = 1; m < 8; m = m + 1) begin
            clear_shadow;
            bwr(8'h00, 32'h7772);
            for (k = 0; k < 3; k = k + 1) brd(caddr(k, 10), ref_out[k]);   // OUT after reset = 0
            vi[0] = 20; vi[1] = 21; vi[2] = 22;
            pc = (m & 1) + ((m >> 1) & 1) + ((m >> 2) & 1);
            // steps 20..22 have cfg flags of their own; only the cycle count and untouched channels matter here
            run_step(m[2:0], 12 * pc);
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

        //---------------- summary
        $display("RESULT tb_pid_core f4_steps=%0d f5_steps=%0d out_err=%0d flag_err=%0d work_err=%0d fsm_err=%0d cyc_err=%0d order_err=%0d mask_err=%0d commits=%0d cyc_min=%0d cyc_max=%0d bad_status=%0d",
                 n_f4, n_f5, err_out, err_flag, err_wr, err_fsm, err_cyc, err_order, err_mask, n_commit, cyc_min, cyc_max, bad_start);
        if (err_out + err_flag + err_wr + err_fsm + err_cyc + err_order + err_mask + bad_start == 0)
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
