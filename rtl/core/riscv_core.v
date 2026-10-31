//==============================================================================
// File        : riscv_core.v
// Project     : PID-UAV-SoC  (Intel Cyclone V 5CSXFC6D6F31C6N, DE10-Standard)
// Description : RV32I 5-stage in-order pipelined core
//                 IF -> [IF_ID] -> ID -> [ID_EX] -> EX -> [EX_MEM] -> MEM
//                    -> [MEM_WB] -> WB
//
//   * Full forwarding EX/MEM->EX and MEM/WB->EX (ALU, branch compare, JALR,
//     store data); WB->ID through the register-file write-through bypass.
//   * Load-use hazard : 1 bubble.
//   * Branches / JAL / JALR resolved in EX, static not-taken : 2-cycle penalty.
//   * dmem_ready = 0 stalls the whole pipeline (MMIO wait states).
//   * Illegal opcodes, FENCE, ECALL, EBREAK execute as NOP (no CSR/traps).
//   * Misaligned loads/stores are not trapped (byte-lane behaviour undefined
//     for halfword at addr[0]=1 / word at addr[1:0]!=0).
//
//------------------------------------------------------------------------------
// BUS TIMING CONTRACT
//------------------------------------------------------------------------------
//  Instruction bus (IMEM_SYNC_READ = 1, default - Cyclone V M10K):
//     imem_rdata must be the word at the imem_addr presented in the PREVIOUS
//     cycle (i.e. a synchronous ROM: q <= mem[addr] @posedge clk).
//     imem_addr is the "next PC" and is held while the pipeline is stalled.
//     The first cycle after reset is a fetch-wait cycle (no instruction).
//  Instruction bus (IMEM_SYNC_READ = 0):
//     imem_rdata is combinational from imem_addr (= PC) in the same cycle.
//
//  Data bus:
//     A request (dmem_re or dmem_we) is presented by the MEM stage and is
//     held stable until the rising edge at which dmem_ready = 1 ("accept").
//     - Writes take effect at the accept edge (dmem_we & dmem_ready).
//       dmem_wdata is already lane-aligned, dmem_wstrb selects bytes.
//     - DMEM_SYNC_READ = 1 (default, M10K / registered MMIO read mux):
//         dmem_rdata must be valid during the cycle FOLLOWING the accept edge.
//     - DMEM_SYNC_READ = 0 (combinational read):
//         dmem_rdata must be valid in the accept cycle itself.
//     dmem_addr is the full byte address; dmem_rdata is the full 32-bit word
//     (the core selects/extends the byte or halfword).
//     For single-cycle memories tie dmem_ready = 1'b1.
//
// Standard    : Verilog-2001 (Quartus Prime Lite / ModelSim-Intel FPGA Edition)
//==============================================================================
`timescale 1ns / 1ps
`default_nettype none
`include "riscv_defines.vh"

module riscv_core #(
    parameter [31:0] RESET_VECTOR   = 32'h0000_0000,
    parameter        IMEM_SYNC_READ = 1,
    parameter        DMEM_SYNC_READ = 1
)(
    input  wire        clk,
    input  wire        rst_n,

    // Instruction bus
    output wire [31:0] imem_addr,
    input  wire [31:0] imem_rdata,

    // Data / MMIO bus
    output wire [31:0] dmem_addr,
    output wire [31:0] dmem_wdata,
    output wire [3:0]  dmem_wstrb,
    output wire        dmem_we,
    output wire        dmem_re,
    input  wire [31:0] dmem_rdata,
    input  wire        dmem_ready
);

    //==========================================================================
    // Signal declarations
    //==========================================================================
    // Hazard-unit outputs
    wire        pc_en, if_id_en, if_id_flush;
    wire        id_ex_en, id_ex_flush, ex_mem_en, mem_wb_flush;
    wire        redirect;
    wire        load_use_stall, mem_stall;

    // IF
    reg  [31:0] pc;
    reg         fetch_wait_q;         // 1st cycle after reset (sync IMEM only)
    wire        fetch_wait;
    wire [31:0] pc_plus4;
    wire [31:0] pc_next;
    wire        pc_advance;
    wire [31:0] pc_fetch;             // value PC takes at the next edge

    // IF/ID pipeline register
    reg         if_id_valid;
    reg  [31:0] if_id_pc;
    reg  [31:0] if_id_instr;

    // ID
    wire [4:0]  id_rs1, id_rs2, id_rd;
    wire [2:0]  id_funct3;
    wire [31:0] id_rs1_data, id_rs2_data, id_imm;
    wire        cu_reg_write, cu_mem_read, cu_mem_write, cu_mem_to_reg;
    wire        cu_alu_src, cu_branch, cu_jump, cu_jalr;
    wire [1:0]  cu_alu_src_a, cu_alu_op;
    wire [3:0]  cu_alu_ctrl;
    wire [2:0]  cu_imm_type;
    wire        cu_uses_rs1, cu_uses_rs2, cu_illegal;
    wire        id_uses_rs1, id_uses_rs2;

    // ID/EX pipeline register
    reg         id_ex_valid;
    reg  [31:0] id_ex_pc;
    reg  [31:0] id_ex_instr;
    reg  [31:0] id_ex_rs1_data;
    reg  [31:0] id_ex_rs2_data;
    reg  [31:0] id_ex_imm;
    reg  [4:0]  id_ex_rs1;
    reg  [4:0]  id_ex_rs2;
    reg  [4:0]  id_ex_rd;
    reg  [2:0]  id_ex_funct3;
    reg         id_ex_reg_write;
    reg         id_ex_mem_read;
    reg         id_ex_mem_write;
    reg         id_ex_mem_to_reg;
    reg         id_ex_alu_src;
    reg  [1:0]  id_ex_alu_src_a;
    reg         id_ex_branch;
    reg         id_ex_jump;
    reg         id_ex_jalr;
    reg  [3:0]  id_ex_alu_ctrl;

    // EX
    wire [1:0]  fwd_a, fwd_b;
    reg  [31:0] ex_rs1_val;           // forwarded rs1
    reg  [31:0] ex_rs2_val;           // forwarded rs2
    reg  [31:0] ex_alu_a;
    wire [31:0] ex_alu_b;
    wire [31:0] ex_alu_result;
    wire        ex_alu_zero;
    reg         ex_branch_cond;
    wire        ex_branch_taken;
    wire        ex_redirect;
    wire [31:0] ex_pc_plus4;
    wire [31:0] ex_pc_imm;
    wire [31:0] ex_target;
    wire [31:0] ex_result;

    // EX/MEM pipeline register
    reg         ex_mem_valid;
    reg  [31:0] ex_mem_pc;
    reg  [31:0] ex_mem_instr;
    reg  [31:0] ex_mem_result;        // ALU result / PC+4 / memory address
    reg  [31:0] ex_mem_rs2_data;      // store data
    reg  [4:0]  ex_mem_rd;
    reg  [2:0]  ex_mem_funct3;
    reg         ex_mem_reg_write;
    reg         ex_mem_mem_read;
    reg         ex_mem_mem_write;
    reg         ex_mem_mem_to_reg;

    // MEM
    reg  [31:0] mem_wdata;
    reg  [3:0]  mem_wstrb;
    wire        mem_req;

    // MEM/WB pipeline register
    reg         mem_wb_valid;
    reg  [31:0] mem_wb_pc;
    reg  [31:0] mem_wb_instr;
    reg  [31:0] mem_wb_result;
    reg  [31:0] mem_wb_rdata;         // captured read data (DMEM_SYNC_READ = 0)
    reg  [1:0]  mem_wb_addr_lo;
    reg  [4:0]  mem_wb_rd;
    reg  [2:0]  mem_wb_funct3;
    reg         mem_wb_reg_write;
    reg         mem_wb_mem_to_reg;

    // WB
    wire [31:0] wb_raw_rdata;
    reg  [31:0] wb_load_data;
    wire [31:0] wb_data;
    wire        wb_reg_write;

    //==========================================================================
    // IF : Instruction Fetch
    //==========================================================================
    assign fetch_wait = (IMEM_SYNC_READ != 0) ? fetch_wait_q : 1'b0;
    assign pc_plus4   = pc + 32'd4;
    assign pc_next    = redirect ? ex_target : pc_plus4;
    assign pc_advance = pc_en & ~fetch_wait;
    assign pc_fetch   = pc_advance ? pc_next : pc;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pc           <= RESET_VECTOR;
            fetch_wait_q <= 1'b1;
        end else begin
            pc           <= pc_fetch;
            fetch_wait_q <= 1'b0;
        end
    end

    // Sync ROM: present next PC so that imem_rdata(t) = MEM[pc(t)]
    assign imem_addr = (IMEM_SYNC_READ != 0) ? pc_fetch : pc;

    //==========================================================================
    // IF/ID pipeline register
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            if_id_valid <= 1'b0;
            if_id_pc    <= 32'h0000_0000;
            if_id_instr <= `INSTR_NOP;
        end else if (if_id_flush || (if_id_en && fetch_wait)) begin
            if_id_valid <= 1'b0;
            if_id_pc    <= 32'h0000_0000;
            if_id_instr <= `INSTR_NOP;
        end else if (if_id_en) begin
            if_id_valid <= 1'b1;
            if_id_pc    <= pc;
            if_id_instr <= imem_rdata;
        end
    end

    //==========================================================================
    // ID : Instruction Decode / Register Read
    //==========================================================================
    assign id_rs1    = if_id_instr[19:15];
    assign id_rs2    = if_id_instr[24:20];
    assign id_rd     = if_id_instr[11:7];
    assign id_funct3 = if_id_instr[14:12];

    control_unit u_control (
        .instr      (if_id_instr),
        .reg_write  (cu_reg_write),
        .mem_read   (cu_mem_read),
        .mem_write  (cu_mem_write),
        .mem_to_reg (cu_mem_to_reg),
        .alu_src    (cu_alu_src),
        .alu_src_a  (cu_alu_src_a),
        .branch     (cu_branch),
        .jump       (cu_jump),
        .jalr       (cu_jalr),
        .alu_op     (cu_alu_op),
        .alu_ctrl   (cu_alu_ctrl),
        .imm_type   (cu_imm_type),
        .uses_rs1   (cu_uses_rs1),
        .uses_rs2   (cu_uses_rs2),
        .illegal    (cu_illegal)
    );

    imm_gen u_imm_gen (
        .instr    (if_id_instr),
        .imm_type (cu_imm_type),
        .imm      (id_imm)
    );

    regfile u_regfile (
        .clk      (clk),
        .rst_n    (rst_n),
        .rs1_addr (id_rs1),
        .rs1_data (id_rs1_data),
        .rs2_addr (id_rs2),
        .rs2_data (id_rs2_data),
        .we       (wb_reg_write),
        .rd_addr  (mem_wb_rd),
        .rd_data  (wb_data)
    );

    assign id_uses_rs1 = if_id_valid & cu_uses_rs1;
    assign id_uses_rs2 = if_id_valid & cu_uses_rs2;

    //==========================================================================
    // Hazard detection unit
    //==========================================================================
    hazard_unit u_hazard (
        .id_rs1         (id_rs1),
        .id_rs2         (id_rs2),
        .id_uses_rs1    (id_uses_rs1),
        .id_uses_rs2    (id_uses_rs2),
        .ex_mem_read    (id_ex_mem_read),
        .ex_rd          (id_ex_rd),
        .ex_redirect    (ex_redirect),
        .mem_req        (mem_req),
        .dmem_ready     (dmem_ready),
        .pc_en          (pc_en),
        .if_id_en       (if_id_en),
        .if_id_flush    (if_id_flush),
        .id_ex_en       (id_ex_en),
        .id_ex_flush    (id_ex_flush),
        .ex_mem_en      (ex_mem_en),
        .mem_wb_flush   (mem_wb_flush),
        .redirect       (redirect),
        .load_use_stall (load_use_stall),
        .mem_stall      (mem_stall)
    );

    //==========================================================================
    // ID/EX pipeline register
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            id_ex_valid      <= 1'b0;
            id_ex_pc         <= 32'h0000_0000;
            id_ex_instr      <= `INSTR_NOP;
            id_ex_rs1_data   <= 32'h0000_0000;
            id_ex_rs2_data   <= 32'h0000_0000;
            id_ex_imm        <= 32'h0000_0000;
            id_ex_rs1        <= 5'd0;
            id_ex_rs2        <= 5'd0;
            id_ex_rd         <= 5'd0;
            id_ex_funct3     <= 3'd0;
            id_ex_reg_write  <= 1'b0;
            id_ex_mem_read   <= 1'b0;
            id_ex_mem_write  <= 1'b0;
            id_ex_mem_to_reg <= 1'b0;
            id_ex_alu_src    <= 1'b0;
            id_ex_alu_src_a  <= `ASRC_RS1;
            id_ex_branch     <= 1'b0;
            id_ex_jump       <= 1'b0;
            id_ex_jalr       <= 1'b0;
            id_ex_alu_ctrl   <= `ALU_ADD;
        end else if (id_ex_flush) begin
            // Bubble: kill every side effect
            id_ex_valid      <= 1'b0;
            id_ex_instr      <= `INSTR_NOP;
            id_ex_rs1        <= 5'd0;
            id_ex_rs2        <= 5'd0;
            id_ex_rd         <= 5'd0;
            id_ex_reg_write  <= 1'b0;
            id_ex_mem_read   <= 1'b0;
            id_ex_mem_write  <= 1'b0;
            id_ex_mem_to_reg <= 1'b0;
            id_ex_branch     <= 1'b0;
            id_ex_jump       <= 1'b0;
            id_ex_jalr       <= 1'b0;
        end else if (id_ex_en) begin
            id_ex_valid      <= if_id_valid;
            id_ex_pc         <= if_id_pc;
            id_ex_instr      <= if_id_instr;
            id_ex_rs1_data   <= id_rs1_data;
            id_ex_rs2_data   <= id_rs2_data;
            id_ex_imm        <= id_imm;
            id_ex_rs1        <= id_rs1;
            id_ex_rs2        <= id_rs2;
            id_ex_rd         <= id_rd;
            id_ex_funct3     <= id_funct3;
            id_ex_reg_write  <= if_id_valid & cu_reg_write;
            id_ex_mem_read   <= if_id_valid & cu_mem_read;
            id_ex_mem_write  <= if_id_valid & cu_mem_write;
            id_ex_mem_to_reg <= if_id_valid & cu_mem_to_reg;
            id_ex_alu_src    <= cu_alu_src;
            id_ex_alu_src_a  <= cu_alu_src_a;
            id_ex_branch     <= if_id_valid & cu_branch;
            id_ex_jump       <= if_id_valid & cu_jump;
            id_ex_jalr       <= if_id_valid & cu_jalr;
            id_ex_alu_ctrl   <= cu_alu_ctrl;
        end else begin
            // Held by a memory stall: refresh operands with the forwarded
            // values, because the MEM/WB producer retires during the stall
            // and would otherwise no longer be visible to this instruction.
            id_ex_rs1_data   <= ex_rs1_val;
            id_ex_rs2_data   <= ex_rs2_val;
        end
    end

    //==========================================================================
    // EX : Execute
    //==========================================================================
    forwarding_unit u_forward (
        .ex_rs1        (id_ex_rs1),
        .ex_rs2        (id_ex_rs2),
        .mem_reg_write (ex_mem_reg_write),
        .mem_rd        (ex_mem_rd),
        .wb_reg_write  (mem_wb_reg_write),
        .wb_rd         (mem_wb_rd),
        .fwd_a         (fwd_a),
        .fwd_b         (fwd_b)
    );

    // Forwarding muxes
    always @(*) begin
        case (fwd_a)
            `FWD_MEM: ex_rs1_val = ex_mem_result;
            `FWD_WB : ex_rs1_val = wb_data;
            default : ex_rs1_val = id_ex_rs1_data;
        endcase
        case (fwd_b)
            `FWD_MEM: ex_rs2_val = ex_mem_result;
            `FWD_WB : ex_rs2_val = wb_data;
            default : ex_rs2_val = id_ex_rs2_data;
        endcase
    end

    // ALU operand selection
    always @(*) begin
        case (id_ex_alu_src_a)
            `ASRC_PC  : ex_alu_a = id_ex_pc;
            `ASRC_ZERO: ex_alu_a = 32'h0000_0000;
            default   : ex_alu_a = ex_rs1_val;
        endcase
    end
    assign ex_alu_b = id_ex_alu_src ? id_ex_imm : ex_rs2_val;

    alu u_alu (
        .a        (ex_alu_a),
        .b        (ex_alu_b),
        .alu_ctrl (id_ex_alu_ctrl),
        .result   (ex_alu_result),
        .zero     (ex_alu_zero)
    );

    // Branch comparator (uses forwarded operands)
    always @(*) begin
        case (id_ex_funct3)
            `F3_BEQ : ex_branch_cond = (ex_rs1_val == ex_rs2_val);
            `F3_BNE : ex_branch_cond = (ex_rs1_val != ex_rs2_val);
            `F3_BLT : ex_branch_cond = ($signed(ex_rs1_val) <  $signed(ex_rs2_val));
            `F3_BGE : ex_branch_cond = ($signed(ex_rs1_val) >= $signed(ex_rs2_val));
            `F3_BLTU: ex_branch_cond = (ex_rs1_val <  ex_rs2_val);
            `F3_BGEU: ex_branch_cond = (ex_rs1_val >= ex_rs2_val);
            default : ex_branch_cond = 1'b0;
        endcase
    end

    assign ex_branch_taken = id_ex_branch & ex_branch_cond;
    assign ex_redirect     = ex_branch_taken | id_ex_jump;

    // Target / link address
    assign ex_pc_plus4 = id_ex_pc + 32'd4;
    assign ex_pc_imm   = id_ex_pc + id_ex_imm;                     // BRANCH / JAL
    assign ex_target   = id_ex_jalr ? {ex_alu_result[31:1], 1'b0}  // JALR
                                    : ex_pc_imm;

    // Value carried to MEM (forwardable): link address for jumps
    assign ex_result = id_ex_jump ? ex_pc_plus4 : ex_alu_result;

    //==========================================================================
    // EX/MEM pipeline register
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ex_mem_valid      <= 1'b0;
            ex_mem_pc         <= 32'h0000_0000;
            ex_mem_instr      <= `INSTR_NOP;
            ex_mem_result     <= 32'h0000_0000;
            ex_mem_rs2_data   <= 32'h0000_0000;
            ex_mem_rd         <= 5'd0;
            ex_mem_funct3     <= 3'd0;
            ex_mem_reg_write  <= 1'b0;
            ex_mem_mem_read   <= 1'b0;
            ex_mem_mem_write  <= 1'b0;
            ex_mem_mem_to_reg <= 1'b0;
        end else if (ex_mem_en) begin
            ex_mem_valid      <= id_ex_valid;
            ex_mem_pc         <= id_ex_pc;
            ex_mem_instr      <= id_ex_instr;
            ex_mem_result     <= ex_result;
            ex_mem_rs2_data   <= ex_rs2_val;
            ex_mem_rd         <= id_ex_rd;
            ex_mem_funct3     <= id_ex_funct3;
            ex_mem_reg_write  <= id_ex_reg_write;
            ex_mem_mem_read   <= id_ex_mem_read;
            ex_mem_mem_write  <= id_ex_mem_write;
            ex_mem_mem_to_reg <= id_ex_mem_to_reg;
        end
    end

    //==========================================================================
    // MEM : Data memory / MMIO access
    //==========================================================================
    // Store lane alignment and byte strobes
    always @(*) begin
        mem_wdata = ex_mem_rs2_data;
        mem_wstrb = 4'b0000;
        case (ex_mem_funct3[1:0])
            2'b00: begin                                   // SB
                mem_wdata = {4{ex_mem_rs2_data[7:0]}};
                mem_wstrb = 4'b0001 << ex_mem_result[1:0];
            end
            2'b01: begin                                   // SH
                mem_wdata = {2{ex_mem_rs2_data[15:0]}};
                mem_wstrb = ex_mem_result[1] ? 4'b1100 : 4'b0011;
            end
            default: begin                                 // SW
                mem_wdata = ex_mem_rs2_data;
                mem_wstrb = 4'b1111;
            end
        endcase
        if (!ex_mem_mem_write)
            mem_wstrb = 4'b0000;
    end

    assign dmem_addr  = ex_mem_result;
    assign dmem_wdata = mem_wdata;
    assign dmem_wstrb = mem_wstrb;
    assign dmem_we    = ex_mem_mem_write;
    assign dmem_re    = ex_mem_mem_read;
    assign mem_req    = ex_mem_mem_read | ex_mem_mem_write;

    //==========================================================================
    // MEM/WB pipeline register
    //==========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mem_wb_valid      <= 1'b0;
            mem_wb_pc         <= 32'h0000_0000;
            mem_wb_instr      <= `INSTR_NOP;
            mem_wb_result     <= 32'h0000_0000;
            mem_wb_rdata      <= 32'h0000_0000;
            mem_wb_addr_lo    <= 2'b00;
            mem_wb_rd         <= 5'd0;
            mem_wb_funct3     <= 3'd0;
            mem_wb_reg_write  <= 1'b0;
            mem_wb_mem_to_reg <= 1'b0;
        end else if (mem_wb_flush) begin
            mem_wb_valid      <= 1'b0;
            mem_wb_instr      <= `INSTR_NOP;
            mem_wb_rd         <= 5'd0;
            mem_wb_reg_write  <= 1'b0;
            mem_wb_mem_to_reg <= 1'b0;
        end else begin
            mem_wb_valid      <= ex_mem_valid;
            mem_wb_pc         <= ex_mem_pc;
            mem_wb_instr      <= ex_mem_instr;
            mem_wb_result     <= ex_mem_result;
            mem_wb_rdata      <= dmem_rdata;
            mem_wb_addr_lo    <= ex_mem_result[1:0];
            mem_wb_rd         <= ex_mem_rd;
            mem_wb_funct3     <= ex_mem_funct3;
            mem_wb_reg_write  <= ex_mem_reg_write;
            mem_wb_mem_to_reg <= ex_mem_mem_to_reg;
        end
    end

    //==========================================================================
    // WB : Write Back
    //==========================================================================
    assign wb_raw_rdata = (DMEM_SYNC_READ != 0) ? dmem_rdata : mem_wb_rdata;

    // Load byte/halfword selection and sign/zero extension
    always @(*) begin
        case (mem_wb_funct3)
            `F3_LB : case (mem_wb_addr_lo)
                         2'b00:   wb_load_data = {{24{wb_raw_rdata[7]}},  wb_raw_rdata[7:0]};
                         2'b01:   wb_load_data = {{24{wb_raw_rdata[15]}}, wb_raw_rdata[15:8]};
                         2'b10:   wb_load_data = {{24{wb_raw_rdata[23]}}, wb_raw_rdata[23:16]};
                         default: wb_load_data = {{24{wb_raw_rdata[31]}}, wb_raw_rdata[31:24]};
                     endcase
            `F3_LBU: case (mem_wb_addr_lo)
                         2'b00:   wb_load_data = {24'h000000, wb_raw_rdata[7:0]};
                         2'b01:   wb_load_data = {24'h000000, wb_raw_rdata[15:8]};
                         2'b10:   wb_load_data = {24'h000000, wb_raw_rdata[23:16]};
                         default: wb_load_data = {24'h000000, wb_raw_rdata[31:24]};
                     endcase
            `F3_LH : wb_load_data = mem_wb_addr_lo[1] ?
                                    {{16{wb_raw_rdata[31]}}, wb_raw_rdata[31:16]} :
                                    {{16{wb_raw_rdata[15]}}, wb_raw_rdata[15:0]};
            `F3_LHU: wb_load_data = mem_wb_addr_lo[1] ?
                                    {16'h0000, wb_raw_rdata[31:16]} :
                                    {16'h0000, wb_raw_rdata[15:0]};
            default: wb_load_data = wb_raw_rdata;                       // LW
        endcase
    end

    assign wb_data      = mem_wb_mem_to_reg ? wb_load_data : mem_wb_result;
    assign wb_reg_write = mem_wb_reg_write;

endmodule

`default_nettype wire
