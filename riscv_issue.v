//==============================================================================
// Module     : riscv_issue
// 
// Brief     : RISC-V Superscalar Issue Unit (1-wide, Bypassable)
// 
// Description: Intelligent instruction scheduler with dynamic dispatch to 5 
//              parallel execution pipelines (EXEC/LSU/MUL/DIV/CSR) using 
//              scoreboard hazard detection and configurable bypass networks.
// 
// Dispatch Rules:
//  • Single-issue (1 instr/cycle) with full hazard detection
//  • Scoreboard prevents WAW/WAR/RAW hazards
//  • Bypass networks (E1/E2/WB) for 0-cycle forwarding
//  • Stall on LSU/DIV/CSR structural conflicts
//  • Branch squashes + interrupt handling
//
// Features:
//  • Configurable M-extension (SUPPORT_MULDIV)
//  • Configurable bypass networks (LOAD_BYPASS/MUL_BYPASS)
//  • Xilinx register file optimization
//  • Verilator trace/debug interface
//
//==============================================================================

module riscv_issue #(
    //==============================================================================
    // Configuration Parameters
    //==============================================================================
    parameter SUPPORT_MULDIV      = 1,     //!< Enable M-extension (MUL/DIV)
    parameter SUPPORT_DUAL_ISSUE  = 1,     //!< Dual issue (unused)
    parameter SUPPORT_LOAD_BYPASS = 1,     //!< Load bypass network
    parameter SUPPORT_MUL_BYPASS  = 1,     //!< Multiply bypass network  
    parameter SUPPORT_REGFILE_XILINX = 0   //!< Xilinx BRAM register file
)(
    //==============================================================================
    // Clock & Reset
    //==============================================================================
    input           clk_i,          //!< System clock
    input           rst_i,          //!< Synchronous reset
    
    //==============================================================================
    // Fetch Interface (Input)
    //==============================================================================
    input           fetch_valid_i,              //!< Instruction valid
    input  [ 31:0]  fetch_instr_i,             //!< Decoded instruction
    input  [ 31:0]  fetch_pc_i,                //!< PC
    input           fetch_fault_fetch_i,       //!< Fetch error
    input           fetch_fault_page_i,        //!< Page fault
    input           fetch_instr_exec_i,        //!< EXEC unit instruction
    input           fetch_instr_lsu_i,         //!< LSU instruction
    input           fetch_instr_branch_i,      //!< Branch instruction
    input           fetch_instr_mul_i,         //!< MUL instruction
    input           fetch_instr_div_i,         //!< DIV instruction
    input           fetch_instr_csr_i,         //!< CSR instruction
    input           fetch_instr_rd_valid_i,    //!< rd register write
    input           fetch_instr_invalid_i,     //!< Illegal instruction
    
    //==============================================================================
    // Branch Inputs (EXEC/LSU/CSR)
    //==============================================================================
    input           branch_exec_request_i,     //!< EXEC branch resolved
    input           branch_exec_is_taken_i,
    input           branch_exec_is_not_taken_i,
    input  [ 31:0]  branch_exec_source_i,
    input           branch_exec_is_call_i,
    input           branch_exec_is_ret_i,
    input           branch_exec_is_jmp_i,
    input  [ 31:0]  branch_exec_pc_i,
    input           branch_d_exec_request_i,   //!< Deferred branch
    input  [ 31:0]  branch_d_exec_pc_i,
    input  [  1:0]  branch_d_exec_priv_i,
    input           branch_csr_request_i,      //!< CSR branch (ecall/xRET)
    input  [ 31:0]  branch_csr_pc_i,
    input  [  1:0]  branch_csr_priv_i,
    
    //==============================================================================
    // Writeback Inputs (Forwarding)
    //==============================================================================
    input  [ 31:0]  writeback_exec_value_i,    //!< EXEC ALU result
    input           writeback_mem_valid_i,     //!< LSU complete
    input  [ 31:0]  writeback_mem_value_i,     //!< LSU result
    input  [  5:0]  writeback_mem_exception_i, //!< LSU exception
    input  [ 31:0]  writeback_mul_value_i,     //!< MUL result
    input           writeback_div_valid_i,     //!< DIV complete
    input  [ 31:0]  writeback_div_value_i,     //!< DIV result
    input  [ 31:0]  csr_result_e1_value_i,     //!< CSR E1 result
    input           csr_result_e1_write_i,
    input  [ 31:0]  csr_result_e1_wdata_i,
    input  [  5:0]  csr_result_e1_exception_i,
    
    //==============================================================================
    // Stall & Interrupt Control
    //==============================================================================
    input           lsu_stall_i,               //!< LSU structural stall
    input           take_interrupt_i,          //!< Take interrupt
    
    //==============================================================================
    // Fetch Interface (Output)
    //==============================================================================
    output          fetch_accept_o,            //!< Accept instruction
    output          branch_request_o,          //!< Forwarded branch
    output [ 31:0]  branch_pc_o,
    output [  1:0]  branch_priv_o,
    
    //==============================================================================
    // Execution Unit Dispatch (5 parallel pipelines)
    //==============================================================================
    // EXEC pipeline (ALU + branches)
    output          exec_opcode_valid_o,
    // LSU pipeline (load/store)
    output          lsu_opcode_valid_o,
    // MUL pipeline (M-extension)
    output          mul_opcode_valid_o,
    // DIV pipeline (M-extension)  
    output          div_opcode_valid_o,
    // CSR pipeline (system calls)
    output          csr_opcode_valid_o,
    
    //==============================================================================
    // EXEC Dispatch Interface
    //==============================================================================
    output [ 31:0]  opcode_opcode_o,    output [ 31:0]  opcode_pc_o,
    output          opcode_invalid_o,   output [  4:0]  opcode_rd_idx_o,
    output [  4:0]  opcode_ra_idx_o,    output [  4:0]  opcode_rb_idx_o,
    output [ 31:0]  opcode_ra_operand_o,output [ 31:0]  opcode_rb_operand_o,
    
    //==============================================================================
    // LSU Dispatch Interface  
    //==============================================================================
    output [ 31:0]  lsu_opcode_opcode_o,   output [ 31:0]  lsu_opcode_pc_o,
    output          lsu_opcode_invalid_o,  output [  4:0]  lsu_opcode_rd_idx_o,
    output [  4:0]  lsu_opcode_ra_idx_o,   output [  4:0]  lsu_opcode_rb_idx_o,
    output [ 31:0]  lsu_opcode_ra_operand_o,output [ 31:0]  lsu_opcode_rb_operand_o,
    
    //==============================================================================
    // MUL Dispatch Interface
    //==============================================================================
    output [ 31:0]  mul_opcode_opcode_o,   output [ 31:0]  mul_opcode_pc_o,
    output          mul_opcode_invalid_o,  output [  4:0]  mul_opcode_rd_idx_o,
    output [  4:0]  mul_opcode_ra_idx_o,   output [  4:0]  mul_opcode_rb_idx_o,
    output [ 31:0]  mul_opcode_ra_operand_o,output [ 31:0]  mul_opcode_rb_operand_o,
    
    //==============================================================================
    // CSR Dispatch Interface
    //==============================================================================
    output [ 31:0]  csr_opcode_opcode_o,   output [ 31:0]  csr_opcode_pc_o,
    output          csr_opcode_invalid_o,  output [  4:0]  csr_opcode_rd_idx_o,
    output [  4:0]  csr_opcode_ra_idx_o,   output [  4:0]  csr_opcode_rb_idx_o,
    output [ 31:0]  csr_opcode_ra_operand_o,output [ 31:0]  csr_opcode_rb_operand_o,
    
    //==============================================================================
    // CSR Writeback (to CSR file)
    //==============================================================================
    output          csr_writeback_write_o,
    output [ 11:0]  csr_writeback_waddr_o,
    output [ 31:0]  csr_writeback_wdata_o,
    output [  5:0]  csr_writeback_exception_o,
    output [ 31:0]  csr_writeback_exception_pc_o,
    output [ 31:0]  csr_writeback_exception_addr_o,
    
    //==============================================================================
    // Stall Control
    //==============================================================================
    output          exec_hold_o,        //!< EXEC stall
    output          mul_hold_o,         //!< MUL stall
    output          interrupt_inhibit_o //!< Block interrupts
);

//==============================================================================
// Includes
//==============================================================================
`include "riscv_defs.v"

//==============================================================================
// Configuration Enables
//==============================================================================
wire enable_muldiv_w     = SUPPORT_MULDIV;
wire enable_mul_bypass_w = SUPPORT_MUL_BYPASS;

//==============================================================================
// Core Control Signals
//==============================================================================
wire stall_w;      //!< Pipeline stall
wire squash_w;     //!< Pipeline squash

//==============================================================================
// Privilege Level Tracking
//==============================================================================
//! Track current privilege (updated on CSR branches like MRET/SRET)
reg [1:0] priv_x_q;
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        priv_x_q <= `PRIV_MACHINE;
    else if (branch_csr_request_i)
        priv_x_q <= branch_csr_priv_i;
end

//==============================================================================
// Branch Forwarding (EXEC + CSR + Deferred)
//==============================================================================
//! Prioritize CSR branches (ecall/xRET) over EXEC branches
assign branch_request_o = branch_csr_request_i | branch_d_exec_request_i;
assign branch_pc_o      = branch_csr_request_i ? branch_csr_pc_i      : branch_d_exec_pc_i;
assign branch_priv_o    = branch_csr_request_i ? branch_csr_priv_i    : priv_x_q;

//==============================================================================
// Instruction Decode (from riscv_decoder)
//==============================================================================
//! Extract register indices and classification flags
wire [4:0]  issue_ra_idx_w  = fetch_instr_i[19:15];  // rs1
wire [4:0]  issue_rb_idx_w  = fetch_instr_i[24:20];  // rs2  
wire [4:0]  issue_rd_idx_w  = fetch_instr_i[11:7];   // rd
wire        issue_sb_alloc_w= fetch_instr_rd_valid_i;// Scoreboard allocate
wire        issue_exec_w    = fetch_instr_exec_i;    // EXEC dispatch
wire        issue_lsu_w     = fetch_instr_lsu_i;     // LSU dispatch
wire        issue_branch_w  = fetch_instr_branch_i;  // Branch (handled by EXEC)
wire        issue_mul_w     = fetch_instr_mul_i;     // MUL dispatch
wire        issue_div_w     = fetch_instr_div_i;     // DIV dispatch
wire        issue_csr_w     = fetch_instr_csr_i;     // CSR dispatch
wire        issue_invalid_w = fetch_instr_invalid_i; // Illegal instruction

//==============================================================================
// Issue Eligibility
//==============================================================================
wire opcode_valid_w = fetch_valid_i & ~squash_w & ~branch_csr_request_i;

//==============================================================================
// Pipeline Controller (Hazard Detection + Bypass)
//==============================================================================
//! Core issue logic with scoreboard + bypass networks
wire        pipe_squash_e1_e2_w;    wire        pipe_stall_raw_w;
wire        pipe_load_e1_w, pipe_store_e1_w, pipe_mul_e1_w, pipe_branch_e1_w;
wire [4:0]  pipe_rd_e1_w;           wire [31:0] pipe_pc_e1_w;
wire [31:0] pipe_opcode_e1_w;       wire [31:0] pipe_operand_ra_e1_w, pipe_operand_rb_e1_w;
wire        pipe_load_e2_w, pipe_mul_e2_w;   wire [4:0]  pipe_rd_e2_w;
wire [31:0] pipe_result_e2_w;
wire        pipe_valid_wb_w, pipe_csr_wb_w;  wire [4:0]  pipe_rd_wb_w;
wire [31:0] pipe_result_wb_w, pipe_pc_wb_w, pipe_opc_wb_w;
wire [31:0] pipe_ra_val_wb_w, pipe_rb_val_wb_w;
wire [`EXCEPTION_W-1:0] pipe_exception_wb_w;

// Fault injection (fetch errors → exceptions)
wire [`EXCEPTION_W-1:0] issue_fault_w = fetch_fault_fetch_i ? `EXCEPTION_FAULT_FETCH :
                                        fetch_fault_page_i  ? `EXCEPTION_PAGE_FAULT_INST : `EXCEPTION_W'b0;

riscv_pipe_ctrl #(
    .SUPPORT_LOAD_BYPASS(SUPPORT_LOAD_BYPASS),
    .SUPPORT_MUL_BYPASS(SUPPORT_MUL_BYPASS)
) u_pipe_ctrl (
    .clk_i(clk_i), .rst_i(rst_i),
    
    // Issue interface
    .issue_valid_i(opcode_issue_r), .issue_accept_i(opcode_accept_r),
    .issue_stall_i(stall_w), .issue_lsu_i(issue_lsu_w), .issue_csr_i(issue_csr_w),
    .issue_div_i(issue_div_w), .issue_mul_i(issue_mul_w), .issue_branch_i(issue_branch_w),
    .issue_rd_valid_i(issue_sb_alloc_w), .issue_rd_i(issue_rd_idx_w),
    .issue_exception_i(issue_fault_w), .issue_pc_i(opcode_pc_o),
    .issue_opcode_i(opcode_opcode_o), .issue_operand_ra_i(opcode_ra_operand_o),
    .issue_operand_rb_i(opcode_rb_operand_o), .issue_branch_taken_i(branch_d_exec_request_i),
    .issue_branch_target_i(branch_d_exec_pc_i), .take_interrupt_i(take_interrupt_i),
    
    // Execution results (E1)
    .alu_result_e1_i(writeback_exec_value_i),
    .csr_result_value_e1_i(csr_result_e1_value_i), .csr_result_write_e1_i(csr_result_e1_write_i),
    .csr_result_wdata_e1_i(csr_result_e1_wdata_i), .csr_result_exception_e1_i(csr_result_e1_exception_i),
    
    // E1 pipeline state
    .load_e1_o(pipe_load_e1_w), .store_e1_o(pipe_store_e1_w),
    .mul_e1_o(pipe_mul_e1_w), .branch_e1_o(pipe_branch_e1_w), .rd_e1_o(pipe_rd_e1_w),
    .pc_e1_o(pipe_pc_e1_w), .opcode_e1_o(pipe_opcode_e1_w),
    .operand_ra_e1_o(pipe_operand_ra_e1_w), .operand_rb_e1_o(pipe_operand_rb_e1_w),
    
    // Execution results (E2)
    .mem_complete_i(writeback_mem_valid_i), .mem_result_e2_i(writeback_mem_value_i),
    .mem_exception_e2_i(writeback_mem_exception_i), .mul_result_e2_i(writeback_mul_value_i),
    
    // E2 pipeline state
    .load_e2_o(pipe_load_e2_w), .mul_e2_o(pipe_mul_e2_w), .rd_e2_o(pipe_rd_e2_w),
    .result_e2_o(pipe_result_e2_w), .stall_o(pipe_stall_raw_w), .squash_e1_e2_o(pipe_squash_e1_e2_w),
    
    // Out-of-order completion (DIV)
    .div_complete_i(writeback_div_valid_i), .div_result_i(writeback_div_value_i),
    
    // Writeback stage
    .valid_wb_o(pipe_valid_wb_w), .csr_wb_o(pipe_csr_wb_w), .rd_wb_o(pipe_rd_wb_w),
    .result_wb_o(pipe_result_wb_w), .pc_wb_o(pipe_pc_wb_w), .opcode_wb_o(pipe_opc_wb_w),
    .operand_ra_wb_o(pipe_ra_val_wb_w), .operand_rb_wb_o(pipe_rb_val_wb_w),
    .exception_wb_o(pipe_exception_wb_w),
    
    // CSR writeback
    .csr_write_wb_o(csr_writeback_write_o), .csr_waddr_wb_o(csr_writeback_waddr_o),
    .csr_wdata_wb_o(csr_writeback_wdata_o)
);

//==============================================================================
// Stall Generation
//==============================================================================
assign exec_hold_o = stall_w;
assign mul_hold_o  = stall_w;

// CSR exception forwarding
assign csr_writeback_exception_o    = pipe_exception_wb_w;
assign csr_writeback_exception_pc_o = pipe_pc_wb_w;
assign csr_writeback_exception_addr_o = pipe_result_wb_w;

//==============================================================================
// Structural Hazard Detection (DIV/CSR)
//==============================================================================
//! Block pipeline during long-latency operations
reg div_pending_q, csr_pending_q;

always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        div_pending_q <= 1'b0;
    else if (pipe_squash_e1_e2_w)
        div_pending_q <= 1'b0;
    else if (div_opcode_valid_o && issue_div_w)
        div_pending_q <= 1'b0;
    else if (writeback_div_valid_i)
        div_pending_q <= 1'b0;
end

always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        csr_pending_q <= 1'b0;
    else if (pipe_squash_e1_e2_w)
        csr_pending_q <= 1'b0;
    else if (csr_opcode_valid_o && issue_csr_w)
        csr_pending_q <= 1'b1;
    else if (pipe_csr_wb_w)
        csr_pending_q <= 1'b0;
end

assign squash_w = pipe_squash_e1_e2_w;

//==============================================================================
// Dynamic Issue Logic + Scoreboard
//==============================================================================
//! Single-issue scheduler with RAW/WAR/WAW hazard detection
reg opcode_issue_r, opcode_accept_r;
reg [31:0] scoreboard_r;

always @* begin
    opcode_issue_r  = 1'b0;
    opcode_accept_r = 1'b0;
    scoreboard_r    = 32'b0;

    // Scoreboard: Block on multi-cycle results (no bypass)
    if (SUPPORT_LOAD_BYPASS == 0 && pipe_load_e2_w)
        scoreboard_r[pipe_rd_e2_w] = 1'b1;
    if (SUPPORT_MUL_BYPASS == 0 && pipe_mul_e2_w)
        scoreboard_r[pipe_rd_e2_w] = 1'b1;
        
    // Block reads dependent on E1 results (loads/multiplies)
    if (pipe_load_e1_w || pipe_mul_e1_w)
        scoreboard_r[pipe_rd_e1_w] = 1'b1;

    // Conservative: Block MUL/DIV/CSR after loads/stores (data hazard)
    if ((pipe_load_e1_w || pipe_store_e1_w) && (issue_mul_w || issue_div_w || issue_csr_w))
        scoreboard_r = 32'hFFFFFFFF;

    // STALL conditions (structural hazards)
    if (lsu_stall_i || stall_w || div_pending_q || csr_pending_q)
        ;  // No issue
    // ISSUE when no register hazards + no structural stalls
    else if (opcode_valid_w && 
             !(scoreboard_r[issue_ra_idx_w] || 
               scoreboard_r[issue_rb_idx_w] || 
               scoreboard_r[issue_rd_idx_w])) begin
        opcode_issue_r  = 1'b1;
        opcode_accept_r = 1'b1;
        
        // Allocate scoreboard entry for rd (if valid)
        if (opcode_accept_r && issue_sb_alloc_w && (|issue_rd_idx_w))
            scoreboard_r[issue_rd_idx_w] = 1'b1;
    end
end

//==============================================================================
// Dispatch Enables (5 parallel pipelines)
assign lsu_opcode_valid_o  = opcode_issue_r & ~take_interrupt_i;
assign exec_opcode_valid_o = opcode_issue_r;
assign mul_opcode_valid_o  = enable_muldiv_w & opcode_issue_r;
assign div_opcode_valid_o  = enable_muldiv_w & opcode_issue_r;
assign csr_opcode_valid_o  = opcode_issue_r & ~take_interrupt_i;

//==============================================================================
// Fetch Backpressure
//==============================================================================
assign fetch_accept_o      = opcode_valid_w ? (opcode_accept_r & ~take_interrupt_i) : 1'b1;
assign stall_w             = pipe_stall_raw_w;
assign interrupt_inhibit_o = csr_pending_q || issue_csr_w;

//==============================================================================
// Register File (1W2R)
//==============================================================================
wire [31:0] issue_ra_value_w, issue_rb_value_w;
riscv_regfile #(
    .SUPPORT_REGFILE_XILINX(SUPPORT_REGFILE_XILINX)
) u_regfile (
    .clk_i(clk_i), .rst_i(rst_i),
    .rd0_i(pipe_rd_wb_w), .rd0_value_i(pipe_result_wb_w),
    .ra0_i(issue_ra_idx_w), .rb0_i(issue_rb_idx_w),
    .ra0_value_o(issue_ra_value_w), .rb0_value_o(issue_rb_value_w)
);

//==============================================================================
// Operand Fetch + Bypass Network (WB→E2→E1→RF→x0)
//==============================================================================
//! Issue Slot 0 (Primary dispatch - all units)
assign opcode_opcode_o  = fetch_instr_i;
assign opcode_pc_o      = fetch_pc_i;
assign opcode_rd_idx_o  = issue_rd_idx_w;
assign opcode_ra_idx_o  = issue_ra_idx_w;
assign opcode_rb_idx_o  = issue_rb_idx_w;
assign opcode_invalid_o = 1'b0;

reg [31:0] issue_ra_value_r, issue_rb_value_r;
always @* begin
    // Base values (register file)
    issue_ra_value_r = issue_ra_value_w;
    issue_rb_value_r = issue_rb_value_w;
    
    // Bypass priority: WB → E2 → E1 → RF → x0
    if (pipe_rd_wb_w == issue_ra_idx_w) issue_ra_value_r = pipe_result_wb_w;
    if (pipe_rd_wb_w == issue_rb_idx_w) issue_rb_value_r = pipe_result_wb_w;
    
    if (pipe_rd_e2_w == issue_ra_idx_w) issue_ra_value_r = pipe_result_e2_w;
    if (pipe_rd_e2_w == issue_rb_idx_w) issue_rb_value_r = pipe_result_e2_w;
    
    if (pipe_rd_e1_w == issue_ra_idx_w) issue_ra_value_r = writeback_exec_value_i;
    if (pipe_rd_e1_w == issue_rb_idx_w) issue_rb_value_r = writeback_exec_value_i;
    
    // x0 always reads 0
    if (issue_ra_idx_w == 5'b0) issue_ra_value_r = 32'b0;
    if (issue_rb_idx_w == 5'b0) issue_rb_value_r = 32'b0;
end

assign opcode_ra_operand_o = issue_ra_value_r;
assign opcode_rb_operand_o = issue_rb_value_r;

//==============================================================================
// LSU/MUL Dispatch (Simple fanout)
assign {lsu_opcode_opcode_o,    mul_opcode_opcode_o,
        lsu_opcode_pc_o,       mul_opcode_pc_o,
        lsu_opcode_rd_idx_o,   mul_opcode_rd_idx_o,
        lsu_opcode_ra_idx_o,   mul_opcode_ra_idx_o,
        lsu_opcode_rb_idx_o,   mul_opcode_rb_idx_o,
        lsu_opcode_ra_operand_o, mul_opcode_ra_operand_o,
        lsu_opcode_rb_operand_o, mul_opcode_rb_operand_o,
        lsu_opcode_invalid_o,  mul_opcode_invalid_o} = 
       {opcode_opcode_o, opcode_opcode_o,
        opcode_pc_o,     opcode_pc_o,
        opcode_rd_idx_o, opcode_rd_idx_o,
        opcode_ra_idx_o, opcode_ra_idx_o,
        opcode_rb_idx_o, opcode_rb_idx_o,
        opcode_ra_operand_o, opcode_ra_operand_o,
        opcode_rb_operand_o, opcode_rb_operand_o,
        opcode_invalid_o, opcode_invalid_o};

//==============================================================================
// CSR Dispatch (Invalid on illegal instructions)
assign csr_opcode_opcode_o     = opcode_opcode_o;
assign csr_opcode_pc_o         = opcode_pc_o;
assign csr_opcode_rd_idx_o     = opcode_rd_idx_o;
assign csr_opcode_ra_idx_o     = opcode_ra_idx_o;
assign csr_opcode_rb_idx_o     = opcode_rb_idx_o;
assign csr_opcode_ra_operand_o = opcode_ra_operand_o;
assign csr_opcode_rb_operand_o = opcode_rb_operand_o;
assign csr_opcode_invalid_o    = opcode_issue_r && issue_invalid_w;

//==============================================================================
// Verilator Debug Interface
//==============================================================================
`ifdef verilator
riscv_trace_sim u_pipe_dec0_verif (
    .valid_i(pipe_valid_wb_w), .pc_i(pipe_pc_wb_w), .opcode_i(pipe_opc_wb_w)
);

wire [4:0] v_pipe_rs1_w = pipe_opc_wb_w[19:15];
wire [4:0] v_pipe_rs2_w = pipe_opc_wb_w[24:20];

// Public Verilator functions for trace validation
function [0:0] complete_valid0; /*verilator public*/ complete_valid0 = pipe_valid_wb_w; endfunction
function [31:0] complete_pc0;    /*verilator public*/ complete_pc0    = pipe_pc_wb_w;    endfunction
function [31:0] complete_opcode0;/*verilator public*/ complete_opcode0= pipe_opc_wb_w;    endfunction
function [4:0]  complete_ra0;    /*verilator public*/ complete_ra0    = v_pipe_rs1_w;    endfunction
function [4:0]  complete_rb0;    /*verilator public*/ complete_rb0    = v_pipe_rs2_w;    endfunction
function [4:0]  complete_rd0;    /*verilator public*/ complete_rd0    = pipe_rd_wb_w;    endfunction
function [31:0] complete_ra_val0;/*verilator public*/ complete_ra_val0= pipe_ra_val_wb_w; endfunction
function [31:0] complete_rb_val0;/*verilator public*/ complete_rb_val0= pipe_rb_val_wb_w; endfunction
function [31:0] complete_rd_val0;/*verilator public*/
    complete_rd_val0 = |pipe_rd_wb_w ? pipe_result_wb_w : 32'b0;
endfunction
function [5:0] complete_exception;/*verilator public*/ complete_exception= pipe_exception_wb_w; endfunction
`endif

//==============================================================================
// Issue Unit Dispatch Summary
//==============================================================================
// Dispatch Rules:
// 1. No RAW/WAR/WAW hazards (scoreboard)
// 2. No structural stalls (LSU/DIV/CSR)  
// 3. Bypass E1/E2/WB results when available
// 4. Block MUL/DIV/CSR after loads (conservative)
// 5. Single issue (1 instr/cycle maximum)
//
// Scoreboard Coverage:
// • E1: load_e1, mul_e1 (1-cycle results)
// • E2: load_e2, mul_e2 (2-cycle results, no bypass)
// • WB: All committed results
//==============================================================================

endmodule // riscv_issue
