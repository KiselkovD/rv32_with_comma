//==============================================================================
// Module     : riscv_fetch
// 
// Brief     : RISC-V Instruction Fetch Unit (IFU) with Branch Buffer
// 
// Description: High-performance fetch unit managing I-cache requests, branch 
//              resolution, and instruction delivery to decode with full stall
//              handling and skid buffering. Supports MMU page faults and 
//              speculative execution.
//
// Features:
//  • Branch buffering (hide 1-cycle branch latency)
//  • Skid buffer (1 instruction deep anti-stall)
//  • 32-byte aligned PC (RISC-V instruction alignment)
//  • Full stall/backpressure handling
//  • MMU page fault propagation (SUPPORT_MMU parameter)
//  • Dual fault types (fetch_error + page_fault)
//
// PC Flow:
//  reset → 0x0
//  branch → branch_pc  
//  seq    → PC+4 (32-byte aligned)
//
//==============================================================================

module riscv_fetch #(
    //==============================================================================
    // Configuration
    //==============================================================================
    parameter SUPPORT_MMU = 1  //!< Enable MMU page fault handling
)(
    //==============================================================================
    // Clock & Reset
    //==============================================================================
    input           clk_i,          //!< System clock
    input           rst_i,          //!< Synchronous reset
    
    //==============================================================================
    // Downstream Backpressure (Decode)
    //==============================================================================
    input           fetch_accept_i, //!< Decode accepts instruction
    
    //==============================================================================
    // I-cache Interface
    //==============================================================================
    input           icache_accept_i,    //!< I-cache accepts request
    input           icache_valid_i,     //!< I-cache instruction valid
    input           icache_error_i,     //!< I-cache bus error
    input  [ 31:0]  icache_inst_i,      //!< Fetched instruction
    input           icache_page_fault_i,//!< MMU page fault
    input           fetch_invalidate_i, //!< External pipeline flush
    
    //==============================================================================
    // Branch Interface (from EXEC)
    //==============================================================================
    input           branch_request_i,   //!< Branch resolved
    input  [ 31:0]  branch_pc_i,       //!< Branch target PC
    input  [  1:0]  branch_priv_i,     //!< Branch privilege level
    
    //==============================================================================
    // Decode Interface (Output)
    //==============================================================================
    output          fetch_valid_o,      //!< Instruction valid
    output [ 31:0]  fetch_instr_o,     //!< Instruction word
    output [ 31:0]  fetch_pc_o,        //!< Instruction PC (32-byte aligned)
    output          fetch_fault_fetch_o,//!< Fetch bus error
    output          fetch_fault_page_o,//!< Page fault
    
    //==============================================================================
    // I-cache Request/Control
    //==============================================================================
    output          icache_rd_o,        //!< I-cache read request
    output          icache_flush_o,     //!< I-cache flush
    output          icache_invalidate_o,//!< I-cache invalidate
    output [ 31:0]  icache_pc_o,       //!< I-cache fetch PC (32-byte aligned)
    output [  1:0]  icache_priv_o,     //!< I-cache privilege level
    
    //==============================================================================
    // Decode Control
    //==============================================================================
    output          squash_decode_o     //!< Squash decode pipeline
);

//==============================================================================
// Includes
//==============================================================================
`include "riscv_defs.v"

//==============================================================================
// Internal State
//==============================================================================
//! Core pipeline control
reg         active_q;           //!< Fetch active (post-reset/branch)
reg         stall_q;            //!< Stall state (backpressure)

wire        icache_busy_w;      //!< I-cache pending request
wire        stall_w;            //!< Any stall condition

//==============================================================================
// Branch Buffer (1-deep)
//==============================================================================
//! Buffer resolved branch to hide 1-cycle latency from EXEC→FETCH
reg         branch_q;           reg [31:0] branch_pc_q;     reg [1:0]  branch_priv_q;

always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        branch_q      <= 1'b0;
        branch_pc_q   <= 32'b0;
        branch_priv_q <= `PRIV_MACHINE;
    end
    else if (branch_request_i) begin          // Load new branch
        branch_q      <= 1'b1;
        branch_pc_q   <= branch_pc_i;
        branch_priv_q <= branch_priv_i;
    end
    else if (icache_rd_o && icache_accept_i) begin // Request consumed
        branch_q      <= 1'b0;
        branch_pc_q   <= 32'b0;
    end
end

//! Branch signals (buffered)
wire        branch_w       = branch_q;
wire [31:0] branch_pc_w    = branch_pc_q;
wire [1:0]  branch_priv_w  = branch_priv_q;

//! Squash decode on branch (speculative flush)
assign squash_decode_o     = branch_request_i;

//==============================================================================
// Pipeline Activity Control
//==============================================================================
//! Activate after first branch/reset, remain active until stall
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        active_q <= 1'b0;
    else if (branch_w && ~stall_w)
        active_q <= 1'b1;
end

//==============================================================================
// Stall Detection
//==============================================================================
//! Stall on backpressure OR icache busy
assign stall_w = !fetch_accept_i || icache_busy_w || !icache_accept_i;

//! Stall pipeline register
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        stall_q <= 1'b0;
    else
        stall_q <= stall_w;
end

//==============================================================================
// I-cache Request Tracking
//==============================================================================
//! Track outstanding fetch/invalidate requests
reg icache_fetch_q;        reg icache_invalidate_q;

always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        icache_fetch_q <= 1'b0;
    else if (icache_rd_o && icache_accept_i)   // Request accepted
        icache_fetch_q <= 1'b1;
    else if (icache_valid_i)                   // Response received
        icache_fetch_q <= 1'b0;
end

always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        icache_invalidate_q <= 1'b0;
    else if (icache_invalidate_o && !icache_accept_i)
        icache_invalidate_q <= 1'b1;
    else
        icache_invalidate_q <= 1'b0;
end

//==============================================================================
// Program Counter Generation (F→D stages)
//==============================================================================
//! pc_f_q: Fetch stage PC (input to I-cache)
reg [31:0] pc_f_q;  
reg [1:0]  priv_f_q; 
reg        branch_d_q;

// pc_f generation (branch or sequential)
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        pc_f_q <= 32'b0;
    // Branch target (direct from EXEC)
    else if (branch_w && ~stall_w)
        pc_f_q <= branch_pc_w;
    // Sequential PC+4 (32-byte aligned)
    else if (!stall_w)
        pc_f_q <= {icache_pc_w[31:2], 2'b0} + 32'd4;
end

// Privilege tracking
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        priv_f_q <= `PRIV_MACHINE;
    else if (branch_w && ~stall_w)
        priv_f_q <= branch_priv_w;
end

// Branch-in-flight tracking (D-stage)
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        branch_d_q <= 1'b0;
    else if (branch_w && ~stall_w)     // Branch starts
        branch_d_q <= 1'b1;
    else if (!stall_w)                 // Sequential fetch
        branch_d_q <= 1'b0;
end

//! PC outputs (32-byte aligned)
wire [31:0] icache_pc_w    = pc_f_q;
wire [1:0]  icache_priv_w  = priv_f_q;
wire        fetch_resp_drop_w;

//! Track last issued request PC
reg [31:0] pc_d_q;
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        pc_d_q <= 32'b0;
    else if (icache_rd_o && icache_accept_i)
        pc_d_q <= icache_pc_w;
end

// Drop response if branch arrives (speculative squash)
assign fetch_resp_drop_w = branch_w | branch_d_q;

//==============================================================================
// I-cache Request Generation
//==============================================================================
//! Request when active + downstream ready + not busy
assign icache_rd_o = active_q & fetch_accept_i & ~icache_busy_w;

//! 32-byte aligned PC (RISC-V cache line requirement)
assign icache_pc_o    = {icache_pc_w[31:2], 2'b0};
assign icache_priv_o  = icache_priv_w;

//! Cache maintenance
assign icache_flush_o     = fetch_invalidate_i | icache_invalidate_q;
assign icache_invalidate_o= 1'b0;  // Not implemented

//! I-cache busy detection
assign icache_busy_w = icache_fetch_q && !icache_valid_i;

//==============================================================================
// Skid Buffer (1-deep anti-stall)
//==============================================================================
//! Buffer instruction when decode stalls (prevent I-cache re-fetch)
reg [65:0] skid_buffer_q;   //!< {page_fault, fetch_error, pc[31:0], instr[31:0]}
reg        skid_valid_q;

always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        skid_buffer_q <= 66'b0;
        skid_valid_q  <= 1'b0;
    end
    // Backpressure: hold valid instruction in skid buffer
    else if (fetch_valid_o && !fetch_accept_i) begin
        skid_valid_q  <= 1'b1;
        skid_buffer_q <= {fetch_fault_page_o, fetch_fault_fetch_o, fetch_pc_o, fetch_instr_o};
    end
    else begin
        skid_valid_q  <= 1'b0;
        skid_buffer_q <= 66'b0;
    end
end

//==============================================================================
// Output Muxing (Skid buffer priority)
//==============================================================================
//! Valid when I-cache OR skid buffer ready (drop on branch)
assign fetch_valid_o = (icache_valid_i | skid_valid_q) & ~fetch_resp_drop_w;

//! PC mux (skid buffer → current PC)
assign fetch_pc_o = skid_valid_q ? skid_buffer_q[63:32] : {pc_d_q[31:2], 2'b0};

//! Instruction mux
assign fetch_instr_o = skid_valid_q ? skid_buffer_q[31:0] : icache_inst_i;

//! Fault propagation (skid buffer priority)
assign fetch_fault_fetch_o = skid_valid_q ? skid_buffer_q[64] : icache_error_i;
assign fetch_fault_page_o  = skid_valid_q ? skid_buffer_q[65] : icache_page_fault_i;

//==============================================================================
// Fetch State Machine Summary
//==============================================================================
// PC Flow:
// ┌──────────────┬─────────────────┬─────────────────┐
// │ Condition    │ Next PC         │ Source          │
// ├──────────────┼─────────────────┼─────────────────┤
// │ Reset        │ 0x00000000      │ Fixed           │
// │ Branch       │ branch_pc       │ EXEC resolution │
// │ Sequential   │ PC+4 (aligned)  │ I-cache PC      │
// └──────────────┴─────────────────┴─────────────────┘
//
// Stall Conditions:
// ├─ decode stall (!fetch_accept_i)
// ├─ icache busy (outstanding fetch)
// └─ icache reject (!icache_accept_i)
//
// Latency: 2 cycles typical (I-cache + skid buffer)
//==============================================================================

endmodule // riscv_fetch
