//==============================================================================
// Module     : riscv_pipe_ctrl
// 
// Brief     : RISC-V 5-stage Pipeline Controller w/ Bypass & Hazard Detection
// 
// Description: Core pipeline management unit orchestrating issue→E1→E2→WB 
//              progression for 7 instruction types (ALU/LSU/CSR/DIV/MUL/BR/INT).
//              Implements configurable bypass networks, precise exception 
//              squashes, stall detection (DIV/LSU), and full trace/debug 
//              infrastructure. Single-cycle dispatch with multi-cycle resolution.
//
// Pipeline Stages:
//  ISSUE → E1(ALU/CSR) → E2(LSU/MUL/DIV) → WB(commit)
//
// Features:
//  • 7 instruction classes (bit-packed PCINFO encoding)
//  • Configurable bypass (LOAD_BYPASS/MUL_BYPASS)
//  • Precise exception squashes (6 memory faults)
//  • DIV/LSU structural stalls
//  • Branch misalignment detection
//  • Verilator trace hooks
//==============================================================================

module riscv_pipe_ctrl #(
    //==============================================================================
    // Bypass Network Configuration
    //==============================================================================
    parameter SUPPORT_LOAD_BYPASS = 1,  //!< E2 load bypass to issue
    parameter SUPPORT_MUL_BYPASS  = 1   //!< E2 multiply bypass to issue
)(
    //==============================================================================
    // Clock & Reset
    //==============================================================================
    input           clk_i,          //!< System clock
    input           rst_i,          //!< Synchronous reset
    
    //==============================================================================
    // Issue Interface (Single-issue from riscv_issue)
    //==============================================================================
    input           issue_valid_i,                      //!< Instruction valid
    input           issue_accept_i,                     //!< Issue slot accept
    input           issue_stall_i,                      //!< Upstream stall
    input           issue_lsu_i,                        //!< LSU instruction
    input           issue_csr_i,                        //!< CSR instruction  
    input           issue_div_i,                        //!< DIV instruction
    input           issue_mul_i,                        //!< MUL instruction
    input           issue_branch_i,                     //!< Branch instruction
    input           issue_rd_valid_i,                   //!< rd register write
    input  [  4:0]  issue_rd_i,                        //!< rd register index
    input  [  5:0]  issue_exception_i,                 //!< Frontend exception
    input           take_interrupt_i,                   //!< IRQ pending
    input           issue_branch_taken_i,               //!< Branch resolved
    input  [ 31:0]  issue_branch_target_i,             //!< Branch target
    input  [ 31:0]  issue_pc_i,                        //!< Instruction PC
    input  [ 31:0]  issue_opcode_i,                    //!< Raw instruction
    input  [ 31:0]  issue_operand_ra_i,                //!< rs1 operand
    input  [ 31:0]  issue_operand_rb_i,                //!< rs2 operand
    
    //==============================================================================
    // Execution Results (E1 - 1 cycle latency)
    //==============================================================================
    input  [ 31:0]  alu_result_e1_i,                   //!< ALU result
    input  [ 31:0]  csr_result_value_e1_i,             //!< CSR read value
    input           csr_result_write_e1_i,             //!< CSR write enable
    input  [ 31:0]  csr_result_wdata_e1_i,             //!< CSR write data
    input  [  5:0]  csr_result_exception_e1_i,         //!< CSR exception
    
    //==============================================================================
    // E1 Pipeline State (Outputs)
    //==============================================================================
    output          load_e1_o,                         //!< Load in E1
    output          store_e1_o,                        //!< Store in E1
    output          mul_e1_o,                          //!< MUL in E1
    output          branch_e1_o,                       //!< Branch in E1
    output [  4:0]  rd_e1_o,                          //!< rd in E1
    output [ 31:0]  pc_e1_o,                          //!< PC in E1
    output [ 31:0]  opcode_e1_o,                      //!< Opcode in E1
    output [ 31:0]  operand_ra_e1_o,                   //!< rs1 in E1
    output [ 31:0]  operand_rb_e1_o,                   //!< rs2 in E1
    
    //==============================================================================
    // Execution Results (E2 - 2+ cycle latency)
    //==============================================================================
    input           mem_complete_i,                    //!< LSU complete
    input  [ 31:0]  mem_result_e2_i,                   //!< LSU result
    input  [  5:0]  mem_exception_e2_i,                //!< LSU exception
    input  [ 31:0]  mul_result_e2_i,                   //!< MUL result
    
    //==============================================================================
    // E2 Pipeline State (Outputs)
    //==============================================================================
    output          load_e2_o,                         //!< Load in E2
    output          mul_e2_o,                          //!< MUL in E2
    output [  4:0]  rd_e2_o,                          //!< rd in E2
    output [ 31:0]  result_e2_o,                       //!< Result in E2
    
    //==============================================================================
    // Out-of-Order Completion
    //==============================================================================
    input           div_complete_i,                    //!< DIV complete
    input  [ 31:0]  div_result_i,                      //!< DIV result
    
    //==============================================================================
    // Writeback / Commit Interface
    //==============================================================================
    output          valid_wb_o,                        //!< Commit valid
    output          csr_wb_o,                          //!< CSR commit
    output [  4:0]  rd_wb_o,                          //!< Commit rd
    output [ 31:0]  result_wb_o,                       //!< Commit result
    output [ 31:0]  pc_wb_o,                           //!< Commit PC
    output [ 31:0]  opcode_wb_o,                       //!< Commit opcode
    output [ 31:0]  operand_ra_wb_o,                   //!< Commit rs1
    output [ 31:0]  operand_rb_wb_o,                   //!< Commit rs2
    output [  5:0]  exception_wb_o,                    //!< Commit exception
    output          csr_write_wb_o,                    //!< CSR write
    output [ 11:0]  csr_waddr_wb_o,                    //!< CSR address
    output [ 31:0]  csr_wdata_wb_o,                    //!< CSR write data
    
    //==============================================================================
    // Stall & SQUASH Control
    //==============================================================================
    output          stall_o,                           //!< Pipeline stall
    output          squash_e1_e2_o,                    //!< E1→E2 squash
    input           squash_e1_e2_i,                    //!< External E1→E2 squash
    input           squash_wb_i                        //!< External WB squash
);

//==============================================================================
// Includes
//==============================================================================
`include "riscv_defs.v"

//==============================================================================
// PCINFO Encoding (10-bit instruction classification)
//==============================================================================
`define PCINFO_W     10
`define PCINFO_ALU       0  //!< ALU operations (ADD/SUB/LOGIC/BRANCH)
`define PCINFO_LOAD      1  //!< Load operations (LB/LH/LW)
`define PCINFO_STORE     2  //!< Store operations (SB/SH/SW) 
`define PCINFO_CSR       3  //!< CSR operations (CSRRW/ECALL)
`define PCINFO_DIV       4  //!< Divide operations (DIV/DIVU)
`define PCINFO_MUL       5  //!< Multiply operations (MUL/MULH)
`define PCINFO_BRANCH    6  //!< Control flow (JAL/JALR)
`define PCINFO_RD_VALID  7  //!< rd register write valid
`define PCINFO_INTR      8  //!< Interrupt handler entry
`define PCINFO_COMPLETE  9  //!< Instruction completion marker

`define RD_IDX_R     11:7   //!< Instruction rd field [11:7]

//==============================================================================
// Forward Control Signals
//==============================================================================
wire squash_e1_e2_w;
wire branch_misaligned_w = (issue_branch_taken_i && issue_branch_target_i[1:0] != 2'b0);

//==============================================================================
// E1 Pipeline Stage (ALU/CSR - 1 cycle latency)
//==============================================================================
//! Latch instruction metadata from issue unit
reg                     valid_e1_q;
reg [`PCINFO_W-1:0]     ctrl_e1_q;
reg [31:0]              pc_e1_q;
reg [31:0]              npc_e1_q;      //!< Next PC (PC+4 or branch target)
reg [31:0]              opcode_e1_q;
reg [31:0]              operand_ra_e1_q;
reg [31:0]              operand_rb_e1_q;
reg [`EXCEPTION_W-1:0]  exception_e1_q;

always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        valid_e1_q      <= 1'b0;
        ctrl_e1_q       <= `PCINFO_W'b0;
        pc_e1_q         <= 32'b0;
        npc_e1_q        <= 32'b0;
        opcode_e1_q     <= 32'b0;
        operand_ra_e1_q <= 32'b0;
        operand_rb_e1_q <= 32'b0;
        exception_e1_q  <= `EXCEPTION_W'b0;
    end
    // STALL: hold E1 state
    else if (issue_stall_i)
        ;
    // ISSUE: capture new instruction
    else if ((issue_valid_i && issue_accept_i) && ~(squash_e1_e2_o || squash_e1_e2_i)) begin
        valid_e1_q                  <= 1'b1;
        
        // Instruction classification (one-hot PCINFO)
        ctrl_e1_q[`PCINFO_ALU]      <= ~(issue_lsu_i | issue_csr_i | issue_div_i | issue_mul_i);
        ctrl_e1_q[`PCINFO_LOAD]     <= issue_lsu_i &  issue_rd_valid_i & ~take_interrupt_i;
        ctrl_e1_q[`PCINFO_STORE]    <= issue_lsu_i & ~issue_rd_valid_i & ~take_interrupt_i;
        ctrl_e1_q[`PCINFO_CSR]      <= issue_csr_i & ~take_interrupt_i;
        ctrl_e1_q[`PCINFO_DIV]      <= issue_div_i & ~take_interrupt_i;
        ctrl_e1_q[`PCINFO_MUL]      <= issue_mul_i & ~take_interrupt_i;
        ctrl_e1_q[`PCINFO_BRANCH]   <= issue_branch_i & ~take_interrupt_i;
        ctrl_e1_q[`PCINFO_RD_VALID] <= issue_rd_valid_i & ~take_interrupt_i;
        ctrl_e1_q[`PCINFO_INTR]     <= take_interrupt_i;
        ctrl_e1_q[`PCINFO_COMPLETE] <= 1'b1;
        
        // PC tracking (support compressed instruction NPC)
        pc_e1_q         <= issue_pc_i;
        npc_e1_q        <= issue_branch_taken_i ? issue_branch_target_i : issue_pc_i + 32'd4;
        opcode_e1_q     <= issue_opcode_i;
        operand_ra_e1_q <= issue_operand_ra_i;
        operand_rb_e1_q <= issue_operand_rb_i;
        
        // Exception injection
        exception_e1_q  <= (|issue_exception_i) ? issue_exception_i : 
                           branch_misaligned_w  ? `EXCEPTION_MISALIGNED_FETCH : `EXCEPTION_W'b0;
    end
    // SQUASH: clear pipeline
    else begin
        valid_e1_q      <= 1'b0;
        ctrl_e1_q       <= `PCINFO_W'b0;
        pc_e1_q         <= 32'b0;
        npc_e1_q        <= 32'b0;
        opcode_e1_q     <= 32'b0;
        operand_ra_e1_q <= 32'b0;
        operand_rb_e1_q <= 32'b0;
        exception_e1_q  <= `EXCEPTION_W'b0;
    end
end

//! E1 decode signals (combinatorial)
wire   alu_e1_w     = ctrl_e1_q[`PCINFO_ALU];
assign load_e1_o    = ctrl_e1_q[`PCINFO_LOAD];
assign store_e1_o   = ctrl_e1_q[`PCINFO_STORE];
wire   csr_e1_w     = ctrl_e1_q[`PCINFO_CSR];
wire   div_e1_w     = ctrl_e1_q[`PCINFO_DIV];
assign mul_e1_o     = ctrl_e1_q[`PCINFO_MUL];
assign branch_e1_o  = ctrl_e1_q[`PCINFO_BRANCH];
assign rd_e1_o      = {5{ctrl_e1_q[`PCINFO_RD_VALID]}} & opcode_e1_q[`RD_IDX_R];
assign pc_e1_o      = pc_e1_q;
assign opcode_e1_o  = opcode_e1_q;
assign operand_ra_e1_o = operand_ra_e1_q;
assign operand_rb_e1_o = operand_rb_e1_q;

//==============================================================================
// E2 Pipeline Stage (LSU/MUL/DIV - 2+ cycle latency)
//==============================================================================
//! Multi-cycle result pipeline
reg                     valid_e2_q;
reg [`PCINFO_W-1:0]     ctrl_e2_q;
reg                     csr_wr_e2_q;
reg [31:0]              csr_wdata_e2_q;
reg [31:0]              result_e2_q;
reg [31:0]              pc_e2_q;
reg [31:0]              npc_e2_q;
reg [31:0]              opcode_e2_q;
reg [31:0]              operand_ra_e2_q;
reg [31:0]              operand_rb_e2_q;
reg [`EXCEPTION_W-1:0]  exception_e2_q;

always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        valid_e2_q      <= 1'b0;
        ctrl_e2_q       <= `PCINFO_W'b0;
        csr_wr_e2_q     <= 1'b0;
        csr_wdata_e2_q  <= 32'b0;
        pc_e2_q         <= 32'b0;
        npc_e2_q        <= 32'b0;
        opcode_e2_q     <= 32'b0;
        operand_ra_e2_q <= 32'b0;
        operand_rb_e2_q <= 32'b0;
        result_e2_q     <= 32'b0;
        exception_e2_q  <= `EXCEPTION_W'b0;
    end
    // STALL: hold E2 state
    else if (issue_stall_i)
        ;
    // SQUASH: clear E2
    else if (squash_e1_e2_o || squash_e1_e2_i) begin
        valid_e2_q      <= 1'b0;
        ctrl_e2_q       <= `PCINFO_W'b0;
        csr_wr_e2_q     <= 1'b0;
        csr_wdata_e2_q  <= 32'b0;
        pc_e2_q         <= 32'b0;
        npc_e2_q        <= 32'b0;
        opcode_e2_q     <= 32'b0;
        operand_ra_e2_q <= 32'b0;
        operand_rb_e2_q <= 32'b0;
        result_e2_q     <= 32'b0;
        exception_e2_q  <= `EXCEPTION_W'b0;
    end
    // ADVANCE: E1→E2
    else begin
        valid_e2_q      <= valid_e1_q;
        ctrl_e2_q       <= ctrl_e1_q;
        csr_wr_e2_q     <= csr_result_write_e1_i;
        csr_wdata_e2_q  <= csr_result_wdata_e1_i;
        pc_e2_q         <= pc_e1_q;
        npc_e2_q        <= npc_e1_q;
        opcode_e2_q     <= opcode_e1_q;
        operand_ra_e2_q <= operand_ra_e1_q;
        operand_rb_e2_q <= operand_rb_e1_q;
        
        // Exception propagation + interrupt injection
        if (ctrl_e1_q[`PCINFO_INTR])
            exception_e2_q <= `EXCEPTION_INTERRUPT;
        else if (|exception_e1_q) begin
            valid_e2_q      <= 1'b0;  // Frontend fault → squash
            exception_e2_q  <= exception_e1_q;
        end
        else
            exception_e2_q  <= csr_result_exception_e1_i;
        
        // E1 result mux (ALU/CSR/DIV)
        if (ctrl_e1_q[`PCINFO_DIV])
            result_e2_q <= div_result_i;
        else if (ctrl_e1_q[`PCINFO_CSR])
            result_e2_q <= csr_result_value_e1_i;
        else
            result_e2_q <= alu_result_e1_i;
    end
end

//! Valid E2 instruction (stall-safe)
wire valid_e2_w = valid_e2_q & ~issue_stall_i;

//! E2 bypass mux (configurable)
reg [31:0] result_e2_r;
always @* begin
    result_e2_r = result_e2_q;  // Default: E1 result
    
    if (SUPPORT_LOAD_BYPASS && valid_e2_w && (ctrl_e2_q[`PCINFO_LOAD] || ctrl_e2_q[`PCINFO_STORE]))
        result_e2_r = mem_result_e2_i;  // LSU bypass
    else if (SUPPORT_MUL_BYPASS && valid_e2_w && ctrl_e2_q[`PCINFO_MUL])
        result_e2_r = mul_result_e2_i;  // MUL bypass
end

//! E2 decode signals
wire   load_store_e2_w = ctrl_e2_q[`PCINFO_LOAD] | ctrl_e2_q[`PCINFO_STORE];
assign load_e2_o       = ctrl_e2_q[`PCINFO_LOAD];
assign mul_e2_o        = ctrl_e2_q[`PCINFO_MUL];
assign rd_e2_o         = {5{(valid_e2_w && ctrl_e2_q[`PCINFO_RD_VALID] && ~stall_o)}} & opcode_e2_q[`RD_IDX_R];
assign result_e2_o     = result_e2_r;

//==============================================================================
// Stall Detection (Structural Hazards)
//==============================================================================
//! Block pipeline on outstanding multi-cycle operations
assign stall_o = (ctrl_e1_q[`PCINFO_DIV] && ~div_complete_i) || 
                 ((ctrl_e2_q[`PCINFO_LOAD] | ctrl_e2_q[`PCINFO_STORE]) & ~mem_complete_i);

//==============================================================================
// E2 Exception Propagation + Squash Generation
//==============================================================================
reg [`EXCEPTION_W-1:0] exception_e2_r;
always @* begin
    if (valid_e2_q && (ctrl_e2_q[`PCINFO_LOAD] || ctrl_e2_q[`PCINFO_STORE]) && mem_complete_i)
        exception_e2_r = mem_exception_e2_i;  // LSU fault override
    else
        exception_e2_r = exception_e2_q;
end

//! Squash E1→E2 on exceptions
assign squash_e1_e2_w = |exception_e2_r;
reg squash_e1_e2_q;
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        squash_e1_e2_q <= 1'b0;
    else if (~issue_stall_i)
        squash_e1_e2_q <= squash_e1_e2_w;
end
assign squash_e1_e2_o = squash_e1_e2_w | squash_e1_e2_q;

//==============================================================================
// Writeback / Commit Stage
//==============================================================================
//! Final pipeline stage with exception filtering
reg                     valid_wb_q;
reg [`PCINFO_W-1:0]     ctrl_wb_q;
reg                     csr_wr_wb_q;
reg [31:0]              csr_wdata_wb_q;
reg [31:0]              result_wb_q;
reg [31:0]              pc_wb_q;
reg [31:0]              npc_wb_q;
reg [31:0]              opcode_wb_q;
reg [31:0]              operand_ra_wb_q;
reg [31:0]              operand_rb_wb_q;
reg [`EXCEPTION_W-1:0]  exception_wb_q;

always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        valid_wb_q      <= 1'b0;
        ctrl_wb_q       <= `PCINFO_W'b0;
        csr_wr_wb_q     <= 1'b0;
        csr_wdata_wb_q  <= 32'b0;
        pc_wb_q         <= 32'b0;
        npc_wb_q        <= 32'b0;
        opcode_wb_q     <= 32'b0;
        operand_ra_wb_q <= 32'b0;
        operand_rb_wb_q <= 32'b0;
        result_wb_q     <= 32'b0;
        exception_wb_q  <= `EXCEPTION_W'b0;
    end
    // STALL: hold WB state
    else if (issue_stall_i)
        ;
    // EXTERNAL SQUASH
    else if (squash_wb_i) begin
        valid_wb_q      <= 1'b0;
        ctrl_wb_q       <= `PCINFO_W'b0;
        csr_wr_wb_q     <= 1'b0;
        csr_wdata_wb_q  <= 32'b0;
        pc_wb_q         <= 32'b0;
        npc_wb_q        <= 32'b0;
        opcode_wb_q     <= 32'b0;
        operand_ra_wb_q <= 32'b0;
        operand_rb_wb_q <= 32'b0;
        result_wb_q     <= 32'b0;
        exception_wb_q  <= `EXCEPTION_W'b0;
    end
    // NORMAL ADVANCE: E2→WB
    else begin
        // Memory faults → squash instruction valid
        case (exception_e2_r)
            `EXCEPTION_MISALIGNED_LOAD,
            `EXCEPTION_FAULT_LOAD,
            `EXCEPTION_MISALIGNED_STORE,
            `EXCEPTION_FAULT_STORE,
            `EXCEPTION_PAGE_FAULT_LOAD,
            `EXCEPTION_PAGE_FAULT_STORE:
                valid_wb_q <= 1'b0;
            default:
                valid_wb_q <= valid_e2_q;
        endcase
        
        csr_wr_wb_q     <= csr_wr_e2_q;
        csr_wdata_wb_q  <= csr_wdata_e2_q;
        
        // Exceptions disable rd write
        if (|exception_e2_r)
            ctrl_wb_q    <= ctrl_e2_q & ~(1 << `PCINFO_RD_VALID);
        else
            ctrl_wb_q    <= ctrl_e2_q;
        
        pc_wb_q         <= pc_e2_q;
        npc_wb_q        <= npc_e2_q;
        opcode_wb_q     <= opcode_e2_q;
        operand_ra_wb_q <= operand_ra_e2_q;
        operand_rb_wb_q <= operand_rb_e2_q;
        exception_wb_q  <= exception_e2_r;
        
        // Final result mux
        if (valid_e2_w && (ctrl_e2_q[`PCINFO_LOAD] || ctrl_e2_q[`PCINFO_STORE]))
            result_wb_q <= mem_result_e2_i;
        else if (valid_e2_w && ctrl_e2_q[`PCINFO_MUL])
            result_wb_q <= mul_result_e2_i;
        else
            result_wb_q <= result_e2_q;
    end
end

//! WB outputs (stall-safe)
wire complete_wb_w = ctrl_wb_q[`PCINFO_COMPLETE] & ~issue_stall_i;
assign valid_wb_o      = valid_wb_q & ~issue_stall_i;
assign csr_wb_o        = ctrl_wb_q[`PCINFO_CSR] & ~issue_stall_i;
assign rd_wb_o         = {5{(valid_wb_o && ctrl_wb_q[`PCINFO_RD_VALID] && ~stall_o)}} & opcode_wb_q[`RD_IDX_R];
assign result_wb_o     = result_wb_q;
assign pc_wb_o         = pc_wb_q;
assign opcode_wb_o     = opcode_wb_q;
assign operand_ra_wb_o = operand_ra_wb_q;
assign operand_rb_wb_o = operand_rb_wb_q;
assign exception_wb_o  = exception_wb_q;

assign csr_write_wb_o  = csr_wr_wb_q;
assign csr_waddr_wb_o  = opcode_wb_q[31:20];
assign csr_wdata_wb_o  = csr_wdata_wb_q;

//==============================================================================
// Verilator Debug Hooks
//==============================================================================
`ifdef verilator
riscv_trace_sim u_trace_d (
    .valid_i(issue_valid_i),
    .pc_i(issue_pc_i),
    .opcode_i(issue_opcode_i)
);

riscv_trace_sim u_trace_wb (
    .valid_i(valid_wb_o),
    .pc_i(pc_wb_o),
    .opcode_i(opcode_wb_o)
);
`endif

//==============================================================================
// Pipeline Summary Table
//==============================================================================
// Instruction Flow: ISSUE → E1 → E2 → WB
//
// ┌──────────────┬──────┬──────┬──────┬──────────────┐
// │ Instruction  │ E1   │ E2   │ WB   │ Latency      │
// ├──────────────┼──────┼──────┼──────┼──────────────┤
// │ ALU/CSR/BR   │ ALU  │ -    │ ALU  │ 1 cycle      │
// │ LOAD/STORE   │ LSU  │ MEM  │ MEM  │ 2-5 cycles   │
// │ MUL          │ MUL  │ MUL  │ MUL  │ 2-3 cycles   │
// │ DIV          │ DIV  │ DIV  │ DIV  │ 2-34 cycles  │
// └──────────────┴──────┴──────┴──────┴──────────────┘
//
// Stall Conditions:
//  • DIV outstanding (!div_complete_i)
//  • LSU outstanding (!mem_complete_i)  
//==============================================================================

endmodule // riscv_pipe_ctrl
