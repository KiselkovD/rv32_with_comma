//==============================================================================
// Module     : riscv_multiplier
// 
// Brief     : RISC-V M-extension Multiplier (MUL/MULH/MULHSU/MULHU)
// 
// Description: Configurable 2/3-stage pipelined 32x32→64-bit multiplier 
//              implementing all RV32IM multiply instructions. Supports 
//              signed/unsigned lower/upper halves with sign-extension logic
//              and pipeline stall support. Uses single DSP48/DSP slice or
//              soft multiplier fabric.
//
// Features:
//  • MUL   : 32-bit signed   → [31:0]  (lower half)  
//  • MULH  : 32-bit signed   → [63:32] (upper half)
//  • MULHSU: signed×unsigned → [63:32] (upper half)
//  • MULHU : 32-bit unsigned → [63:32] (upper half)
//  • 2/3 stage pipeline (MULT_STAGES parameter)
//  • Full stall support (hold_i)
//  • Single-cycle dispatch from issue unit
//
// Latency: 2 cycles (E1→E2→WB) or 3 cycles (E1→E2→E3→WB)
// Throughput: 1 MUL/cycle sustained
//==============================================================================

module riscv_multiplier (
    //==============================================================================
    // Clock & Reset
    //==============================================================================
    input           clk_i,          //!< System clock
    input           rst_i,          //!< Synchronous reset
    
    //==============================================================================
    // Issue Interface (from riscv_issue)
    //==============================================================================
    input           opcode_valid_i,             //!< Instruction valid
    input  [ 31:0]  opcode_opcode_i,           //!< Raw multiply instruction
    input  [ 31:0]  opcode_pc_i,               //!< PC (unused)
    input           opcode_invalid_i,          //!< Illegal instruction
    input  [  4:0]  opcode_rd_idx_i,           //!< rd (unused)
    input  [  4:0]  opcode_ra_idx_i,           //!< rs1 index (unused)
    input  [  4:0]  opcode_rb_idx_i,           //!< rs2 index (unused)
    input  [ 31:0]  opcode_ra_operand_i,       //!< rs1 operand (A input)
    input  [ 31:0]  opcode_rb_operand_i,       //!< rs2 operand (B input)
    
    //==============================================================================
    // Stall Control
    //==============================================================================
    input           hold_i,                     //!< Pipeline stall
    
    //==============================================================================
    // Writeback Interface (to issue unit)
    //==============================================================================
    output [ 31:0]  writeback_value_o           //!< 32-bit result
);

//==============================================================================
// Includes
//==============================================================================
`include "riscv_defs.v"

//==============================================================================
// Configuration
//==============================================================================
localparam MULT_STAGES = 2;  //!< Pipeline depth: 2 or 3 stages

//==============================================================================
// Pipeline Registers
//==============================================================================
//! E2 stage result (post-multiply)
reg  [31:0]  result_e2_q;
//! E3 stage result (3-stage mode only)  
reg  [31:0]  result_e3_q;

//! E1 operands (sign-extended 33-bit)
reg  [32:0]  operand_a_e1_q;
reg  [32:0]  operand_b_e1_q;
//! Upper/lower half select (MULH=1, MUL=0)
reg          mulhi_sel_e1_q;

//==============================================================================
// Instruction Decode (M-extension multiply ops)
//==============================================================================
wire mult_inst_w = ((opcode_opcode_i & `INST_MUL_MASK)   == `INST_MUL)    || 
                   ((opcode_opcode_i & `INST_MULH_MASK)  == `INST_MULH)   ||
                   ((opcode_opcode_i & `INST_MULHSU_MASK)== `INST_MULHSU) ||
                   ((opcode_opcode_i & `INST_MULHU_MASK) == `INST_MULHU);

//==============================================================================
// Operand Sign Extension Logic
//==============================================================================
//! A operand (rs1): {sign, data[31:0]}
reg  [32:0]  operand_a_r;
always @* begin
    if ((opcode_opcode_i & `INST_MULHSU_MASK) == `INST_MULHSU)
        operand_a_r = {opcode_ra_operand_i[31], opcode_ra_operand_i[31:0]};  // Signed A
    else if ((opcode_opcode_i & `INST_MULH_MASK) == `INST_MULH)
        operand_a_r = {opcode_ra_operand_i[31], opcode_ra_operand_i[31:0]};  // Signed A  
    else // MULHU || MUL
        operand_a_r = {1'b0, opcode_ra_operand_i[31:0]};                    // Unsigned A
end

//! B operand (rs2): {sign, data[31:0]}
reg  [32:0]  operand_b_r;
always @* begin
    if ((opcode_opcode_i & `INST_MULHSU_MASK) == `INST_MULHSU)
        operand_b_r = {1'b0, opcode_rb_operand_i[31:0]};                     // Unsigned B
    else if ((opcode_opcode_i & `INST_MULH_MASK) == `INST_MULH)
        operand_b_r = {opcode_rb_operand_i[31], opcode_rb_operand_i[31:0]};  // Signed B
    else // MULHU || MUL
        operand_b_r = {1'b0, opcode_rb_operand_i[31:0]};                     // Unsigned B
end

//==============================================================================
// E1 Pipeline Stage (Operand Latch)
//==============================================================================
//! Capture operands + select bit on dispatch
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        operand_a_e1_q  <= 33'b0;
        operand_b_e1_q  <= 33'b0;
        mulhi_sel_e1_q  <= 1'b0;
    end
    else if (hold_i)
        ;  // Stall: hold operands
    else if (opcode_valid_i && mult_inst_w) begin
        operand_a_e1_q  <= operand_a_r;
        operand_b_e1_q  <= operand_b_r;
        mulhi_sel_e1_q  <= ~((opcode_opcode_i & `INST_MUL_MASK) == `INST_MUL);  // 1=MULH*, 0=MUL
    end
    else begin
        operand_a_e1_q  <= 33'b0;
        operand_b_e1_q  <= 33'b0;
        mulhi_sel_e1_q  <= 1'b0;
    end
end

//==============================================================================
// 32x32→64-bit Multiplier Core
//==============================================================================
//! Full 65-bit result: sign-extend × sign-extend
wire [64:0] mult_result_w = 
    {{32{operand_a_e1_q[32]}}, operand_a_e1_q} * 
    {{32{operand_b_e1_q[32]}}, operand_b_e1_q};

//! Result select: upper [63:32] or lower [31:0] half
reg  [31:0] result_r;
always @* begin
    result_r = mulhi_sel_e1_q ? mult_result_w[63:32] : mult_result_w[31:0];
end

//==============================================================================
// E2 Pipeline Stage (Result Register)
//==============================================================================
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        result_e2_q <= 32'b0;
    else if (~hold_i)
        result_e2_q <= result_r;
end

//==============================================================================
// E3 Pipeline Stage (3-stage mode only)
//==============================================================================
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        result_e3_q <= 32'b0;
    else if (~hold_i)
        result_e3_q <= result_e2_q;
end

//==============================================================================
// Writeback Mux (2 vs 3 stage configurable)
//==============================================================================
assign writeback_value_o = (MULT_STAGES == 3) ? result_e3_q : result_e2_q;

//==============================================================================
// Multiplication Summary Table
//==============================================================================
// Instruction Encoding → Operand Signs → Result Selection:
//
// ┌─────────────────┬──────────────┬──────────────┬─────────────────────┐
// │ Instruction     │ A Sign       │ B Sign       │ Result Bits         │
// ├─────────────────┼──────────────┼──────────────┼─────────────────────┤
// │ MUL             │ Signed       │ Signed       │ [31:0]  Lower half  │
// │ MULH            │ Signed       │ Signed       │ [63:32] Upper half  │
// │ MULHSU          │ Signed       │ Unsigned     │ [63:32] Upper half  │
// │ MULHU           │ Unsigned     │ Unsigned     │ [63:32] Upper half  │
// └─────────────────┴──────────────┴──────────────┴─────────────────────┘
//
// Sign Extension Rules:
//  • A input: Signed for MUL/MULH/MULHSU, unsigned for MULHU
//  • B input: Signed for MUL/MULH, unsigned for MULHSU/MULHU  
//==============================================================================

endmodule // riscv_multiplier
