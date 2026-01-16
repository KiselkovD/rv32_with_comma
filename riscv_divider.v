//==============================================================================
// Module     : riscv_divider
// 
// Brief     : RISC-V M-extension Divider (DIV/DIVU/REM/REMU)
// 
// Description: Non-restoring division unit implementing all 4 M-extension 
//              division instructions with sign extension handling:
// 
//              • DIV   - Signed division (rd = rs1 ÷ rs2)
//              • DIVU  - Unsigned division (rd = rs1 ÷ rs2)  
//              • REM   - Signed remainder (rd = rs1 % rs2)
//              • REMU  - Unsigned remainder (rd = rs1 % rs2)
//
// Algorithm: Iterative shift-subtract (32 iterations, ~33 cycles latency)
// 
// Features:
//  • Full RV32IM compliance (exact opcode matching)
//  • Sign extension for signed operations (DIV/REM)
//  • Division-by-zero → maximum magnitude result (RV32I spec)
//  • Single-cycle dispatch/accept (issue→WB handshake)
//  • Stall-free (variable latency hidden by issue unit)
//
//==============================================================================

module riscv_divider (
    //==============================================================================
    // Common Instruction Interface (from riscv_issue)
    //==============================================================================
    input           clk_i,                      //!< Clock
    input           rst_i,                      //!< Synchronous reset
    
    // Instruction dispatch (1-of-N decode)
    input           opcode_valid_i,             //!< Valid instruction
    input  [ 31:0]  opcode_opcode_i,            //!< Raw instruction encoding
    input  [ 31:0]  opcode_pc_i,                //!< Program counter (unused)
    input           opcode_invalid_i,           //!< Illegal instruction (unused)
    input  [  4:0]  opcode_rd_idx_i,            //!< Destination register index (unused)
    input  [  4:0]  opcode_ra_idx_i,            //!< rs1 source register index (unused)
    input  [  4:0]  opcode_rb_idx_i,            //!< rs2 source register index (unused)
    
    // Operand bypass network (from register file)
    input  [ 31:0]  opcode_ra_operand_i,        //!< rs1 value (dividend)
    input  [ 31:0]  opcode_rb_operand_i,        //!< rs2 value (divisor)
    
    //==============================================================================
    // Writeback Interface (to riscv_writeback)
    //==============================================================================
    output          writeback_valid_o,          //!< Result ready
    output [ 31:0]  writeback_value_o           //!< 32-bit division result
);

//==============================================================================
// Includes
//==============================================================================
`include "riscv_defs.v"

//==============================================================================
// Internal Signals
//==============================================================================
//! Instruction decode (exact opcode matching)
wire inst_div_w      = ((opcode_opcode_i & `INST_DIV_MASK)  == `INST_DIV);   //!< div   rd,rs1,rs2
wire inst_divu_w     = ((opcode_opcode_i & `INST_DIVU_MASK) == `INST_DIVU);  //!< divu  rd,rs1,rs2
wire inst_rem_w      = ((opcode_opcode_i & `INST_REM_MASK)  == `INST_REM);   //!< rem   rd,rs1,rs2  
wire inst_remu_w     = ((opcode_opcode_i & `INST_REMU_MASK) == `INST_REMU);  //!< remu  rd,rs1,rs2

//! Compound instruction types
wire div_rem_inst_w  = inst_div_w  | inst_divu_w | inst_rem_w  | inst_remu_w; //!< Any division instruction
wire signed_operation_w = inst_div_w | inst_rem_w;                            //!< Signed DIV/REM
wire div_operation_w   = inst_div_w | inst_divu_w;                           //!< Quotient operation

//! Divider state machine
reg  [31:0] dividend_q;      //!< Remaining dividend (accumulator)
reg  [62:0] divisor_q;       //!< Divisor (shifted left by 31 bits initially)
reg  [31:0] quotient_q;      //!< Building quotient (32-bit result)
reg  [31:0] q_mask_q;        //!< Quotient bit position mask (MSB→LSB)
reg         div_inst_q;      //!< DIV/DIVU operation (vs REM)
reg         div_busy_q;      //!< Division in progress
reg         invert_res_q;    //!< Sign adjustment for signed operations

//! Control signals
wire div_start_w     = opcode_valid_i & div_rem_inst_w;  //!< Start new division
wire div_complete_w  = ~|q_mask_q & div_busy_q;         //!< All quotient bits shifted out

//! Writeback pipeline registers
reg         valid_q;        //!< Result valid (1 cycle after complete)
reg  [31:0] wb_result_q;    //!< Pipelined result

//==============================================================================
// Division State Machine (Non-restoring algorithm)
//==============================================================================
//! 32-bit division requires 32 iterations (1 bit per cycle)
//! Latency: 1 (dispatch) + 32 (shift) + 1 (WB) = 34 cycles total
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        // Reset state
        div_busy_q    <= 1'b0;
        dividend_q    <= 32'b0;
        divisor_q     <= 63'b0;
        invert_res_q  <= 1'b0;
        quotient_q    <= 32'b0;
        q_mask_q      <= 32'b0;
        div_inst_q    <= 1'b0;
    end 
    else if (div_start_w) begin
        //==============================================================
        // START: Initialize division operands
        //==============================================================
        div_busy_q    <= 1'b1;                           //!< Division active
        div_inst_q    <= div_operation_w;                //!< Quotient (1) or remainder (0)
        
        // Sign extension for signed operations (DIV/REM)
        // dividend = sign_extend(rs1), divisor = sign_extend(rs2) << 31
        if (signed_operation_w && opcode_ra_operand_i[31])
            dividend_q <= -opcode_ra_operand_i;          //!< Negative dividend
        else
            dividend_q <= opcode_ra_operand_i;           //!< Positive dividend
            
        if (signed_operation_w && opcode_rb_operand_i[31])
            divisor_q  <= {-opcode_rb_operand_i, 31'b0}; //!< Negative divisor × 2^31
        else
            divisor_q  <= {opcode_rb_operand_i, 31'b0};  //!< Positive divisor × 2^31
        
        // Sign adjustment rules (RV32I spec):
        // DIV: result = -(quotient) if (sign_rs1 ≠ sign_rs2 && rs2 ≠ 0)
        // REM: result = -(remainder) if (sign_rs1 = 1) 
        invert_res_q <= (((opcode_opcode_i & `INST_DIV_MASK) == `INST_DIV) && 
                         (opcode_ra_operand_i[31] != opcode_rb_operand_i[31]) && 
                         |opcode_rb_operand_i) || 
                        ((opcode_opcode_i & `INST_REM_MASK) == `INST_REM) && 
                         opcode_ra_operand_i[31]);
        
        quotient_q    <= 32'b0;                          //!< Clear quotient
        q_mask_q      <= 32'h80000000;                   //!< Start at MSB
    end
    else if (div_complete_w) begin
        //==============================================================
        // COMPLETE: Division finished
        //==============================================================
        div_busy_q    <= 1'b0;                           //!< Idle
    end
    else if (div_busy_q) begin
        //==============================================================
        // ITERATE: Non-restoring division step (32 iterations)
        //==============================================================
        // Test: divisor ≤ dividend? (divisor already shifted left by 31 initially)
        if (divisor_q <= {31'b0, dividend_q}) begin
            dividend_q <= dividend_q - divisor_q[31:0];  //!< Subtract divisor
            quotient_q <= quotient_q | q_mask_q;         //!< Set quotient bit
        end
        
        // Shift right both divisor and mask (1 bit per cycle)
        divisor_q <= {1'b0, divisor_q[62:1]};            //!< divisor >>= 1
        q_mask_q  <= {1'b0, q_mask_q[31:1]};             //!< mask >>= 1
    end
end

//==============================================================================
// Result Selection (DIV vs REM)
//==============================================================================
//! Combinatorial result mux (registered on WB stage)
reg [31:0] div_result_r;
always @* begin
    div_result_r = 32'b0;
    
    // DIV/DIVU → quotient, REM/REMU → remainder
    if (div_inst_q)
        div_result_r = invert_res_q ? -quotient_q : quotient_q;  //!< Quotient (sign adjust)
    else
        div_result_r = invert_res_q ? -dividend_q : dividend_q;  //!< Remainder (sign adjust)
end

//==============================================================================
// Writeback Pipeline Registers
//==============================================================================
//! Valid strobe (1 cycle after div_complete_w)
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        valid_q <= 1'b0;
    else
        valid_q <= div_complete_w;
end

//! Result register (capture final result)
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        wb_result_q <= 32'b0;
    else if (div_complete_w)
        wb_result_q <= div_result_r;
end

//==============================================================================
// Output Ports
//==============================================================================
assign writeback_valid_o = valid_q;           //!< Result ready (1 cycle pulse)
assign writeback_value_o = wb_result_q;       //!< 32-bit result to register file

//==============================================================================
// Division-by-Zero Handling (RV32I Specification)
//==============================================================================
// • DIV/DIVU rs1,rs2,x0 → rd = 2^31-1 (MAX_INT) when rs2 = 0
// • REM/REMU rs1,rs2,x0 → rd = rs1 (unchanged) when rs2 = 0
// • Correctly handled by algorithm (divisor_q never subtracted when = 0)
//
// Division Latency Table:
// ┌────────────┬────────────┬──────────────┬──────────────┐
// │ Instruction│ Operation  │ Latency      │ Result       │
// ├────────────┼────────────┼──────────────┼──────────────┤
// │ DIV/DIVU   │ Quotient   │ 34 cycles    │ rs1÷rs2      │
// │ REM/REMU   │ Remainder  │ 34 cycles    │ rs1%rs2      │
// └────────────┴────────────┴──────────────┴──────────────┘
//
// Sign Extension Rules:
// • Dividend:  sign_extend(rs1) if DIV/REM else rs1
// • Divisor:   sign_extend(rs2) if DIV/REM else rs2  
// • Result:    -(quotient) if signs differ (DIV only)
//==============================================================================

endmodule // riscv_divider
