//==============================================================================
// Module : riscv_alu
//
// Brief  : RISC-V RV32I Arithmetic Logic Unit (ALU)
// 
// Performs all arithmetic, logical, and shift operations required by RV32I base
// instruction set. Supports 11 different operations selected by 4-bit alu_op_i.
//
// Inputs :
//  - alu_op_i[3:0]  - ALU operation select (from ALUControl)
//  - alu_a_i[31:0]  - First operand (register or immediate)
//  - alu_b_i[31:0]  - Second operand (register or immediate)
//
// Outputs:
//  - alu_p_o[31:0]  - 32-bit computation result
//
// Operations supported:
//  `ALU_ADD, `ALU_SUB              - Addition/Subtraction
//  `ALU_AND, `ALU_OR, `ALU_XOR     - Bitwise logic
//  `ALU_SHIFTL                      - Logical shift left (SLL)
//  `ALU_SHIFTR                      - Logical shift right (SRL)
//  `ALU_SHIFTR_ARITH                - Arithmetic shift right (SRA)
//  `ALU_LESS_THAN, `ALU_LESS_THAN_S - Comparisons (SLTU/SLT)
//
//==============================================================================

module riscv_alu
(
    //==============================================================================
    // Port Declarations
    //==============================================================================
    
    // Inputs
    input  [  3:0]  alu_op_i,       //!< ALU operation control (4-bit opcode)
    input  [ 31:0]  alu_a_i,        //!< Operand A (rs1 or immediate)
    input  [ 31:0]  alu_b_i,        //!< Operand B (rs2 or immediate)
    
    // Outputs
    output [ 31:0]  alu_p_o         //!< 32-bit ALU result
);

//==============================================================================
// Includes
//==============================================================================
`include "riscv_defs.v"             // ALU operation constants (ALU_*)

//==============================================================================
// Internal Signals
//==============================================================================
reg [31:0]      result_r;           // Final ALU result (registered output)

reg [31:16]     shift_right_fill_r; // Sign/zero fill for right shifts (upper 16 bits)
reg [31:0]      shift_right_1_r;    // 1-bit right shift intermediate
reg [31:0]      shift_right_2_r;    // 2-bit right shift intermediate  
reg [31:0]      shift_right_4_r;    // 4-bit right shift intermediate
reg [31:0]      shift_right_8_r;    // 8-bit right shift intermediate

reg [31:0]      shift_left_1_r;     // 1-bit left shift intermediate
reg [31:0]      shift_left_2_r;     // 2-bit left shift intermediate
reg [31:0]      shift_left_4_r;     // 4-bit left shift intermediate
reg [31:0]      shift_left_8_r;     // 8-bit left shift intermediate

wire [31:0]     sub_res_w;          // Subtract result (combinational, reused)

//==============================================================================
// Subtract Helper (reused by SUB and SLT/SLTS)
//==============================================================================
assign sub_res_w = alu_a_i - alu_b_i;

//==============================================================================
// Main ALU Combinational Logic
//==============================================================================
always @ (alu_op_i or alu_a_i or alu_b_i or sub_res_w)
begin
    // Initialize shift intermediates to zero
    shift_right_fill_r = 16'b0;
    shift_right_1_r    = 32'b0;
    shift_right_2_r    = 32'b0;
    shift_right_4_r    = 32'b0;
    shift_right_8_r    = 32'b0;
    
    shift_left_1_r     = 32'b0;
    shift_left_2_r     = 32'b0;
    shift_left_4_r     = 32'b0;
    shift_left_8_r     = 32'b0;

    //==============================================================================
    // OPERATION SELECTOR
    //==============================================================================
    case (alu_op_i)
        
        //----------------------------------------------
        // SHIFT LEFT LOGICAL (SLL) - Barrel Shifter
        //----------------------------------------------
        `ALU_SHIFTL :
        begin
            // Bit 0: Shift left by 1
            if (alu_b_i[0] == 1'b1)
                shift_left_1_r = {alu_a_i[30:0], 1'b0};
            else
                shift_left_1_r = alu_a_i;
                
            // Bit 1: Shift left by 2  
            if (alu_b_i[1] == 1'b1)
                shift_left_2_r = {shift_left_1_r[29:0], 2'b00};
            else
                shift_left_2_r = shift_left_1_r;
                
            // Bit 2: Shift left by 4
            if (alu_b_i[2] == 1'b1)
                shift_left_4_r = {shift_left_2_r[27:0], 4'b0000};
            else
                shift_left_4_r = shift_left_2_r;
                
            // Bit 3: Shift left by 8
            if (alu_b_i[3] == 1'b1)
                shift_left_8_r = {shift_left_4_r[23:0], 8'b00000000};
            else
                shift_left_8_r = shift_left_4_r;
                
            // Bit 4: Shift left by 16 (alu_b_i[4] only, shamt[4:0] <= 31)
            if (alu_b_i[4] == 1'b1)
                result_r = {shift_left_8_r[15:0], 16'b0000000000000000};
            else
                result_r = shift_left_8_r;
        end
        
        //----------------------------------------------
        // SHIFT RIGHT LOGICAL/ARITHMETIC (SRL/SRA)
        //----------------------------------------------
        `ALU_SHIFTR, `ALU_SHIFTR_ARITH :
        begin
            // Fill pattern: 1's for arithmetic (SRA), 0's for logical (SRL)
            if (alu_a_i[31] == 1'b1 && alu_op_i == `ALU_SHIFTR_ARITH)
                shift_right_fill_r = 16'b1111111111111111;
            else
                shift_right_fill_r = 16'b0000000000000000;
                
            // Bit 0: Shift right by 1
            if (alu_b_i[0] == 1'b1)
                shift_right_1_r = {shift_right_fill_r[31], alu_a_i[31:1]};
            else
                shift_right_1_r = alu_a_i;
                
            // Bit 1: Shift right by 2
            if (alu_b_i[1] == 1'b1)
                shift_right_2_r = {shift_right_fill_r[31:30], shift_right_1_r[31:2]};
            else
                shift_right_2_r = shift_right_1_r;
                
            // Bit 2: Shift right by 4
            if (alu_b_i[2] == 1'b1)
                shift_right_4_r = {shift_right_fill_r[31:28], shift_right_2_r[31:4]};
            else
                shift_right_4_r = shift_right_2_r;
                
            // Bit 3: Shift right by 8
            if (alu_b_i[3] == 1'b1)
                shift_right_8_r = {shift_right_fill_r[31:24], shift_right_4_r[31:8]};
            else
                shift_right_8_r = shift_right_4_r;
                
            // Bit 4: Shift right by 16
            if (alu_b_i[4] == 1'b1)
                result_r = {shift_right_fill_r[31:16], shift_right_8_r[31:16]};
            else
                result_r = shift_right_8_r;
        end       
        
        //----------------------------------------------
        // ARITHMETIC OPERATIONS
        //----------------------------------------------
        `ALU_ADD :
        begin
            result_r = alu_a_i + alu_b_i;  // Addition
        end
        
        `ALU_SUB :
        begin
            result_r = sub_res_w;          // Subtraction (reuse wire)
        end
        
        //----------------------------------------------
        // LOGICAL OPERATIONS
        //----------------------------------------------
        `ALU_AND :
        begin
            result_r = alu_a_i & alu_b_i;  // Bitwise AND
        end
        
        `ALU_OR :
        begin
            result_r = alu_a_i | alu_b_i;  // Bitwise OR
        end
        
        `ALU_XOR :
        begin
            result_r = alu_a_i ^ alu_b_i;  // Bitwise XOR
        end
        
        //----------------------------------------------
        // COMPARISON OPERATIONS (SLT/SLTU)
        //----------------------------------------------
        `ALU_LESS_THAN :
        begin
            result_r = (alu_a_i < alu_b_i) ? 32'h1 : 32'h0;  // Unsigned LT
        end
        
        `ALU_LESS_THAN_SIGNED :
        begin
            // Signed comparison: check sign bits first
            if (alu_a_i[31] != alu_b_i[31])
                result_r = alu_a_i[31] ? 32'h1 : 32'h0;    // Negative < Positive
            else
                result_r = sub_res_w[31] ? 32'h1 : 32'h0;  // Same sign: check subtraction MSB
        end       
        
        //----------------------------------------------
        // DEFAULT (pass-through)
        //----------------------------------------------
        default :
        begin
            result_r = alu_a_i;    // NOP: return operand A
        end
        
    endcase
end

//==============================================================================
// Output Assignment
//==============================================================================
assign alu_p_o = result_r;  //!< Registered ALU result to pipeline

//==============================================================================
// Assertions (for simulation)
//==============================================================================
`ifdef SIMULATION
`assert_property_always(posedge clk_i, alu_p_o inside {[32'h0:32'hFFFFFFFF]});
`endif

endmodule // riscv_alu
