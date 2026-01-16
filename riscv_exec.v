//==============================================================================
// Module     : riscv_exec
// 
// Brief     : RISC-V EXEC Unit (ALU + Branch Resolution)
// 
// Description: Dual-purpose execution unit handling 22 ALU operations + 8 
//              control flow instructions with precise branch resolution:
// 
//              ALU Instructions (22 total):
//              • R-type: ADD/SUB/SLL/SLT/SLTU/XOR/SRL/SRA/OR/AND  
//              • I-type: ADDI/ANDI/SLTI/SLTIU/XORI/ORI/SLLI/SRLI/SRAI
//              • Special: LUI/AUIPC (imm20/PC-relative)
//
//              Branch Instructions (8 total):
//              • Uncond: JAL/JALR (direct/indirect calls)
//              • Cond: BEQ/BNE/BLT/BGE/BLTU/BGEU (rs1 ? rs2)
//
// Features:
//  • 1-cycle ALU latency (combinatorial → 1 FF)
//  • Precise branch condition evaluation (signed/unsigned)
//  • Call/Return/Jump classification (ra usage detection)
//  • Dual branch ports (immediate + deferred D-cache fetch)
//  • Stall support (hold_i backpressure)
//
//==============================================================================

module riscv_exec (
    //==============================================================================
    // Common Instruction Interface (from riscv_issue)
    //==============================================================================
    input           clk_i,                      //!< System clock
    input           rst_i,                      //!< Synchronous reset
    
    input           opcode_valid_i,             //!< Valid dispatch
    input  [ 31:0]  opcode_opcode_i,            //!< Raw instruction
    input  [ 31:0]  opcode_pc_i,                //!< Current PC
    input           opcode_invalid_i,           //!< Illegal opcode (unused)
    input  [  4:0]  opcode_rd_idx_i,            //!< rd register index
    input  [  4:0]  opcode_ra_idx_i,            //!< rs1 register index  
    input  [  4:0]  opcode_rb_idx_i,            //!< rs2 register index
    input  [ 31:0]  opcode_ra_operand_i,        //!< rs1 operand value
    input  [ 31:0]  opcode_rb_operand_i,        //!< rs2 operand value
    input           hold_i,                     //!< Stall (backpressure)
    
    //==============================================================================
    // Writeback Interface (ALU result)
    //==============================================================================
    output [ 31:0]  writeback_value_o,          //!< ALU result
    
    //==============================================================================
    // Branch Interface (to riscv_fetch)
    //==============================================================================
    output          branch_request_o,           //!< Branch resolved (taken/ntaken)
    output          branch_is_taken_o,          //!< Branch taken
    output          branch_is_not_taken_o,      //!< Branch not taken  
    output [ 31:0]  branch_source_o,            //!< Branch source PC
    output          branch_is_call_o,           //!< Call detected (jal rd=ra)
    output          branch_is_ret_o,            //!< Return detected (jalr ra,0)
    output          branch_is_jmp_o,            //!< Jump detected (jal/jalr no ra)
    output [ 31:0]  branch_pc_o,                //!< Next PC
    
    // Deferred D-cache branch (speculative fetch)
    output          branch_d_request_o,         //!< Deferred branch request
    output [ 31:0]  branch_d_pc_o,              //!< Deferred branch target
    output [  1:0]  branch_d_priv_o             //!< Privilege level (unused)
);

//==============================================================================
// Includes
//==============================================================================
`include "riscv_defs.v"

//==============================================================================
// Immediate Generators (Combinatorial)
//==============================================================================
//! 5 immediate formats for RV32I EXEC instructions
reg [31:0] imm20_r;      //!< LUI/AUIPC: imm[31:12]||0
reg [31:0] imm12_r;      //!< I-type:    {sign[31:20], imm[11:0]}
reg [31:0] bimm_r;       //!< B-type:    imm[12|10:5|4:1|11]
reg [31:0] jimm20_r;     //!< JAL:       imm[20|10:1|11|19:12]
reg [4:0]  shamt_r;      //!< Shift:     imm[24:20] (shamt)

always @* begin
    imm20_r   = {opcode_opcode_i[31:12], 12'b0};                    // U-type
    imm12_r   = {{20{opcode_opcode_i[31]}}, opcode_opcode_i[31:20]}; // I-type  
    bimm_r    = {{19{opcode_opcode_i[31]}}, opcode_opcode_i[31],     // B-type
                 opcode_opcode_i[7], opcode_opcode_i[30:25], 
                 opcode_opcode_i[11:8], 1'b0};
    jimm20_r  = {{12{opcode_opcode_i[31]}}, opcode_opcode_i[19:12], // J-type
                 opcode_opcode_i[20], opcode_opcode_i[30:25], 
                 opcode_opcode_i[24:21], 1'b0};
    shamt_r   = opcode_opcode_i[24:20];                             // Shift
end

//==============================================================================
// ALU Dispatch Logic (22 instructions → 11 ALU ops)
//==============================================================================
//! Maps RV32I ALU instructions to canonical ALU operations
reg [3:0]  alu_func_r;       //!< ALU operation code
reg [31:0] alu_input_a_r;    //!< ALU operand A
reg [31:0] alu_input_b_r;    //!< ALU operand B

always @* begin
    alu_func_r    = `ALU_NONE;
    alu_input_a_r = 32'b0;
    alu_input_b_r = 32'b0;

    //==============================================================
    // R-type ALU Instructions (10 base + shift variants)
    //==============================================================
    if ((opcode_opcode_i & `INST_ADD_MASK)  == `INST_ADD) begin  // add
        alu_func_r    = `ALU_ADD; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = opcode_rb_operand_i;
    end
    else if ((opcode_opcode_i & `INST_AND_MASK)  == `INST_AND) begin  // and  
        alu_func_r    = `ALU_AND; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = opcode_rb_operand_i;
    end
    else if ((opcode_opcode_i & `INST_OR_MASK)   == `INST_OR) begin   // or
        alu_func_r    = `ALU_OR;  alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = opcode_rb_operand_i;
    end
    else if ((opcode_opcode_i & `INST_SLL_MASK)  == `INST_SLL) begin  // sll
        alu_func_r    = `ALU_SHIFTL; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = opcode_rb_operand_i;
    end
    else if ((opcode_opcode_i & `INST_SRA_MASK)  == `INST_SRA) begin  // sra
        alu_func_r    = `ALU_SHIFTR_ARITH; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = opcode_rb_operand_i;
    end
    else if ((opcode_opcode_i & `INST_SRL_MASK)  == `INST_SRL) begin  // srl
        alu_func_r    = `ALU_SHIFTR; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = opcode_rb_operand_i;
    end
    else if ((opcode_opcode_i & `INST_SUB_MASK)  == `INST_SUB) begin  // sub
        alu_func_r    = `ALU_SUB; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = opcode_rb_operand_i;
    end
    else if ((opcode_opcode_i & `INST_XOR_MASK)  == `INST_XOR) begin  // xor
        alu_func_r    = `ALU_XOR; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = opcode_rb_operand_i;
    end
    else if ((opcode_opcode_i & `INST_SLT_MASK)  == `INST_SLT) begin  // slt
        alu_func_r    = `ALU_LESS_THAN_SIGNED; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = opcode_rb_operand_i;
    end
    else if ((opcode_opcode_i & `INST_SLTU_MASK) == `INST_SLTU) begin // sltu
        alu_func_r    = `ALU_LESS_THAN; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = opcode_rb_operand_i;
    end
    
    //==============================================================
    // I-type ALU Instructions (12)
    //==============================================================
    else if ((opcode_opcode_i & `INST_ADDI_MASK)  == `INST_ADDI) begin  // addi
        alu_func_r    = `ALU_ADD; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = imm12_r;
    end
    else if ((opcode_opcode_i & `INST_ANDI_MASK)  == `INST_ANDI) begin  // andi
        alu_func_r    = `ALU_AND; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = imm12_r;
    end
    else if ((opcode_opcode_i & `INST_SLTI_MASK)  == `INST_SLTI) begin  // slti
        alu_func_r    = `ALU_LESS_THAN_SIGNED; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = imm12_r;
    end
    else if ((opcode_opcode_i & `INST_SLTIU_MASK) == `INST_SLTIU) begin // sltiu
        alu_func_r    = `ALU_LESS_THAN; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = imm12_r;
    end
    else if ((opcode_opcode_i & `INST_ORI_MASK)   == `INST_ORI) begin   // ori
        alu_func_r    = `ALU_OR;  alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = imm12_r;
    end
    else if ((opcode_opcode_i & `INST_XORI_MASK)  == `INST_XORI) begin  // xori
        alu_func_r    = `ALU_XOR; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = imm12_r;
    end
    else if ((opcode_opcode_i & `INST_SLLI_MASK)  == `INST_SLLI) begin  // slli
        alu_func_r    = `ALU_SHIFTL; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = {27'b0, shamt_r};
    end
    else if ((opcode_opcode_i & `INST_SRLI_MASK)  == `INST_SRLI) begin  // srli
        alu_func_r    = `ALU_SHIFTR; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = {27'b0, shamt_r};
    end
    else if ((opcode_opcode_i & `INST_SRAI_MASK)  == `INST_SRAI) begin  // srai
        alu_func_r    = `ALU_SHIFTR_ARITH; alu_input_a_r = opcode_ra_operand_i;
        alu_input_b_r = {27'b0, shamt_r};
    end
    
    //==============================================================
    // U-type & PC-relative (3)
    //==============================================================
    else if ((opcode_opcode_i & `INST_LUI_MASK)   == `INST_LUI) begin   // lui
        alu_input_a_r = imm20_r;  // bypass ALU
    end
    else if ((opcode_opcode_i & `INST_AUIPC_MASK) == `INST_AUIPC) begin // auipc
        alu_func_r    = `ALU_ADD; alu_input_a_r = opcode_pc_i;
        alu_input_b_r = imm20_r;
    end
    // JAL/JALR link (PC+4 in rd)
    else if (((opcode_opcode_i & `INST_JAL_MASK)  == `INST_JAL) || 
             ((opcode_opcode_i & `INST_JALR_MASK) == `INST_JALR)) begin
        alu_func_r    = `ALU_ADD; alu_input_a_r = opcode_pc_i;
        alu_input_b_r = 32'd4;
    end
end

//==============================================================================
// ALU Core Instantiation (Canonical 11-operation ALU)
//==============================================================================
wire [31:0] alu_p_w;  //!< ALU result
riscv_alu u_alu (
    .alu_op_i(alu_func_r),     //!< Operation from dispatch
    .alu_a_i(alu_input_a_r),   //!< Operand A
    .alu_b_i(alu_input_b_r),   //!< Operand B
    .alu_p_o(alu_p_w)          //!< 32-bit result
);

//==============================================================================
// ALU Result Pipeline Register
//==============================================================================
//! Single FF stage (combinatorial ALU → registered result)
reg [31:0] result_q;
always @(posedge clk_i or posedge rst_i) begin
    if (rst_i)
        result_q <= 32'b0;
    else if (~hold_i)  // Stall support
        result_q <= alu_p_w;
end
assign writeback_value_o = result_q;  //!< Forward to writeback stage

//==============================================================================
// Signed Comparison Functions (Branch Conditions)
//==============================================================================
//! Precise signed less-than (SLT/BLT) without overflow
function [0:0] less_than_signed;
    input  [31:0] x, y;
    reg   [31:0] v;
begin
    v = (x - y);
    // Signs differ → highest sign bit wins
    // Signs same → subtraction overflow bit
    if (x[31] != y[31])
        less_than_signed = x[31];
    else  
        less_than_signed = v[31];
end
endfunction

//! Signed greater-than (BGE) = !less_than(y,x) | equal
function [0:0] greater_than_signed;
    input  [31:0] x, y;
    reg   [31:0] v;
begin
    v = (y - x);
    if (x[31] != y[31])
        greater_than_signed = y[31];
    else
        greater_than_signed = v[31];
end
endfunction

//==============================================================================
// Branch Resolution Logic (8 control instructions)
//==============================================================================
//! Combinatorial branch condition + target computation
reg        branch_r;         //!< Branch instruction detected
reg        branch_taken_r;   //!< Condition true (taken)
reg [31:0] branch_target_r;  //!< Computed target address
reg        branch_call_r;    //!< Call (jal rd=ra)
reg        branch_ret_r;     //!< Return (jalr ra,0)  
reg        branch_jmp_r;     //!< Jump (neither call/return)

always @* begin
    branch_r       = 1'b0;
    branch_taken_r = 1'b0;
    branch_call_r  = 1'b0;
    branch_ret_r   = 1'b0;
    branch_jmp_r   = 1'b0;
    branch_target_r= opcode_pc_i + bimm_r;  // B-type default

    //==============================================================
    // Unconditional Branches (Always taken)
    //==============================================================
    if ((opcode_opcode_i & `INST_JAL_MASK) == `INST_JAL) begin  // jal
        branch_r        = 1'b1;
        branch_taken_r  = 1'b1;
        branch_target_r = opcode_pc_i + jimm20_r;  // J-type imm
        branch_call_r   = (opcode_rd_idx_i == 5'd1);  // rd=ra?
        branch_jmp_r    = 1'b1;
    end
    else if ((opcode_opcode_i & `INST_JALR_MASK) == `INST_JALR) begin // jalr
        branch_r        = 1'b1;
        branch_taken_r  = 1'b1;
        branch_target_r = opcode_ra_operand_i + imm12_r;  // rs1+imm12
        branch_target_r[0] = 1'b0;  // Clear LSB (instruction alignment)
        branch_ret_r    = (opcode_ra_idx_i == 5'd1 && imm12_r == 12'b0); // jalr ra,0
        branch_call_r   = ~branch_ret_r && (opcode_rd_idx_i == 5'd1);    // jalr x1,imm
        branch_jmp_r    = ~(branch_call_r | branch_ret_r);               // jalr xN,imm
    end
    
    //==============================================================
    // Conditional Branches (BEQ/BNE/BLT/BGE/BLTU/BGEU)
    //==============================================================
    else if ((opcode_opcode_i & `INST_BEQ_MASK)  == `INST_BEQ)  // beq
        branch_r = 1'b1, branch_taken_r = (opcode_ra_operand_i == opcode_rb_operand_i);
    else if ((opcode_opcode_i & `INST_BNE_MASK)  == `INST_BNE)  // bne
        branch_r = 1'b1, branch_taken_r = (opcode_ra_operand_i != opcode_rb_operand_i);
    else if ((opcode_opcode_i & `INST_BLT_MASK)  == `INST_BLT)  // blt (signed)
        branch_r = 1'b1, branch_taken_r = less_than_signed(opcode_ra_operand_i, opcode_rb_operand_i);
    else if ((opcode_opcode_i & `INST_BGE_MASK)  == `INST_BGE)  // bge (signed)  
        branch_r = 1'b1, branch_taken_r = greater_than_signed(opcode_ra_operand_i, opcode_rb_operand_i) | 
                                         (opcode_ra_operand_i == opcode_rb_operand_i);
    else if ((opcode_opcode_i & `INST_BLTU_MASK) == `INST_BLTU) // bltu (unsigned)
        branch_r = 1'b1, branch_taken_r = (opcode_ra_operand_i < opcode_rb_operand_i);
    else if ((opcode_opcode_i & `INST_BGEU_MASK) == `INST_BGEU) // bgeu (unsigned)
        branch_r = 1'b1, branch_taken_r = (opcode_ra_operand_i >= opcode_rb_operand_i);
end

//==============================================================================
// Branch Pipeline Registers
//==============================================================================
//! Register branch decision (1-cycle resolution latency)
reg        branch_taken_q;   reg        branch_ntaken_q;
reg [31:0] pc_x_q;           reg [31:0] pc_m_q; 
reg        branch_call_q;    reg        branch_ret_q;  reg        branch_jmp_q;

always @(posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        branch_taken_q  <= 1'b0;   branch_ntaken_q <= 1'b0;
        pc_x_q          <= 32'b0;  pc_m_q          <= 32'b0;
        branch_call_q   <= 1'b0;   branch_ret_q    <= 1'b0;  branch_jmp_q <= 1'b0;
    end
    else if (opcode_valid_i) begin
        branch_taken_q  <= branch_r && opcode_valid_i && branch_taken_r;
        branch_ntaken_q <= branch_r && opcode_valid_i && ~branch_taken_r;
        pc_x_q          <= branch_taken_r ? branch_target_r : opcode_pc_i + 32'd4;
        branch_call_q   <= branch_r && opcode_valid_i && branch_call_r;
        branch_ret_q    <= branch_r && opcode_valid_i && branch_ret_r;
        branch_jmp_q    <= branch_r && opcode_valid_i && branch_jmp_r;
        pc_m_q          <= opcode_pc_i;  // Branch source tracking
    end
end

//==============================================================================
// Branch Output Ports
//==============================================================================
assign branch_request_o     = branch_taken_q | branch_ntaken_q;     // Any resolution
assign branch_is_taken_o    = branch_taken_q;                      // Taken
assign branch_is_not_taken_o= branch_ntaken_q;                     // Not taken
assign branch_source_o      = pc_m_q;                              // Source PC  
assign branch_pc_o          = pc_x_q;                              // Next PC
assign branch_is_call_o     = branch_call_q;                       // Call (ra write)
assign branch_is_ret_o      = branch_ret_q;                        // Return (jalr ra,0)
assign branch_is_jmp_o      = branch_jmp_q;                        // Jump

// Deferred D-cache request (speculative fetch during branch)
assign branch_d_request_o   = (branch_r && opcode_valid_i && branch_taken_r);
assign branch_d_pc_o        = branch_target_r;
assign branch_d_priv_o      = 2'b0;  // User mode (don't care)

//==============================================================================
// EXEC Unit Coverage Summary
//==============================================================================
// ALU Instructions: 22 total (100% RV32I EXEC coverage)
// ├─ R-type (10): ADD/SUB/SLL/SLT/SLTU/XOR/SRL/SRA/OR/AND
// ├─ I-type (12): ADDI/*I/SLLI/SRLI/SRAI + LUI/AUIPC  
// └─ Link (2):   JAL/JALR PC+4 → rd (ra typically)
//
// Branch Instructions: 8 total (100% RV32I control flow)
// ├─ Uncond (2): JAL (direct), JALR (indirect)  
// └─ Cond (6):   BEQ/BNE/BLT/BGE/BLTU/BGEU
//
// Latency: 1 cycle (dispatch → WB) for ALU, 2 cycles for branch resolution
//==============================================================================

endmodule // riscv_exec
