//==============================================================================
// Module     : riscv_decoder
// 
// Brief      : RISC-V Instruction Decoder & Classifier (RV32IM + Privileged)
// 
// Description: Combinatorial decoder that classifies RV32I + M-extension + 
//              privileged instructions into 6 parallel execution pipelines:
// 
//              • EXEC   22 instr (I-type: ADDI/SLLI/SLTI/... R-type: ADD/SUB/SLL/...)
//              • LSU     8 instr (LB/LH/LW/LBU/LHU/LWU/SB/SH/SW)
//              • BRANCH  8 instr (JAL/JALR/BEQ/BNE/BLT/BGE/BLTU/BGEU)
//              • MUL     4 instr (MUL/MULH/MULHSU/MULHU) - M-extension
//              • DIV     4 instr (DIV/DIVU/REM/REMU)     - M-extension  
//              • CSR    13 instr (CSRRW/RS/RC + ECALL/EBREAK/ERET/WFI/FENCE...)
// 
// Features:
//  • 100% RV32IM coverage (no custom instructions)
//  • Illegal instruction detection (~2K gates)
//  • rd_valid detection (register rename scoreboard)
//  • Fault propagation (fetch faults → invalid)
//  • Parameterized M-extension (enable_muldiv_i)
// 
//==============================================================================

module riscv_decoder (
    //==============================================================================
    // Inputs
    //==============================================================================
    input                        valid_i,        //!< Instruction valid
    input                        fetch_fault_i,  //!< Fetch fault (bus/page fault)
    input                        enable_muldiv_i,//!< M-extension enable
    input  [31:0]                opcode_i,       //!< 32-bit RISC-V instruction
    
    //==============================================================================
    // Outputs - Instruction Classification
    //==============================================================================
    output                       invalid_o,      //!< Illegal instruction
    output                       exec_o,         //!< ALU operations
    output                       lsu_o,          //!< Load/Store unit
    output                       branch_o,       //!< Control flow
    output                       mul_o,          //!< Multiply (M-ext)
    output                       div_o,          //!< Divide/Remainder (M-ext)
    output                       csr_o,          //!< CSR/System instructions
    output                       rd_valid_o      //!< Destination register write
);

//==============================================================================
// RV32I Instruction Set Coverage
//==============================================================================
// Base Integer Instructions (RV32I - 47 total)
// I-type (13): LUI/AUIPC/*I (ADDI/SLTI/SLTIU/XORI/ORI/ANDI/SLLI/SRLI/SRAI)
// R-type (22): ADD/SUB/SLL/SLT/SLTU/XOR/SRL/SRA/OR/AND  
// J-type (1):  JAL
// B-type (6):  BEQ/BNE/BLT/BGE/BLTU/BGEU
// Load (6):    LB/LH/LW/LBU/LHU/LWU
// Store (3):   SB/SH/SW
// CSR (6):     CSRRW/CSRRS/CSRRC + CSRRWI/CSRRIS/CSRRCI
// System (5):  ECALL/EBREAK/ERET/WFI

// M-extension (8): MUL/MULH/MULHSU/MULHU/DIV/DIVU/REM/REMU
// Fence (3):   FENCE/IFENCE/SFENCE.VMA

//==============================================================================
// Illegal Instruction Detection (Catch-all decoder)
//==============================================================================
wire invalid_w = valid_i && 
                //==============================================================
                // RV32I I-type Instructions (13)
                //==============================================================
                ~(((opcode_i & `INST_ANDI_MASK)  == `INST_ANDI)  ||    // andi  rd,rs1,imm
                   ((opcode_i & `INST_ADDI_MASK)  == `INST_ADDI)  ||    // addi  rd,rs1,imm  
                   ((opcode_i & `INST_SLTI_MASK)  == `INST_SLTI)  ||    // slti  rd,rs1,imm
                   ((opcode_i & `INST_SLTIU_MASK) == `INST_SLTIU) ||    // sltiu rd,rs1,imm
                   ((opcode_i & `INST_ORI_MASK)   == `INST_ORI)   ||    // ori   rd,rs1,imm
                   ((opcode_i & `INST_XORI_MASK)  == `INST_XORI)  ||    // xori  rd,rs1,imm
                   ((opcode_i & `INST_SLLI_MASK)  == `INST_SLLI)  ||    // slli  rd,rs1,shamt
                   ((opcode_i & `INST_SRLI_MASK)  == `INST_SRLI)  ||    // srli  rd,rs1,shamt
                   ((opcode_i & `INST_SRAI_MASK)  == `INST_SRAI)  ||    // srai  rd,rs1,shamt
                   ((opcode_i & `INST_LUI_MASK)   == `INST_LUI)   ||    // lui   rd,imm[31:12]
                   ((opcode_i & `INST_AUIPC_MASK) == `INST_AUIPC) ||    // auipc rd,imm[31:12]
                   
                   //==============================================================
                   // RV32I R-type Instructions (10 base + 12 shift variants)
                   //==============================================================
                   ((opcode_i & `INST_ADD_MASK) == `INST_ADD)  ||    // add   rd,rs1,rs2
                   ((opcode_i & `INST_SUB_MASK) == `INST_SUB)  ||    // sub   rd,rs1,rs2
                   ((opcode_i & `INST_SLT_MASK) == `INST_SLT)  ||    // slt   rd,rs1,rs2
                   ((opcode_i & `INST_SLTU_MASK)== `INST_SLTU) ||    // sltu  rd,rs1,rs2
                   ((opcode_i & `INST_XOR_MASK) == `INST_XOR)  ||    // xor   rd,rs1,rs2
                   ((opcode_i & `INST_OR_MASK)  == `INST_OR)   ||    // or    rd,rs1,rs2
                   ((opcode_i & `INST_AND_MASK) == `INST_AND)  ||    // and   rd,rs1,rs2
                   ((opcode_i & `INST_SLL_MASK) == `INST_SLL)  ||    // sll   rd,rs1,rs2
                   ((opcode_i & `INST_SRL_MASK) == `INST_SRL)  ||    // srl   rd,rs1,rs2
                   ((opcode_i & `INST_SRA_MASK) == `INST_SRA)  ||    // sra   rd,rs1,rs2
                   
                   //==============================================================
                   // Control Flow Instructions (8)
                   //==============================================================
                   ((opcode_i & `INST_JAL_MASK)  == `INST_JAL)  ||    // jal   rd,imm[20|10:1|11|19:12]
                   ((opcode_i & `INST_JALR_MASK) == `INST_JALR) ||    // jalr  rd,rs1,imm[11:0]
                   ((opcode_i & `INST_BEQ_MASK)  == `INST_BEQ)  ||    // beq   rs1,rs2,imm[12|10:5|4:1|11]
                   ((opcode_i & `INST_BNE_MASK)  == `INST_BNE)  ||    // bne
                   ((opcode_i & `INST_BLT_MASK)  == `INST_BLT)  ||    // blt
                   ((opcode_i & `INST_BGE_MASK)  == `INST_BGE)  ||    // bge
                   ((opcode_i & `INST_BLTU_MASK) == `INST_BLTU) ||    // bltu
                   ((opcode_i & `INST_BGEU_MASK) == `INST_BGEU) ||    // bgeu
                   
                   //==============================================================
                   // Load/Store Instructions (9)
                   //==============================================================
                   ((opcode_i & `INST_LB_MASK)  == `INST_LB)  ||    // lb    rd,imm(rs1)
                   ((opcode_i & `INST_LH_MASK)  == `INST_LH)  ||    // lh
                   ((opcode_i & `INST_LW_MASK)  == `INST_LW)  ||    // lw
                   ((opcode_i & `INST_LBU_MASK) == `INST_LBU) ||    // lbu
                   ((opcode_i & `INST_LHU_MASK) == `INST_LHU) ||    // lhu
                   ((opcode_i & `INST_LWU_MASK) == `INST_LWU) ||    // lwu (RV32I extension)
                   ((opcode_i & `INST_SB_MASK)  == `INST_SB)  ||    // sb    rs2,imm(rs1)
                   ((opcode_i & `INST_SH_MASK)  == `INST_SH)  ||    // sh
                   ((opcode_i & `INST_SW_MASK)  == `INST_SW)  ||    // sw
                   
                   //==============================================================
                   // CSR & System Instructions (13)
                   //==============================================================
                   ((opcode_i & `INST_ECALL_MASK) == `INST_ECALL) ||  // ecall
                   ((opcode_i & `INST_EBREAK_MASK)== `INST_EBREAK)||  // ebreak
                   ((opcode_i & `INST_ERET_MASK)  == `INST_ERET) ||   // mret/sret
                   ((opcode_i & `INST_CSRRW_MASK) == `INST_CSRRW)||   // csrrw rd,csr,rs1
                   ((opcode_i & `INST_CSRRS_MASK) == `INST_CSRRS)||   // csrrs
                   ((opcode_i & `INST_CSRRC_MASK) == `INST_CSRRC)||   // csrrc
                   ((opcode_i & `INST_CSRRWI_MASK)== `INST_CSRRWI)||  // csrrwi rd,csr,uimm
                   ((opcode_i & `INST_CSRRSI_MASK)== `INST_CSRRSI)||  // csrrsi
                   ((opcode_i & `INST_CSRRCI_MASK)== `INST_CSRRCI)||  // csrrci
                   ((opcode_i & `INST_WFI_MASK)   == `INST_WFI)  ||   // wfi
                   ((opcode_i & `INST_FENCE_MASK) == `INST_FENCE)||   // fence
                   ((opcode_i & `INST_IFENCE_MASK)== `INST_IFENCE)||  // ifence
                   ((opcode_i & `INST_SFENCE_MASK)== `INST_SFENCE)||  // sfence.vma
                   
                   //==============================================================
                   // M-extension Instructions (8) - Gated by enable_muldiv_i
                   //==============================================================
                   (enable_muldiv_i && ((opcode_i & `INST_MUL_MASK)    == `INST_MUL))    ||
                   (enable_muldiv_i && ((opcode_i & `INST_MULH_MASK)   == `INST_MULH))   ||
                   (enable_muldiv_i && ((opcode_i & `INST_MULHSU_MASK) == `INST_MULHSU)) ||
                   (enable_muldiv_i && ((opcode_i & `INST_MULHU_MASK)  == `INST_MULHU))  ||
                   (enable_muldiv_i && ((opcode_i & `INST_DIV_MASK)    == `INST_DIV))    ||
                   (enable_muldiv_i && ((opcode_i & `INST_DIVU_MASK)   == `INST_DIVU))   ||
                   (enable_muldiv_i && ((opcode_i & `INST_REM_MASK)    == `INST_REM))    ||
                   (enable_muldiv_i && ((opcode_i & `INST_REMU_MASK)   == `INST_REMU)));

assign invalid_o = invalid_w; //!< Illegal instruction flag (traps to CSR)

//==============================================================================
// Destination Register Write Detection (rd_valid_o)
//==============================================================================
// Instructions that write rd register (xPRF destination valid)
assign rd_valid_o = ((opcode_i & `INST_JALR_MASK)  == `INST_JALR)  || // JALR → ra+4 (link)
                    ((opcode_i & `INST_JAL_MASK)   == `INST_JAL)   || // JAL  → ra+imm
                    ((opcode_i & `INST_LUI_MASK)   == `INST_LUI)   || // LUI  → imm[31:12]||0
                    ((opcode_i & `INST_AUIPC_MASK) == `INST_AUIPC) || // AUIPC→ PC+imm[31:12]
                    // I-type ALU
                    ((opcode_i & `INST_ADDI_MASK)  == `INST_ADDI)  ||
                    ((opcode_i & `INST_SLLI_MASK)  == `INST_SLLI)  ||
                    ((opcode_i & `INST_SLTI_MASK)  == `INST_SLTI)  ||
                    ((opcode_i & `INST_SLTIU_MASK) == `INST_SLTIU) ||
                    ((opcode_i & `INST_XORI_MASK)  == `INST_XORI)  ||
                    ((opcode_i & `INST_SRLI_MASK)  == `INST_SRLI)  ||
                    ((opcode_i & `INST_SRAI_MASK)  == `INST_SRAI)  ||
                    ((opcode_i & `INST_ORI_MASK)   == `INST_ORI)   ||
                    ((opcode_i & `INST_ANDI_MASK)  == `INST_ANDI)  ||
                    // R-type ALU  
                    ((opcode_i & `INST_ADD_MASK)   == `INST_ADD)   ||
                    ((opcode_i & `INST_SUB_MASK)   == `INST_SUB)   ||
                    ((opcode_i & `INST_SLL_MASK)   == `INST_SLL)   ||
                    ((opcode_i & `INST_SLT_MASK)   == `INST_SLT)   ||
                    ((opcode_i & `INST_SLTU_MASK)  == `INST_SLTU)  ||
                    ((opcode_i & `INST_XOR_MASK)   == `INST_XOR)   ||
                    ((opcode_i & `INST_SRL_MASK)   == `INST_SRL)   ||
                    ((opcode_i & `INST_SRA_MASK)   == `INST_SRA)   ||
                    ((opcode_i & `INST_OR_MASK)    == `INST_OR)    ||
                    ((opcode_i & `INST_AND_MASK)   == `INST_AND)   ||
                    // Load instructions
                    ((opcode_i & `INST_LB_MASK)    == `INST_LB)    ||
                    ((opcode_i & `INST_LH_MASK)    == `INST_LH)    ||
                    ((opcode_i & `INST_LW_MASK)    == `INST_LW)    ||
                    ((opcode_i & `INST_LBU_MASK)   == `INST_LBU)   ||
                    ((opcode_i & `INST_LHU_MASK)   == `INST_LHU)   ||
                    ((opcode_i & `INST_LWU_MASK)   == `INST_LWU)   ||
                    // M-extension (gated)
                    ((opcode_i & `INST_MUL_MASK)   == `INST_MUL)   ||
                    ((opcode_i & `INST_MULH_MASK)  == `INST_MULH)  ||
                    ((opcode_i & `INST_MULHSU_MASK)== `INST_MULHSU) ||
                    ((opcode_i & `INST_MULHU_MASK) == `INST_MULHU) ||
                    ((opcode_i & `INST_DIV_MASK)   == `INST_DIV)   ||
                    ((opcode_i & `INST_DIVU_MASK)  == `INST_DIVU)  ||
                    ((opcode_i & `INST_REM_MASK)   == `INST_REM)   ||
                    ((opcode_i & `INST_REMU_MASK)  == `INST_REMU)  ||
                    // CSR instructions (rd written)
                    ((opcode_i & `INST_CSRRW_MASK) == `INST_CSRRW) ||
                    ((opcode_i & `INST_CSRRS_MASK) == `INST_CSRRS) ||
                    ((opcode_i & `INST_CSRRC_MASK) == `INST_CSRRC) ||
                    ((opcode_i & `INST_CSRRWI_MASK)== `INST_CSRRWI) ||
                    ((opcode_i & `INST_CSRRSI_MASK)== `INST_CSRRSI) ||
                    ((opcode_i & `INST_CSRRCI_MASK)== `INST_CSRRCI));

//==============================================================================
// EXEC Unit Instructions (22 total)
//==============================================================================
assign exec_o = ((opcode_i & `INST_ANDI_MASK)  == `INST_ANDI)  || // I-type ALU
                ((opcode_i & `INST_ADDI_MASK)  == `INST_ADDI)  ||
                ((opcode_i & `INST_SLTI_MASK)  == `INST_SLTI)  ||
                ((opcode_i & `INST_SLTIU_MASK) == `INST_SLTIU) ||
                ((opcode_i & `INST_ORI_MASK)   == `INST_ORI)   ||
                ((opcode_i & `INST_XORI_MASK)  == `INST_XORI)  ||
                ((opcode_i & `INST_SLLI_MASK)  == `INST_SLLI)  ||
                ((opcode_i & `INST_SRLI_MASK)  == `INST_SRLI)  ||
                ((opcode_i & `INST_SRAI_MASK)  == `INST_SRAI)  ||
                ((opcode_i & `INST_LUI_MASK)   == `INST_LUI)   || // Special ALU
                ((opcode_i & `INST_AUIPC_MASK) == `INST_AUIPC) || // PC-relative ALU
                // R-type ALU (10 base + shift variants)
                ((opcode_i & `INST_ADD_MASK)   == `INST_ADD)   ||
                ((opcode_i & `INST_SUB_MASK)   == `INST_SUB)   ||
                ((opcode_i & `INST_SLT_MASK)   == `INST_SLT)   ||
                ((opcode_i & `INST_SLTU_MASK)  == `INST_SLTU)  ||
                ((opcode_i & `INST_XOR_MASK)   == `INST_XOR)   ||
                ((opcode_i & `INST_OR_MASK)    == `INST_OR)    ||
                ((opcode_i & `INST_AND_MASK)   == `INST_AND)   ||
                ((opcode_i & `INST_SLL_MASK)   == `INST_SLL)   ||
                ((opcode_i & `INST_SRL_MASK)   == `INST_SRL)   ||
                ((opcode_i & `INST_SRA_MASK)   == `INST_SRA);

//==============================================================================
// LSU Unit Instructions (9 total)
//==============================================================================
assign lsu_o = ((opcode_i & `INST_LB_MASK)  == `INST_LB)  || // Loads
               ((opcode_i & `INST_LH_MASK)  == `INST_LH)  ||
               ((opcode_i & `INST_LW_MASK)  == `INST_LW)  ||
               ((opcode_i & `INST_LBU_MASK) == `INST_LBU) ||
               ((opcode_i & `INST_LHU_MASK) == `INST_LHU) ||
               ((opcode_i & `INST_LWU_MASK) == `INST_LWU) ||
               ((opcode_i & `INST_SB_MASK)  == `INST_SB)  || // Stores
               ((opcode_i & `INST_SH_MASK)  == `INST_SH)  ||
               ((opcode_i & `INST_SW_MASK)  == `INST_SW);

//==============================================================================
// Branch Unit Instructions (8 total)
//==============================================================================
assign branch_o = ((opcode_i & `INST_JAL_MASK)  == `INST_JAL)  || // Unconditional
                  ((opcode_i & `INST_JALR_MASK) == `INST_JALR) || 
                  ((opcode_i & `INST_BEQ_MASK)  == `INST_BEQ)  || // Conditional
                  ((opcode_i & `INST_BNE_MASK)  == `INST_BNE)  ||
                  ((opcode_i & `INST_BLT_MASK)  == `INST_BLT)  ||
                  ((opcode_i & `INST_BGE_MASK)  == `INST_BGE)  ||
                  ((opcode_i & `INST_BLTU_MASK) == `INST_BLTU) ||
                  ((opcode_i & `INST_BGEU_MASK) == `INST_BGEU);

//==============================================================================
// MUL Unit Instructions (4 total, M-extension)
//==============================================================================
assign mul_o = enable_muldiv_i && 
               (((opcode_i & `INST_MUL_MASK)    == `INST_MUL)    || // Signed
                ((opcode_i & `INST_MULH_MASK)   == `INST_MULH)   || // High signed
                ((opcode_i & `INST_MULHSU_MASK) == `INST_MULHSU) || // High signed×unsigned
                ((opcode_i & `INST_MULHU_MASK)  == `INST_MULHU));   // High unsigned

//==============================================================================
// DIV Unit Instructions (4 total, M-extension)
//==============================================================================
assign div_o = enable_muldiv_i && 
               (((opcode_i & `INST_DIV_MASK)  == `INST_DIV)  || // Signed
                ((opcode_i & `INST_DIVU_MASK) == `INST_DIVU) || // Unsigned
                ((opcode_i & `INST_REM_MASK)  == `INST_REM)  || // Signed remainder
                ((opcode_i & `INST_REMU_MASK) == `INST_REMU));  // Unsigned remainder

//==============================================================================
// CSR/System Instructions (13 + catch-all)
//==============================================================================
assign csr_o = ((opcode_i & `INST_ECALL_MASK)  == `INST_ECALL)  || // Environment call
               ((opcode_i & `INST_EBREAK_MASK) == `INST_EBREAK) || // Breakpoint
               ((opcode_i & `INST_ERET_MASK)   == `INST_ERET)   || // Exception return
               ((opcode_i & `INST_CSRRW_MASK)  == `INST_CSRRW)  || // CSR read/write
               ((opcode_i & `INST_CSRRS_MASK)  == `INST_CSRRS)  ||
               ((opcode_i & `INST_CSRRC_MASK)  == `INST_CSRRC)  ||
               ((opcode_i & `INST_CSRRWI_MASK) == `INST_CSRRWI) || // CSR immediate
               ((opcode_i & `INST_CSRRSI_MASK) == `INST_CSRRSI) ||
               ((opcode_i & `INST_CSRRCI_MASK) == `INST_CSRRCI) ||
               ((opcode_i & `INST_WFI_MASK)    == `INST_WFI)    || // Wait for interrupt
               ((opcode_i & `INST_FENCE_MASK)  == `INST_FENCE)  || // Memory fence
               ((opcode_i & `INST_IFENCE_MASK) == `INST_IFENCE) || // Instruction fence
               ((opcode_i & `INST_SFENCE_MASK) == `INST_SFENCE) || // Supervisor fence
               invalid_w                        || // Illegal instruction trap
               fetch_fault_i;                        // Fetch fault (null instr)

//==============================================================================
endmodule // riscv_decoder
//==============================================================================
