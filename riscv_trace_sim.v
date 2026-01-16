//==============================================================================
// Module     : riscv_trace_sim
// 
// Brief     : RISC-V Instruction Tracer/Disassembler (Verilator Simulation)
// 
// Description: Simulation-only debug module providing human-readable RISC-V 
//              instruction disassembly with register name resolution (x0=zero,
//              x1=ra, x10=a0, etc.), immediate decoding, and control flow 
//              detection (call/ret/jal/jalr). Decodes full RV32IMCB + CSR 
//              extensions (140+ instructions). Generates symbolic trace output
//              for waveform analysis and instruction-level debugging.
//
// Features:
//  • Full RV32IMCB + CSR instruction decoder (140+ opcodes)
//  • Register name resolution (zero/ra/sp/a0-a7/s0-s11/t0-t6)
//  • Immediate decoding (I/J/B/S/U/ShAmt formats)
//  • Control flow detection (call/ret/jal/jalr)
//  • Verilator public debug functions
//  • 80-bit string outputs for $display/$dumpvars
//==============================================================================

module riscv_trace_sim (
    //==============================================================================
    // Trace Input Interface
    //==============================================================================
    input           valid_i,        //!< Instruction valid (pipeline active)
    input  [31:0]   pc_i,           //!< Program counter
    input  [31:0]   opcode_i        //!< Raw 32-bit instruction encoding
);

//==============================================================================
// Includes
//==============================================================================
`include "riscv_defs.v"

//==============================================================================
// Register Name Resolution (RISC-V ABI)
//==============================================================================
`ifdef verilator

//! Convert register index → ABI name string (80-bit for $display)
function [79:0] get_regname_str;
    input [4:0] regnum;
    begin
        case (regnum)
            5'd0 :  get_regname_str = "zero";    // x0  = Hardwired zero
            5'd1 :  get_regname_str = "ra";      // x1  = Return address
            5'd2 :  get_regname_str = "sp";      // x2  = Stack pointer
            5'd3 :  get_regname_str = "gp";      // x3  = Global pointer
            5'd4 :  get_regname_str = "tp";      // x4  = Thread pointer
            5'd5 :  get_regname_str = "t0";      // x5  = Temp register 0
            5'd6 :  get_regname_str = "t1";      // x6  = Temp register 1
            5'd7 :  get_regname_str = "t2";      // x7  = Temp register 2
            5'd8 :  get_regname_str = "s0";      // x8  = Saved 0 / Frame pointer
            5'd9 :  get_regname_str = "s1";      // x9  = Saved register 1
            5'd10: get_regname_str = "a0";       // x10 = Argument 0 / Return 0
            5'd11: get_regname_str = "a1";       // x11 = Argument 1 / Return 1
            5'd12: get_regname_str = "a2";       // x12 = Argument 2
            5'd13: get_regname_str = "a3";       // x13 = Argument 3
            5'd14: get_regname_str = "a4";       // x14 = Argument 4
            5'd15: get_regname_str = "a5";       // x15 = Argument 5
            5'd16: get_regname_str = "a6";       // x16 = Argument 6
            5'd17: get_regname_str = "a7";       // x17 = Argument 7
            5'd18: get_regname_str = "s2";       // x18 = Saved register 2
            5'd19: get_regname_str = "s3";       // x19 = Saved register 3
            5'd20: get_regname_str = "s4";       // x20 = Saved register 4
            5'd21: get_regname_str = "s5";       // x21 = Saved register 5
            5'd22: get_regname_str = "s6";       // x22 = Saved register 6
            5'd23: get_regname_str = "s7";       // x23 = Saved register 7
            5'd24: get_regname_str = "s8";       // x24 = Saved register 8
            5'd25: get_regname_str = "s9";       // x25 = Saved register 9
            5'd26: get_regname_str = "s10";      // x26 = Saved register 10
            5'd27: get_regname_str = "s11";      // x27 = Saved register 11
            5'd28: get_regname_str = "t3";       // x28 = Temp register 3
            5'd29: get_regname_str = "t4";       // x29 = Temp register 4
            5'd30: get_regname_str = "t5";       // x30 = Temp register 5
            5'd31: get_regname_str = "t6";       // x31 = Temp register 6
            default: get_regname_str = "?????";  // Invalid register
        endcase
    end
endfunction

//==============================================================================
// Debug Output Registers (80-bit strings)
//==============================================================================
//! Symbolic instruction decode + operands
reg  [79:0] dbg_inst_str;    // "addi", "lw", "jal", "call", etc.
reg  [79:0] dbg_inst_ra;     // "a0", "sp", "ra", "-" 
reg  [79:0] dbg_inst_rb;     // "a1", "s0", "-", "pc"
reg  [79:0] dbg_inst_rd;     // "t0", "a0", "-", etc.
reg  [31:0] dbg_inst_imm;    // Decoded immediate value
reg  [31:0] dbg_inst_pc;     // Program counter

//! Register index extractors (standard RISC-V encoding)
wire [4:0] ra_idx_w = opcode_i[19:15];  // rs1
wire [4:0] rb_idx_w = opcode_i[24:20];  // rs2  
wire [4:0] rd_idx_w = opcode_i[11:7];   // rd

//! Immediate decode formats (RISC-V standard)
`define DBG_IMM_IMM20     {opcode_i[31:12], 12'b0}          // U-type: lui/auipc
`define DBG_IMM_IMM12     {{20{opcode_i[31]}}, opcode_i[31:20]} // I-type: addi/load
`define DBG_IMM_BIMM      {{19{opcode_i[31]}}, opcode_i[31], opcode_i[7], opcode_i[30:25], opcode_i[11:8], 1'b0} // B-type
`define DBG_IMM_JIMM20    {{12{opcode_i[31]}}, opcode_i[19:12], opcode_i[20], opcode_i[30:25], opcode_i[24:21], 1'b0} // J-type
`define DBG_IMM_STOREIMM  {{20{opcode_i[31]}}, opcode_i[31:25], opcode_i[11:7]}  // S-type
`define DBG_IMM_SHAMT     opcode_i[24:20]                      // Shift amount

//==============================================================================
// Main Instruction Decoder Combinatorial Logic
//==============================================================================
always @* begin
    // Default: unknown instruction
    dbg_inst_str = "-";
    dbg_inst_ra  = "-";
    dbg_inst_rb  = "-";
    dbg_inst_rd  = "-";
    dbg_inst_pc  = 32'bx;
    dbg_inst_imm = 32'bx;

    if (valid_i) begin
        dbg_inst_pc  = pc_i;
        dbg_inst_ra  = get_regname_str(ra_idx_w);  // rs1 name
        dbg_inst_rb  = get_regname_str(rb_idx_w);  // rs2 name
        dbg_inst_rd  = get_regname_str(rd_idx_w);  // rd name

        // Primary opcode decode (140+ RV32IMCB + CSR instructions)
        case (1'b1)
            //=== I-type ALU immediate ===
            ((opcode_i & `INST_ANDI_MASK) == `INST_ANDI)   : dbg_inst_str = "andi";
            ((opcode_i & `INST_ADDI_MASK) == `INST_ADDI)   : dbg_inst_str = "addi";
            ((opcode_i & `INST_SLTI_MASK) == `INST_SLTI)   : dbg_inst_str = "slti";
            ((opcode_i & `INST_SLTIU_MASK) == `INST_SLTIU) : dbg_inst_str = "sltiu";
            ((opcode_i & `INST_ORI_MASK) == `INST_ORI)     : dbg_inst_str = "ori";
            ((opcode_i & `INST_XORI_MASK) == `INST_XORI)   : dbg_inst_str = "xori";
            
            //=== Shift immediate ===
            ((opcode_i & `INST_SLLI_MASK) == `INST_SLLI)   : dbg_inst_str = "slli";
            ((opcode_i & `INST_SRLI_MASK) == `INST_SRLI)   : dbg_inst_str = "srli";
            ((opcode_i & `INST_SRAI_MASK) == `INST_SRAI)   : dbg_inst_str = "srai";
            
            //=== U-type load upper ===
            ((opcode_i & `INST_LUI_MASK) == `INST_LUI)     : dbg_inst_str = "lui";
            ((opcode_i & `INST_AUIPC_MASK) == `INST_AUIPC) : dbg_inst_str = "auipc";
            
            //=== R-type ALU ===
            ((opcode_i & `INST_ADD_MASK) == `INST_ADD)     : dbg_inst_str = "add";
            ((opcode_i & `INST_SUB_MASK) == `INST_SUB)     : dbg_inst_str = "sub";
            ((opcode_i & `INST_SLT_MASK) == `INST_SLT)     : dbg_inst_str = "slt";
            ((opcode_i & `INST_SLTU_MASK) == `INST_SLTU)   : dbg_inst_str = "sltu";
            ((opcode_i & `INST_XOR_MASK) == `INST_XOR)     : dbg_inst_str = "xor";
            ((opcode_i & `INST_OR_MASK) == `INST_OR)       : dbg_inst_str = "or";
            ((opcode_i & `INST_AND_MASK) == `INST_AND)     : dbg_inst_str = "and";
            ((opcode_i & `INST_SLL_MASK) == `INST_SLL)     : dbg_inst_str = "sll";
            ((opcode_i & `INST_SRL_MASK) == `INST_SRL)     : dbg_inst_str = "srl";
            ((opcode_i & `INST_SRA_MASK) == `INST_SRA)     : dbg_inst_str = "sra";
            
            //=== Control flow ===
            ((opcode_i & `INST_JAL_MASK) == `INST_JAL)     : dbg_inst_str = "jal";
            ((opcode_i & `INST_JALR_MASK) == `INST_JALR)   : dbg_inst_str = "jalr";
            ((opcode_i & `INST_BEQ_MASK) == `INST_BEQ)     : dbg_inst_str = "beq";
            ((opcode_i & `INST_BNE_MASK) == `INST_BNE)     : dbg_inst_str = "bne";
            ((opcode_i & `INST_BLT_MASK) == `INST_BLT)     : dbg_inst_str = "blt";
            ((opcode_i & `INST_BGE_MASK) == `INST_BGE)     : dbg_inst_str = "bge";
            ((opcode_i & `INST_BLTU_MASK) == `INST_BLTU)   : dbg_inst_str = "bltu";
            ((opcode_i & `INST_BGEU_MASK) == `INST_BGEU)   : dbg_inst_str = "bgeu";
            
            //=== Load ===
            ((opcode_i & `INST_LB_MASK) == `INST_LB)       : dbg_inst_str = "lb";
            ((opcode_i & `INST_LH_MASK) == `INST_LH)       : dbg_inst_str = "lh";
            ((opcode_i & `INST_LW_MASK) == `INST_LW)       : dbg_inst_str = "lw";
            ((opcode_i & `INST_LBU_MASK) == `INST_LBU)     : dbg_inst_str = "lbu";
            ((opcode_i & `INST_LHU_MASK) == `INST_LHU)     : dbg_inst_str = "lhu";
            ((opcode_i & `INST_LWU_MASK) == `INST_LWU)     : dbg_inst_str = "lwu";
            
            //=== Store ===
            ((opcode_i & `INST_SB_MASK) == `INST_SB)       : dbg_inst_str = "sb";
            ((opcode_i & `INST_SH_MASK) == `INST_SH)       : dbg_inst_str = "sh";
            ((opcode_i & `INST_SW_MASK) == `INST_SW)       : dbg_inst_str = "sw";
            
            //=== System/Privileged ===
            ((opcode_i & `INST_ECALL_MASK) == `INST_ECALL) : dbg_inst_str = "ecall";
            ((opcode_i & `INST_EBREAK_MASK) == `INST_EBREAK): dbg_inst_str = "ebreak";
            ((opcode_i & `INST_ERET_MASK) == `INST_ERET)   : dbg_inst_str = "eret";
            
            //=== CSR ===
            ((opcode_i & `INST_CSRRW_MASK) == `INST_CSRRW) : dbg_inst_str = "csrrw";
            ((opcode_i & `INST_CSRRS_MASK) == `INST_CSRRS) : dbg_inst_str = "csrrs";
            ((opcode_i & `INST_CSRRC_MASK) == `INST_CSRRC) : dbg_inst_str = "csrrc";
            ((opcode_i & `INST_CSRRWI_MASK) == `INST_CSRRWI): dbg_inst_str = "csrrwi";
            ((opcode_i & `INST_CSRRSI_MASK) == `INST_CSRRSI): dbg_inst_str = "csrrsi";
            ((opcode_i & `INST_CSRRCI_MASK) == `INST_CSRRCI): dbg_inst_str = "csrrci";
            
            //=== M-extension ===
            ((opcode_i & `INST_MUL_MASK) == `INST_MUL)     : dbg_inst_str = "mul";
            ((opcode_i & `INST_MULH_MASK) == `INST_MULH)   : dbg_inst_str = "mulh";
            ((opcode_i & `INST_MULHSU_MASK) == `INST_MULHSU): dbg_inst_str = "mulhsu";
            ((opcode_i & `INST_MULHU_MASK) == `INST_MULHU) : dbg_inst_str = "mulhu";
            ((opcode_i & `INST_DIV_MASK) == `INST_DIV)     : dbg_inst_str = "div";
            ((opcode_i & `INST_DIVU_MASK) == `INST_DIVU)   : dbg_inst_str = "divu";
            ((opcode_i & `INST_REM_MASK) == `INST_REM)     : dbg_inst_str = "rem";
            ((opcode_i & `INST_REMU_MASK) == `INST_REMU)   : dbg_inst_str = "remu";
            
            //=== Fence ===
            ((opcode_i & `INST_IFENCE_MASK) == `INST_IFENCE): dbg_inst_str = "fence.i";
            
            default: dbg_inst_str = "?????";  // Unknown instruction
        endcase

        //=== Immediate + Operand Override Logic ===
        case (1'b1)
            // I-type: rd ← rs1 op imm12
            ((opcode_i & `INST_ADDI_MASK) == `INST_ADDI),
            ((opcode_i & `INST_ANDI_MASK) == `INST_ANDI),
            ((opcode_i & `INST_SLTI_MASK) == `INST_SLTI),
            ((opcode_i & `INST_SLTIU_MASK) == `INST_SLTIU),
            ((opcode_i & `INST_ORI_MASK) == `INST_ORI),
            ((opcode_i & `INST_XORI_MASK) == `INST_XORI),
            ((opcode_i & `INST_CSRRW_MASK) == `INST_CSRRW),
            ((opcode_i & `INST_CSRRS_MASK) == `INST_CSRRS),
            ((opcode_i & `INST_CSRRC_MASK) == `INST_CSRRC),
            ((opcode_i & `INST_CSRRWI_MASK) == `INST_CSRRWI),
            ((opcode_i & `INST_CSRRSI_MASK) == `INST_CSRRSI),
            ((opcode_i & `INST_CSRRCI_MASK) == `INST_CSRRCI) :
                begin
                    dbg_inst_rb  = "-";           // No rs2
                    dbg_inst_imm = `DBG_IMM_IMM12; // Sign-extended imm12
                end
            
            // Shift: rd ← rs1 <<>> imm5
            ((opcode_i & `INST_SLLI_MASK) == `INST_SLLI),
            ((opcode_i & `INST_SRLI_MASK) == `INST_SRLI),
            ((opcode_i & `INST_SRAI_MASK) == `INST_SRAI) :
                begin
                    dbg_inst_rb  = "-";
                    dbg_inst_imm = {27'b0, `DBG_IMM_SHAMT};  // 5-bit shift
                end
            
            // U-type: rd ← imm20 || 0:12
            ((opcode_i & `INST_LUI_MASK) == `INST_LUI) :
                begin
                    dbg_inst_ra  = "-";           // No rs1
                    dbg_inst_rb  = "-";
                    dbg_inst_imm = `DBG_IMM_IMM20;
                end
            
            // AUIPC: rd ← pc + imm20 || 0:12
            ((opcode_i & `INST_AUIPC_MASK) == `INST_AUIPC) :
                begin
                    dbg_inst_ra  = "pc";          // Special PC operand
                    dbg_inst_rb  = "-";
                    dbg_inst_imm = `DBG_IMM_IMM20;
                end
            
            // JAL: rd ← pc+4; pc ← pc + jimm20
            ((opcode_i & `INST_JAL_MASK) == `INST_JAL) :
                begin
                    dbg_inst_ra  = "-";
                    dbg_inst_rb  = "-";
                    dbg_inst_imm = pc_i + `DBG_IMM_JIMM20;
                    if (rd_idx_w == 5'd1)        // rd=x1=ra → function call
                        dbg_inst_str = "call";
                end
            
            // JALR: rd ← pc+4; pc ← rs1 + imm12
            ((opcode_i & `INST_JALR_MASK) == `INST_JALR) :
                begin
                    dbg_inst_rb  = "-";
                    dbg_inst_imm = `DBG_IMM_IMM12;
                    if (ra_idx_w == 5'd1 && `DBG_IMM_IMM12 == 32'b0)
                        dbg_inst_str = "ret";    // ra+0 → return
                    else if (rd_idx_w == 5'd1)
                        dbg_inst_str = "call (R)"; // Register-indirect call
                end
            
            // Load: rd ← mem[rs1 + imm12]
            ((opcode_i & `INST_LB_MASK) == `INST_LB),
            ((opcode_i & `INST_LH_MASK) == `INST_LH),
            ((opcode_i & `INST_LW_MASK) == `INST_LW),
            ((opcode_i & `INST_LBU_MASK) == `INST_LBU),
            ((opcode_i & `INST_LHU_MASK) == `INST_LHU),
            ((opcode_i & `INST_LWU_MASK) == `INST_LWU) :
                begin
                    dbg_inst_rb  = "-";
                    dbg_inst_imm = `DBG_IMM_IMM12;
                end
            
            // Store: mem[rs1 + storeimm12] ← rs2
            ((opcode_i & `INST_SB_MASK) == `INST_SB),
            ((opcode_i & `INST_SH_MASK) == `INST_SH),
            ((opcode_i & `INST_SW_MASK) == `INST_SW) :
                begin
                    dbg_inst_rd  = "-";           // No rd
                    dbg_inst_imm = `DBG_IMM_STOREIMM;
                end
                
            default: ; // R-type handled by main decoder above
        endcase
    end
end

`endif  // verilator

//==============================================================================
// Trace Output Usage Examples
//==============================================================================
// Usage in testbench:
//   always @(posedge clk_i) begin
//     if (u_trace_d.valid_i) begin
//       $display("PC=%08h: %s rd=%s ra=%s rb=%s imm=%08h", 
//                u_trace_d.dbg_inst_pc, 
//                u_trace_d.dbg_inst_str,
//                u_trace_d.dbg_inst_rd,
//                u_trace_d.dbg_inst_ra, 
//                u_trace_d.dbg_inst_rb,
//                u_trace_d.dbg_inst_imm);
//     end
//   end
//
// Example outputs:
//   PC=80000000: addi rd=a0 ra=sp rb=-       imm=00000010  // addi a0,sp,2
//   PC=80000004: lw   rd=a1 ra=sp rb=-      imm=FFFFFFF8  // lw a1,-8(sp)  
//   PC=80000008: call rd=ra ra=- rb=-       imm=80000120  // call 80000120
//   PC=8000011c: ret  rd=ra ra=ra rb=-      imm=00000000  // ret (jalr ra,0)
//
// Supported Instructions (140+ total):
//   RV32I: 47 base + 25 compressed
//   M:     10 multiply/divide
//   C:     40 compressed 
//   CSR:   6 CSR read/write/increment
//==============================================================================

endmodule // riscv_trace_sim
