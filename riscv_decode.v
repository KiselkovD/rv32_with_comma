//==============================================================================
// Module     : riscv_decode
// 
// Brief      : RISC-V Instruction Decoder with Optional Pipeline Stage
// 
// Description: Two-stage instruction classification unit that decodes RISC-V 
//              instructions and categorizes them for parallel dispatch:
// 
//              • EXEC   - ALU operations (ADD/SUB/AND/OR/XOR/SLT/SRA/SLL...)
//              • LSU    - Load/Store (LB/LH/LW/SB/SH/SW)
//              • BRANCH - Control flow (BEQ/BNE/BLT/BGE/JAL/JALR)
//              • MUL    - M-extension multiply (MUL/MULH/MULHSU/MULHU)
//              • DIV    - M-extension divide (DIV/DIVU/REM/REMU)
//              • CSR    - Control/Status Register (CSRRW/RS/RC + ECALL/MRET)
// 
// Features:
//  • Configurable extra decode stage for timing closure
//  • Fault propagation (fetch faults → decode faults)
//  • rd_valid detection for register allocation
//  • Illegal instruction detection
//  • Parameterized M-extension support
//
//==============================================================================

module riscv_decode #(
    //==============================================================================
    // Configuration Parameters
    //==============================================================================
    parameter SUPPORT_MULDIV      = 1,        //!< Enable M-extension (MUL/DIV)
    parameter EXTRA_DECODE_STAGE  = 0         //!< Insert extra decode pipeline stage (timing)
)(
    //==============================================================================
    // Clock & Reset
    //==============================================================================
    input           clk_i,                      //!< System clock
    input           rst_i,                      //!< Active-high synchronous reset
    
    //==============================================================================
    // Fetch Stage Interface (Input)
    //==============================================================================
    input           fetch_in_valid_i,           //!< Fetch valid instruction
    input  [ 31:0]  fetch_in_instr_i,          //!< 32-bit instruction from fetch
    input  [ 31:0]  fetch_in_pc_i,             //!< Instruction PC
    input           fetch_in_fault_fetch_i,    //!< Fetch fault (bus error)
    input           fetch_in_fault_page_i,     //!< Page fault (MMU)
    
    //==============================================================================
    // Issue Stage Interface (Output Backpressure)
    //==============================================================================
    input           fetch_out_accept_i,        //!< Issue stage accepts decode
    input           squash_decode_i,           //!< Squash decode stage (branch/exception)
    
    //==============================================================================
    // Fetch Stage Interface (Output)
    //==============================================================================
    output          fetch_in_accept_o,         //!< Accept from fetch stage
    output          fetch_out_valid_o,         //!< Valid to issue stage
    output [ 31:0]  fetch_out_instr_o,        //!< Instruction to issue
    output [ 31:0]  fetch_out_pc_o,           //!< PC to issue
    output          fetch_out_fault_fetch_o,  //!< Forwarded fetch fault
    output          fetch_out_fault_page_o,   //!< Forwarded page fault
    
    //==============================================================================
    // Instruction Classification Flags (to Issue Unit)
    //==============================================================================
    output          fetch_out_instr_exec_o,    //!< ALU instruction (ADD/SUB/AND...)
    output          fetch_out_instr_lsu_o,     //!< Load/Store instruction (LW/SW...)
    output          fetch_out_instr_branch_o,  //!< Branch/Jump (BEQ/JAL...)
    output          fetch_out_instr_mul_o,     //!< MUL instruction (M-extension)
    output          fetch_out_instr_div_o,     //!< DIV instruction (M-extension)
    output          fetch_out_instr_csr_o,     //!< CSR instruction (CSRRW/ECALL...)
    output          fetch_out_instr_rd_valid_o,//!< Destination register write valid
    output          fetch_out_instr_invalid_o  //!< Illegal instruction
);

//==============================================================================
// Local Parameters & Wires
//==============================================================================
wire        enable_muldiv_w = SUPPORT_MULDIV; //!< M-extension decode enable

//==============================================================================
// Pipeline Architecture Selection (Generate Block)
//==============================================================================
generate
    //==================================================================
    // OPTION 1: EXTRA_DECODE_STAGE=1 (Two-Stage Decode)
    // 
    // Purpose: Improve critical path timing by splitting decode into two cycles
    //          Fetch→Decode1→Decode2→Issue
    //==================================================================
    if (EXTRA_DECODE_STAGE) begin : gen_extra_decode_stage
        
        // Mask instruction on fetch faults (zero-fill)
        wire [31:0] fetch_in_instr_w = (fetch_in_fault_page_i | fetch_in_fault_fetch_i) ? 
                                       32'b0 : fetch_in_instr_i;
        
        // Decode stage buffer (67-bit: valid + faults + instr + PC)
        reg  [66:0] buffer_q;
        
        // Pipeline register (accept when downstream ready OR buffer empty)
        always @(posedge clk_i or posedge rst_i) begin
            if (rst_i)
                buffer_q <= 67'b0;
            else if (squash_decode_i)
                buffer_q <= 67'b0;                          //!< Squash pipeline
            else if (fetch_out_accept_i || !fetch_out_valid_o)
                buffer_q <= {fetch_in_valid_i,              //!< Pack: valid + faults + instr + PC
                             fetch_in_fault_page_i, 
                             fetch_in_fault_fetch_i, 
                             fetch_in_instr_w, 
                             fetch_in_pc_i};
        end
        
        // Unpack pipeline register
        assign {fetch_out_valid_o,                      //!< Output interface
                fetch_out_fault_page_o,
                fetch_out_fault_fetch_o,
                fetch_out_instr_o,
                fetch_out_pc_o} = buffer_q;
        
        // Decoder instantiation (second stage)
        riscv_decoder u_dec (
            .valid_i(fetch_out_valid_o),                //!< Buffered instruction valid
            .fetch_fault_i(fetch_out_fault_page_o | fetch_out_fault_fetch_o), //!< Any fault
            .enable_muldiv_i(enable_muldiv_w),          //!< M-extension enable
            .opcode_i(fetch_out_instr_o),               //!< Buffered instruction
            
            .invalid_o(fetch_out_instr_invalid_o),      //!< Classification outputs
            .exec_o(fetch_out_instr_exec_o),
            .lsu_o(fetch_out_instr_lsu_o),
            .branch_o(fetch_out_instr_branch_o),
            .mul_o(fetch_out_instr_mul_o),
            .div_o(fetch_out_instr_div_o),
            .csr_o(fetch_out_instr_csr_o),
            .rd_valid_o(fetch_out_instr_rd_valid_o)
        );
        
        // Flow control (1:1)
        assign fetch_in_accept_o = fetch_out_accept_i;
    end
    
    //==================================================================
    // OPTION 2: EXTRA_DECODE_STAGE=0 (Single-Stage Decode)
    // 
    // Purpose: Minimum latency (Fetch→Decode→Issue)
    //          Higher fMAX but longer critical path
    //==================================================================
    else begin : gen_single_decode_stage
        
        // Mask instruction on fetch faults
        wire [31:0] fetch_in_instr_w = (fetch_in_fault_page_i | fetch_in_fault_fetch_i) ? 
                                       32'b0 : fetch_in_instr_i;
        
        // Direct decoder instantiation (zero bubbles)
        riscv_decoder u_dec (
            .valid_i(fetch_in_valid_i),                 //!< Direct from fetch
            .fetch_fault_i(fetch_in_fault_fetch_i | fetch_in_fault_page_i),
            .enable_muldiv_i(enable_muldiv_w),
            .opcode_i(fetch_in_instr_w),                //!< Fault-masked instruction
            
            .invalid_o(fetch_out_instr_invalid_o),      //!< Direct outputs
            .exec_o(fetch_out_instr_exec_o),
            .lsu_o(fetch_out_instr_lsu_o),
            .branch_o(fetch_out_instr_branch_o),
            .mul_o(fetch_out_instr_mul_o),
            .div_o(fetch_out_instr_div_o),
            .csr_o(fetch_out_instr_csr_o),
            .rd_valid_o(fetch_out_instr_rd_valid_o)
        );
        
        // Straight-through connections (combinatorial)
        assign fetch_out_valid_o        = fetch_in_valid_i;         //!< 1:1 flow control
        assign fetch_out_pc_o           = fetch_in_pc_i;
        assign fetch_out_instr_o        = fetch_in_instr_w;        //!< Fault → zero instr
        assign fetch_out_fault_page_o   = fetch_in_fault_page_i;
        assign fetch_out_fault_fetch_o  = fetch_in_fault_fetch_i;
        
        assign fetch_in_accept_o        = fetch_out_accept_i;      //!< Backpressure passthru
    end
endgenerate

//==============================================================================
// Timing & Area Trade-offs
//==============================================================================
// EXTRA_DECODE_STAGE=0:
//  • Latency:       0 cycles (Fetch→Decode→Issue)
//  • Critical Path: Fetch PC/instr → Decoder → Issue classification
//  • fMAX:          Lower (long combo path)
//
// EXTRA_DECODE_STAGE=1:
//  • Latency:       1 cycle (Fetch→D1→D2→Issue)  
//  • Critical Path: Decode buffer FFs → Decoder → Issue (shorter)
//  • fMAX:          Higher (split critical path)
//  • Area:          +67 FFs (buffer)

endmodule // riscv_decode
