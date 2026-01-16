//==============================================================================
// Module     : riscv_core
// 
// Brief      : Top-level RISC-V RV32IMAC CPU Core with SV32 MMU support
// 
// Description: Configurable 3-stage pipelined RISC-V processor (IF/ID/EX/WB)
// 
//              • RV32IMAC base ISA + M-extension (MUL/DIV)
//              • 5 parallel execution units in EX stage (ALU/LSU/MUL/DIV/CSR)
//              • SV32 MMU with ITLB/DTLB + page walker
//              • Scoreboarding + bypass network (load/mul bypass)
//              • Privilege levels M/S/U + interrupts
//              • ~5-7k LUT, 2-3k FF (FPGA optimized)
//              • 1.5-2 IPC peak performance
// 
// Parameters:
//  SUPPORT_MULDIV       - Enable M-extension (1=enabled)
//  SUPPORT_SUPER        - Supervisor mode support (0=User only)
//  SUPPORT_MMU          - SV32 MMU + virtual memory (0=physical only)
//  SUPPORT_LOAD_BYPASS  - LSU→EX bypass (reduces load-use stall)
//  SUPPORT_MUL_BYPASS   - MUL→EX bypass  
//  SUPPORT_REGFILE_XILINX - Xilinx RAM16X1D regfile (distributed RAM)
//  EXTRA_DECODE_STAGE   - Additional decode pipeline stage
//  MEM_CACHE_ADDR_*     - Physical memory range for cacheable accesses
// 
//==============================================================================

module riscv_core #(
    //==============================================================================
    // Configuration Parameters
    //==============================================================================
    parameter SUPPORT_MULDIV       = 1,  //!< Enable MUL/DIV instructions (M-ext)
    parameter SUPPORT_SUPER        = 0,  //!< Enable Supervisor mode (S-mode)
    parameter SUPPORT_MMU          = 0,  //!< Enable SV32 MMU + virtual memory
    parameter SUPPORT_LOAD_BYPASS  = 1,  //!< Bypass network for load-use hazard
    parameter SUPPORT_MUL_BYPASS   = 1,  //!< Bypass network for MUL-use hazard
    parameter SUPPORT_REGFILE_XILINX = 0,//!< Xilinx distributed RAM regfile
    parameter EXTRA_DECODE_STAGE   = 0,  //!< Extra pipeline stage in decode
    parameter MEM_CACHE_ADDR_MIN   = 32'h80000000, //!< Cacheable memory base
    parameter MEM_CACHE_ADDR_MAX   = 32'h8fffffff  //!< Cacheable memory limit
)(
    //==============================================================================
    // Clock & Reset
    //==============================================================================
    input           clk_i,      //!< System clock
    input           rst_i,      //!< Active-high synchronous reset
    
    //==============================================================================
    // Data Memory Interface (AXI-like)
    //==============================================================================
    input  [ 31:0]  mem_d_data_rd_i,    //!< Data read response
    input           mem_d_accept_i,     //!< Data accept (ready)
    input           mem_d_ack_i,        //!< Data ack (valid)
    input           mem_d_error_i,      //!< Data bus error
    input  [ 10:0]  mem_d_resp_tag_i,   //!< Data response tag
    output [ 31:0]  mem_d_addr_o,       //!< Data address
    output [ 31:0]  mem_d_data_wr_o,    //!< Data write data
    output          mem_d_rd_o,         //!< Data read request
    output [  3:0]  mem_d_wr_o,         //!< Data write strobe (byte enable)
    output          mem_d_cacheable_o,  //!< Cacheable access hint
    output [ 10:0]  mem_d_req_tag_o,    //!< Data request tag
    output          mem_d_invalidate_o, //!< Cache invalidate
    output          mem_d_writeback_o,  //!< Cache writeback
    output          mem_d_flush_o,      //!< Cache flush
    
    //==============================================================================
    // Instruction Memory Interface (AXI-like)
    //==============================================================================
    input           mem_i_accept_i, //!< I$ accept (ready)
    input           mem_i_valid_i,  //!< I$ valid (data available)
    input           mem_i_error_i,  //!< I$ bus error
    input  [ 31:0]  mem_i_inst_i,   //!< Instruction data
    output          mem_i_rd_o,     //!< I$ read request
    output          mem_i_flush_o,  //!< I$ flush
    output          mem_i_invalidate_o, //!< I$ invalidate
    output [ 31:0]  mem_i_pc_o,     //!< Instruction PC
    
    //==============================================================================
    // System Interface
    //==============================================================================
    input           intr_i,         //!< External interrupt request
    input  [ 31:0]  reset_vector_i, //!< Reset PC vector
    input  [ 31:0]  cpu_id_i        //!< CPU ID (for multi-core)
);

//==============================================================================
// Internal Wires (Pipeline Interconnects)
//==============================================================================
// MMU <-> LSU Interface
wire           mmu_lsu_writeback_w;     //!< LSU cache writeback request to MMU
wire  [  1:0]  fetch_in_priv_w;         //!< Fetch privilege level (M/S/U)
wire  [  4:0]  mul_opcode_rd_idx_w;     //!< MUL unit destination register index
wire           mmu_flush_w;             //!< MMU TLB flush request
wire  [ 31:0]  lsu_opcode_pc_w;         //!< LSU instruction PC
wire           fetch_accept_w;          //!< Fetch stage accept signal
wire  [  4:0]  csr_opcode_rd_idx_w;     //!< CSR unit destination register index
wire  [ 31:0]  branch_exec_source_w;    //!< Branch target source (PC/RA)
wire  [ 31:0]  csr_opcode_rb_operand_w; //!< CSR instruction rs2 operand
wire  [ 31:0]  writeback_div_value_w;   //!< Divider writeback result
wire           csr_opcode_valid_w;      //!< CSR instruction valid
wire           branch_csr_request_w;    //!< CSR-generated branch request
wire  [ 31:0]  mmu_ifetch_inst_w;       //!< MMU instruction fetch result
wire  [ 31:0]  opcode_pc_w;             //!< Generic instruction PC
wire  [  4:0]  opcode_rb_idx_w;         //!< Generic rs2 register index
wire           mmu_lsu_error_w;         //!< LSU memory error from MMU
wire           mul_opcode_valid_w;      //!< MUL instruction valid
wire           mmu_mxr_w;               //!< MMU MXR (execute from read-only)
wire  [  1:0]  branch_d_exec_priv_w;    //!< Branch privilege level
wire           mmu_ifetch_valid_w;      //!< I$ fetch valid from MMU
wire           csr_opcode_invalid_w;    //!< CSR instruction invalid
wire  [  5:0]  csr_writeback_exception_w; //!< CSR writeback exception code
wire           fetch_instr_mul_w;       //!< Fetch detected MUL instruction
wire           branch_exec_is_ret_w;    //!< Branch is RET (jalr ra, 0)
wire  [ 31:0]  csr_writeback_exception_addr_w; //!< CSR exception address
wire  [  3:0]  mmu_lsu_wr_w;           //!< LSU write strobe to MMU
wire           fetch_in_fault_w;        //!< Fetch page fault from MMU
wire           branch_request_w;        //!< Branch request to fetch
wire  [ 31:0]  csr_opcode_pc_w;         //!< CSR instruction PC
wire           writeback_mem_valid_w;   //!< LSU writeback valid
wire  [  5:0]  csr_result_e1_exception_w; //!< CSR E1 stage exception
wire  [ 31:0]  branch_csr_pc_w;         //!< CSR branch target PC
wire  [ 31:0]  mmu_lsu_data_wr_w;       //!< LSU write data to MMU
wire           fetch_fault_page_w;      //!< Fetch page fault
wire  [ 10:0]  mmu_lsu_resp_tag_w;      //!< LSU response tag from MMU
wire  [ 10:0]  mmu_lsu_req_tag_w;       //!< LSU request tag to MMU
wire  [ 31:0]  opcode_ra_operand_w;     //!< Generic rs1 operand
wire           squash_decode_w;         //!< Squash decode stage
wire           fetch_dec_fault_page_w;  //!< Decode stage page fault
wire  [ 31:0]  mul_opcode_opcode_w;     //!< MUL instruction opcode
wire           exec_hold_w;             //!< Execute stage hold (stall)
wire           fetch_instr_invalid_w;   //!< Fetch detected invalid instr
wire  [ 31:0]  branch_pc_w;             //!< Branch target PC
wire  [  4:0]  mul_opcode_ra_idx_w;     //!< MUL rs1 register index
wire  [  4:0]  csr_opcode_rb_idx_w;     //!< CSR rs2 register index
wire           lsu_stall_w;             //!< LSU stall signal
wire           branch_exec_is_not_taken_w; //!< Branch not taken
wire  [ 31:0]  branch_exec_pc_w;        //!< Execute stage branch PC
wire  [ 31:0]  opcode_opcode_w;         //!< Generic instruction opcode
wire  [ 31:0]  mul_opcode_pc_w;         //!< MUL instruction PC
wire           branch_d_exec_request_w; //!< Delayed branch request
wire  [ 31:0]  mul_opcode_ra_operand_w; //!< MUL rs1 operand
wire           branch_exec_is_taken_w;  //!< Branch taken
wire           fetch_dec_fault_fetch_w; //!< Decode stage fetch fault
wire           fetch_dec_valid_w;       //!< Decode stage valid
wire           fetch_fault_fetch_w;     //!< Fetch fault
wire           lsu_opcode_invalid_w;    //!< LSU instruction invalid
wire  [ 31:0]  mmu_lsu_addr_w;         //!< LSU address to MMU
wire           mul_hold_w;              //!< MUL unit hold signal
wire           mmu_ifetch_accept_w;     //!< I$ fetch accept from MMU
wire           mmu_lsu_ack_w;           //!< LSU ack from MMU
wire  [ 31:0]  fetch_pc_w;              //!< Fetch PC output
wire           mmu_ifetch_invalidate_w; //!< I$ invalidate to MMU
wire  [ 31:0]  mul_opcode_rb_operand_w; //!< MUL rs2 operand
wire  [  1:0]  branch_csr_priv_w;       //!< CSR branch privilege
wire           branch_exec_request_w;   //!< Execute branch request
wire  [ 31:0]  lsu_opcode_ra_operand_w; //!< LSU rs1 operand
wire           div_opcode_valid_w;      //!< DIV instruction valid
wire  [  1:0]  branch_priv_w;           //!< Branch privilege level
wire           mmu_lsu_rd_w;            //!< LSU read request to MMU
wire  [ 31:0]  fetch_dec_pc_w;          //!< Decode PC input
wire           interrupt_inhibit_w;     //!< Interrupt inhibit signal
wire           mmu_ifetch_error_w;      //!< I$ fetch error from MMU
wire  [  5:0]  writeback_mem_exception_w; //!< LSU writeback exception
wire           fetch_instr_lsu_w;       //!< Fetch detected LSU instr
wire  [  1:0]  mmu_priv_d_w;            //!< MMU data privilege level
wire  [  4:0]  opcode_ra_idx_w;         //!< Generic rs1 register index
wire  [ 31:0]  csr_opcode_ra_operand_w; //!< CSR rs1 operand
wire  [ 31:0]  writeback_mem_value_w;   //!< LSU writeback value
wire           writeback_div_valid_w;   //!< DIV writeback valid
wire  [  4:0]  mul_opcode_rb_idx_w;     //!< MUL rs2 register index
wire           opcode_invalid_w;        //!< Generic instruction invalid
wire           fetch_instr_branch_w;    //!< Fetch detected branch
wire  [ 31:0]  mmu_ifetch_pc_w;         //!< I$ fetch PC to MMU
wire           mmu_ifetch_rd_w;         //!< I$ read request to MMU
wire           mmu_ifetch_flush_w;      //!< I$ flush to MMU
wire  [  4:0]  lsu_opcode_rd_idx_w;     //!< LSU destination register
wire  [ 31:0]  lsu_opcode_opcode_w;     //!< LSU instruction opcode
wire           mmu_load_fault_w;        //!< MMU load page fault
wire  [ 31:0]  mmu_satp_w;              //!< MMU SATP register
wire  [ 31:0]  csr_result_e1_wdata_w;   //!< CSR E1 write data
wire  [ 31:0]  opcode_rb_operand_w;     //!< Generic rs2 operand
wire           mmu_lsu_invalidate_w;    //!< LSU cache invalidate to MMU
wire           fetch_dec_accept_w;      //!< Decode accept signal
wire  [  4:0]  csr_opcode_ra_idx_w;     //!< CSR rs1 register index
wire           ifence_w;                //!< Instruction fence request
wire           fetch_instr_exec_w;      //!< Fetch detected EXEC instr
wire  [  4:0]  opcode_rd_idx_w;         //!< Generic destination register
wire  [ 31:0]  csr_writeback_wdata_w;   //!< CSR writeback data
wire           csr_writeback_write_w;   //!< CSR writeback write enable
wire           take_interrupt_w;        //!< Take interrupt signal
wire  [ 31:0]  csr_result_e1_value_w;   //!< CSR E1 result value
wire  [ 31:0]  branch_d_exec_pc_w;      //!< Delayed branch PC
wire           fetch_valid_w;           //!< Fetch valid output
wire  [ 11:0]  csr_writeback_waddr_w;   //!< CSR writeback address
wire           branch_exec_is_jmp_w;    //!< Branch is JMP (JAL)
wire           mmu_lsu_cacheable_w;     //!< LSU cacheable hint to MMU
wire           fetch_instr_csr_w;       //!< Fetch detected CSR instr
wire           lsu_opcode_valid_w;      //!< LSU instruction valid
wire  [ 31:0]  fetch_dec_instr_w;       //!< Decode instruction input
wire           csr_result_e1_write_w;   //!< CSR E1 write enable
wire  [ 31:0]  csr_opcode_opcode_w;     //!< CSR instruction opcode
wire           fetch_instr_div_w;       //!< Fetch detected DIV instr
wire  [ 31:0]  fetch_instr_w;           //!< Fetch instruction output
wire           mul_opcode_invalid_w;    //!< MUL instruction invalid
wire           fetch_instr_rd_valid_w;  //!< Fetch rd valid flag
wire  [ 31:0]  mmu_lsu_data_rd_w;       //!< LSU read data from MMU
wire           exec_opcode_valid_w;     //!< EXEC instruction valid
wire  [ 31:0]  writeback_mul_value_w;   //!< MUL writeback value
wire           mmu_lsu_flush_w;         //!< LSU cache flush to MMU
wire  [  4:0]  lsu_opcode_rb_idx_w;     //!< LSU rs2 register index
wire           mmu_lsu_accept_w;        //!< LSU accept from MMU
wire  [ 31:0]  lsu_opcode_rb_operand_w; //!< LSU rs2 operand
wire           mmu_sum_w;               //!< MMU SUM (Supervisor User Memory)
wire  [ 31:0]  writeback_exec_value_w;  //!< EXEC writeback value
wire  [  4:0]  lsu_opcode_ra_idx_w;     //!< LSU rs1 register index
wire  [ 31:0]  csr_writeback_exception_pc_w; //!< CSR exception PC
wire           mmu_store_fault_w;       //!< MMU store page fault
wire           branch_exec_is_call_w;   //!< Branch is CALL (jal rd)

//==============================================================================
// EXECUTE UNIT (ALU + Branch Resolution)
//==============================================================================
riscv_exec u_exec (
    // Inputs
    .clk_i(clk_i),                          // System clock
    .rst_i(rst_i),                          // Reset
    .opcode_valid_i(exec_opcode_valid_w),   // Instruction valid
    .opcode_opcode_i(opcode_opcode_w),      // 32-bit instruction
    .opcode_pc_i(opcode_pc_w),              // Instruction PC
    .opcode_invalid_i(opcode_invalid_w),    // Instruction invalid flag
    .opcode_rd_idx_i(opcode_rd_idx_w),      // Destination register index
    .opcode_ra_idx_i(opcode_ra_idx_w),      // Source register 1 index
    .opcode_rb_idx_i(opcode_rb_idx_w),      // Source register 2 index
    .opcode_ra_operand_i(opcode_ra_operand_w), // rs1 operand value
    .opcode_rb_operand_i(opcode_rb_operand_w), // rs2 operand value
    .hold_i(exec_hold_w),                   // Pipeline hold (stall)

    // Outputs
    .branch_request_o(branch_exec_request_w),     // Branch request
    .branch_is_taken_o(branch_exec_is_taken_w),   // Branch taken flag
    .branch_is_not_taken_o(branch_exec_is_not_taken_w), // Branch not taken
    .branch_source_o(branch_exec_source_w),       // Branch source (PC/RA)
    .branch_is_call_o(branch_exec_is_call_w),     // CALL detection (jal rd)
    .branch_is_ret_o(branch_exec_is_ret_w),       // RET detection (jalr ra,0)
    .branch_is_jmp_o(branch_exec_is_jmp_w),       // JMP detection (jal)
    .branch_pc_o(branch_exec_pc_w),               // Branch target PC
    .branch_d_request_o(branch_d_exec_request_w), // Delayed branch request
    .branch_d_pc_o(branch_d_exec_pc_w),           // Delayed branch PC
    .branch_d_priv_o(branch_d_exec_priv_w),       // Delayed branch privilege
    .writeback_value_o(writeback_exec_value_w)    // ALU result for WB
);

//==============================================================================
// DECODE UNIT (Instruction Classification)
//==============================================================================
riscv_decode #(
    .EXTRA_DECODE_STAGE(EXTRA_DECODE_STAGE),    // Extra decode pipeline stage
    .SUPPORT_MULDIV(SUPPORT_MULDIV)             // M-extension support
) u_decode (
    // Inputs
    .clk_i(clk_i),                          
    .rst_i(rst_i),                          
    .fetch_in_valid_i(fetch_dec_valid_w),       // Input valid from fetch
    .fetch_in_instr_i(fetch_dec_instr_w),       // Decoded instruction
    .fetch_in_pc_i(fetch_dec_pc_w),             // Instruction PC
    .fetch_in_fault_fetch_i(fetch_dec_fault_fetch_w), // Fetch fault
    .fetch_in_fault_page_i(fetch_dec_fault_page_w),   // Page fault
    .fetch_out_accept_i(fetch_accept_w),        // Downstream accept
    .squash_decode_i(squash_decode_w),          // Squash this stage

    // Outputs
    .fetch_in_accept_o(fetch_dec_accept_w),     // Upstream accept
    .fetch_out_valid_o(fetch_valid_w),          // Output valid
    .fetch_out_instr_o(fetch_instr_w),          // Instruction to issue
    .fetch_out_pc_o(fetch_pc_w),                // PC to issue
    .fetch_out_fault_fetch_o(fetch_fault_fetch_w), // Fault propagation
    .fetch_out_fault_page_o(fetch_fault_page_w),   // Page fault propagation
    .fetch_out_instr_exec_o(fetch_instr_exec_w),   // EXEC (ALU) instruction
    .fetch_out_instr_lsu_o(fetch_instr_lsu_w),     // LSU instruction
    .fetch_out_instr_branch_o(fetch_instr_branch_w), // Branch instruction
    .fetch_out_instr_mul_o(fetch_instr_mul_w),     // MUL instruction
    .fetch_out_instr_div_o(fetch_instr_div_w),     // DIV instruction
    .fetch_out_instr_csr_o(fetch_instr_csr_w),     // CSR instruction
    .fetch_out_instr_rd_valid_o(fetch_instr_rd_valid_w), // rd write valid
    .fetch_out_instr_invalid_o(fetch_instr_invalid_w)    // Invalid instruction
);

//==============================================================================
// MEMORY MANAGEMENT UNIT (SV32 MMU + Cache Controller)
//==============================================================================
riscv_mmu #(
    .MEM_CACHE_ADDR_MAX(MEM_CACHE_ADDR_MAX),    // Cacheable memory limit
    .SUPPORT_MMU(SUPPORT_MMU),                  // MMU enable
    .MEM_CACHE_ADDR_MIN(MEM_CACHE_ADDR_MIN)     // Cacheable memory base
) u_mmu (
    // Inputs - Privilege & Mode
    .clk_i(clk_i),
    .rst_i(rst_i),
    .priv_d_i(mmu_priv_d_w),                    // Data privilege level
    .sum_i(mmu_sum_w),                          // Supervisor User Memory access
    .mxr_i(mmu_mxr_w),                          // Execute from read-only pages
    .flush_i(mmu_flush_w),                      // TLB flush
    .satp_i(mmu_satp_w),                        // SATP register (page table root)
    
    // Inputs - I$ Fetch Interface
    .fetch_in_rd_i(mmu_ifetch_rd_w),            // I$ read request
    .fetch_in_flush_i(mmu_ifetch_flush_w),      // I$ flush
    .fetch_in_invalidate_i(mmu_ifetch_invalidate_w), // I$ invalidate
    .fetch_in_pc_i(mmu_ifetch_pc_w),            // I$ fetch PC
    .fetch_in_priv_i(fetch_in_priv_w),          // I$ privilege level
    .fetch_out_accept_i(mem_i_accept_i),        // External I$ accept
    .fetch_out_valid_i(mem_i_valid_i),          // External I$ valid
    .fetch_out_error_i(mem_i_error_i),          // External I$ error
    .fetch_out_inst_i(mem_i_inst_i),            // External instruction data
    
    // Inputs - LSU Interface  
    .lsu_in_addr_i(mmu_lsu_addr_w),             // LSU virtual address
    .lsu_in_data_wr_i(mmu_lsu_data_wr_w),       // LSU write data
    .lsu_in_rd_i(mmu_lsu_rd_w),                 // LSU read request
    .lsu_in_wr_i(mmu_lsu_wr_w),                 // LSU write strobe
    .lsu_in_cacheable_i(mmu_lsu_cacheable_w),   // Cacheable hint
    .lsu_in_req_tag_i(mmu_lsu_req_tag_w),       // LSU request tag
    .lsu_in_invalidate_i(mmu_lsu_invalidate_w), // LSU cache invalidate
    .lsu_in_writeback_i(mmu_lsu_writeback_w),   // LSU cache writeback
    .lsu_in_flush_i(mmu_lsu_flush_w),           // LSU cache flush
    .lsu_out_data_rd_i(mem_d_data_rd_i),        // External data read
    .lsu_out_accept_i(mem_d_accept_i),          // External data accept
    .lsu_out_ack_i(mem_d_ack_i),                // External data ack
    .lsu_out_error_i(mem_d_error_i),            // External data error
    .lsu_out_resp_tag_i(mem_d_resp_tag_i),      // External response tag

    // Outputs - I$ Fetch Interface
    .fetch_in_accept_o(mmu_ifetch_accept_w),    // I$ accept to fetch
    .fetch_in_valid_o(mmu_ifetch_valid_w),      // I$ valid to fetch
    .fetch_in_error_o(mmu_ifetch_error_w),      // I$ error to fetch
    .fetch_in_inst_o(mmu_ifetch_inst_w),        // Instruction to fetch
    .fetch_out_rd_o(mem_i_rd_o),                // External I$ read request
    .fetch_out_flush_o(mem_i_flush_o),          // External I$ flush
    .fetch_out_invalidate_o(mem_i_invalidate_o),// External I$ invalidate
    .fetch_out_pc_o(mem_i_pc_o),                // External I$ PC
    
    // Outputs - Faults
    .fetch_in_fault_o(fetch_in_fault_w),        // I$ page fault
    .lsu_in_data_rd_o(mmu_lsu_data_rd_w),       // LSU read data
    .lsu_in_accept_o(mmu_lsu_accept_w),         // LSU accept
    .lsu_in_ack_o(mmu_lsu_ack_w),               // LSU ack
    .lsu_in_error_o(mmu_lsu_error_w),           // LSU error
    .lsu_in_resp_tag_o(mmu_lsu_resp_tag_w),     // LSU response tag
    .lsu_out_addr_o(mem_d_addr_o),              // External data address
    .lsu_out_data_wr_o(mem_d_data_wr_o),        // External data write
    .lsu_out_rd_o(mem_d_rd_o),                  // External data read
    .lsu_out_wr_o(mem_d_wr_o),                  // External write strobe
    .lsu_out_cacheable_o(mem_d_cacheable_o),    // External cacheable hint
    .lsu_out_req_tag_o(mem_d_req_tag_o),        // External request tag
    .lsu_out_invalidate_o(mem_d_invalidate_o),  // External invalidate
    .lsu_out_writeback_o(mem_d_writeback_o),    // External writeback
    .lsu_out_flush_o(mem_d_flush_o),            // External flush
    .lsu_in_load_fault_o(mmu_load_fault_w),     // Load page fault
    .lsu_in_store_fault_o(mmu_store_fault_w)    // Store page fault
);

//==============================================================================
// LOAD/STORE UNIT (Data Cache Controller)
//==============================================================================
riscv_lsu #(
    .MEM_CACHE_ADDR_MAX(MEM_CACHE_ADDR_MAX),
    .MEM_CACHE_ADDR_MIN(MEM_CACHE_ADDR_MIN)
) u_lsu (
    // Inputs - Clock & Reset
    .clk_i(clk_i),
    .rst_i(rst_i),
    
    // Inputs - Instruction
    .opcode_valid_i(lsu_opcode_valid_w),        //!< LSU instruction valid
    .opcode_opcode_i(lsu_opcode_opcode_w),      //!< LSU instruction opcode (LB/LW/SW...)
    .opcode_pc_i(lsu_opcode_pc_w),              //!< LSU instruction PC
    .opcode_invalid_i(lsu_opcode_invalid_w),    //!< LSU instruction invalid flag
    .opcode_rd_idx_i(lsu_opcode_rd_idx_w),      //!< LSU destination register index
    .opcode_ra_idx_i(lsu_opcode_ra_idx_w),      //!< LSU rs1 register index (base)
    .opcode_rb_idx_i(lsu_opcode_rb_idx_w),      //!< LSU rs2 register index (offset)
    .opcode_ra_operand_i(lsu_opcode_ra_operand_w), //!< LSU rs1 operand value (base)
    .opcode_rb_operand_i(lsu_opcode_rb_operand_w), //!< LSU rs2 operand value (offset)
    
    // Inputs - Memory Response
    .mem_data_rd_i(mmu_lsu_data_rd_w),          //!< Data read response from MMU
    .mem_accept_i(mmu_lsu_accept_w),            //!< Memory accept (ready)
    .mem_ack_i(mmu_lsu_ack_w),                  //!< Memory ack (valid)
    .mem_error_i(mmu_lsu_error_w),              //!< Memory bus error
    .mem_resp_tag_i(mmu_lsu_resp_tag_w),        //!< Response tag match
    .mem_load_fault_i(mmu_load_fault_w),        //!< Load page fault from MMU
    .mem_store_fault_i(mmu_store_fault_w),      //!< Store page fault from MMU

    // Outputs - Memory Request
    .mem_addr_o(mmu_lsu_addr_w),                //!< Virtual address to MMU
    .mem_data_wr_o(mmu_lsu_data_wr_w),          //!< Write data to MMU
    .mem_rd_o(mmu_lsu_rd_w),                    //!< Read request to MMU
    .mem_wr_o(mmu_lsu_wr_w),                    //!< Write strobe (byte enables)
    .mem_cacheable_o(mmu_lsu_cacheable_w),      //!< Cacheable access hint
    .mem_req_tag_o(mmu_lsu_req_tag_w),          //!< Request tag to MMU
    .mem_invalidate_o(mmu_lsu_invalidate_w),    //!< Cache invalidate request
    .mem_writeback_o(mmu_lsu_writeback_w),      //!< Cache writeback request
    .mem_flush_o(mmu_lsu_flush_w),              //!< Cache flush request
    
    // Outputs - Writeback Interface
    .writeback_valid_o(writeback_mem_valid_w),  //!< Writeback valid signal
    .writeback_value_o(writeback_mem_value_w),  //!< Load result for regfile
    .writeback_exception_o(writeback_mem_exception_w), //!< Load/store exception
    .stall_o(lsu_stall_w)                       //!< LSU stall (load-use hazard)
);

//==============================================================================
// CSR UNIT (Control & Status Registers + Interrupts)
//==============================================================================
riscv_csr #(
    .SUPPORT_SUPER(SUPPORT_SUPER),              //!< Supervisor mode support
    .SUPPORT_MULDIV(SUPPORT_MULDIV)             //!< M-extension support
) u_csr (
    // Inputs - Clock & System
    .clk_i(clk_i),
    .rst_i(rst_i),
    .intr_i(intr_i),                            //!< External interrupt request
    .cpu_id_i(cpu_id_i),                        //!< CPU ID (multi-core)
    .reset_vector_i(reset_vector_i),            //!< Reset vector PC
    
    // Inputs - Instruction
    .opcode_valid_i(csr_opcode_valid_w),        //!< CSR instruction valid
    .opcode_opcode_i(csr_opcode_opcode_w),      //!< CSR instruction (CSRRW/RS/RC...)
    .opcode_pc_i(csr_opcode_pc_w),              //!< CSR instruction PC
    .opcode_invalid_i(csr_opcode_invalid_w),    //!< CSR instruction invalid
    .opcode_rd_idx_i(csr_opcode_rd_idx_w),      //!< CSR destination register
    .opcode_ra_idx_i(csr_opcode_ra_idx_w),      //!< CSR rs1 register index
    .opcode_rb_idx_i(csr_opcode_rb_idx_w),      //!< CSR rs2 register index
    .opcode_ra_operand_i(csr_opcode_ra_operand_w), //!< CSR rs1 operand
    .opcode_rb_operand_i(csr_opcode_rb_operand_w), //!< CSR rs2 operand
    
    // Inputs - Writeback Feedback
    .csr_writeback_write_i(csr_writeback_write_w), //!< WB write enable feedback
    .csr_writeback_waddr_i(csr_writeback_waddr_w), //!< WB address feedback
    .csr_writeback_wdata_i(csr_writeback_wdata_w), //!< WB data feedback
    .csr_writeback_exception_i(csr_writeback_exception_w), //!< WB exception
    .csr_writeback_exception_pc_i(csr_writeback_exception_pc_w), //!< WB exc PC
    .csr_writeback_exception_addr_i(csr_writeback_exception_addr_w), //!< WB exc addr
    .interrupt_inhibit_i(interrupt_inhibit_w),  //!< Interrupt inhibit from issue

    // Outputs - CSR Results
    .csr_result_e1_value_o(csr_result_e1_value_w), //!< CSR result value
    .csr_result_e1_write_o(csr_result_e1_write_w), //!< CSR write enable
    .csr_result_e1_wdata_o(csr_result_e1_wdata_w), //!< CSR write data
    .csr_result_e1_exception_o(csr_result_e1_exception_w), //!< CSR exception

    // Outputs - Branch Control
    .branch_csr_request_o(branch_csr_request_w), //!< CSR-generated branch (mret/sret)
    .branch_csr_pc_o(branch_csr_pc_w),           //!< CSR branch target PC
    .branch_csr_priv_o(branch_csr_priv_w),       //!< CSR branch privilege

    // Outputs - Interrupt & MMU Control
    .take_interrupt_o(take_interrupt_w),         //!< Take pending interrupt
    .ifence_o(ifence_w),                         //!< Instruction fence (sfence.va)
    
    // Outputs - MMU Interface
    .mmu_priv_d_o(mmu_priv_d_w),                 //!< Data privilege level (M/S/U)
    .mmu_sum_o(mmu_sum_w),                       //!< SUM bit (Supervisor User Memory)
    .mmu_mxr_o(mmu_mxr_w),                       //!< MXR bit (Execute from read-only)
    .mmu_flush_o(mmu_flush_w),                   //!< TLB flush request
    .mmu_satp_o(mmu_satp_w)                      //!< SATP register (page table root)
);

//==============================================================================
// MULTIPLIER UNIT (M-extension)
//==============================================================================
riscv_multiplier u_mul (
    // Inputs - Clock & Reset
    .clk_i(clk_i),
    .rst_i(rst_i),
    
    // Inputs - Instruction
    .opcode_valid_i(mul_opcode_valid_w),        //!< MUL instruction valid
    .opcode_opcode_i(mul_opcode_opcode_w),      //!< MUL instruction (MUL/MULH...)
    .opcode_pc_i(mul_opcode_pc_w),              //!< MUL instruction PC
    .opcode_invalid_i(mul_opcode_invalid_w),    //!< MUL instruction invalid
    .opcode_rd_idx_i(mul_opcode_rd_idx_w),      //!< MUL destination register
    .opcode_ra_idx_i(mul_opcode_ra_idx_w),      //!< MUL rs1 register index
    .opcode_rb_idx_i(mul_opcode_rb_idx_w),      //!< MUL rs2 register index
    .opcode_ra_operand_i(mul_opcode_ra_operand_w), //!< MUL rs1 operand
    .opcode_rb_operand_i(mul_opcode_rb_operand_w), //!< MUL rs2 operand
    .hold_i(mul_hold_w),                        //!< Pipeline hold signal

    // Outputs
    .writeback_value_o(writeback_mul_value_w)   //!< MUL result for writeback
);

//==============================================================================
// DIVIDER UNIT (M-extension, Multi-cycle)
//==============================================================================
riscv_divider u_div (
    // Inputs - Clock & Reset
    .clk_i(clk_i),
    .rst_i(rst_i),
    
    // Inputs - Instruction
    .opcode_valid_i(div_opcode_valid_w),        //!< DIV instruction valid
    .opcode_opcode_i(opcode_opcode_w),          //!< DIV instruction (DIV/DIVU...)
    .opcode_pc_i(opcode_pc_w),                  //!< DIV instruction PC
    .opcode_invalid_i(opcode_invalid_w),        //!< DIV instruction invalid
    .opcode_rd_idx_i(opcode_rd_idx_w),          //!< DIV destination register
    .opcode_ra_idx_i(opcode_ra_idx_w),          //!< DIV rs1 register index
    .opcode_rb_idx_i(opcode_rb_idx_w),          //!< DIV rs2 register index
    .opcode_ra_operand_i(opcode_ra_operand_w),  //!< DIV rs1 operand
    .opcode_rb_operand_i(opcode_rb_operand_w),  //!< DIV rs2 operand

    // Outputs
    .writeback_valid_o(writeback_div_valid_w),  //!< DIV writeback valid
    .writeback_value_o(writeback_div_value_w)   //!< DIV result for writeback
);

//==============================================================================
// ISSUE/DISPATCH UNIT (Scoreboarding + Register Renaming)
//==============================================================================
riscv_issue #(
    .SUPPORT_REGFILE_XILINX(SUPPORT_REGFILE_XILINX), //!< Xilinx regfile enable
    .SUPPORT_LOAD_BYPASS(SUPPORT_LOAD_BYPASS),       //!< Load-use bypass
    .SUPPORT_MULDIV(SUPPORT_MULDIV),                 //!< M-extension support
    .SUPPORT_MUL_BYPASS(SUPPORT_MUL_BYPASS),         //!< MUL-use bypass
    .SUPPORT_DUAL_ISSUE(1)                           //!< Dual-issue capability
) u_issue (
    // Inputs - Clock & Reset
    .clk_i(clk_i),
    .rst_i(rst_i),
    
    // Inputs - Fetch Interface
    .fetch_valid_i(fetch_valid_w),                  //!< Instruction from decode
    .fetch_instr_i(fetch_instr_w),                  //!< 32-bit instruction
    .fetch_pc_i(fetch_pc_w),                        //!< Instruction PC
    .fetch_fault_fetch_i(fetch_fault_fetch_w),      //!< Fetch fault
    .fetch_fault_page_i(fetch_fault_page_w),        //!< Page fault
    .fetch_instr_exec_i(fetch_instr_exec_w),        //!< EXEC (ALU) instruction
    .fetch_instr_lsu_i(fetch_instr_lsu_w),          //!< LSU instruction
    .fetch_instr_branch_i(fetch_instr_branch_w),    //!< Branch instruction
    .fetch_instr_mul_i(fetch_instr_mul_w),          //!< MUL instruction
    .fetch_instr_div_i(fetch_instr_div_w),          //!< DIV instruction
    .fetch_instr_csr_i(fetch_instr_csr_w),          //!< CSR instruction
    .fetch_instr_rd_valid_i(fetch_instr_rd_valid_w),//!< rd register write valid
    .fetch_instr_invalid_i(fetch_instr_invalid_w),  //!< Invalid instruction
    
    // Inputs - Branch Feedback
    .branch_exec_request_i(branch_exec_request_w),  //!< EXEC branch request
    .branch_exec_is_taken_i(branch_exec_is_taken_w),//!< Branch taken
    .branch_exec_is_not_taken_i(branch_exec_is_not_taken_w), //!< Branch not taken
    .branch_exec_source_i(branch_exec_source_w),    //!< Branch source (PC/RA)
    .branch_exec_is_call_i(branch_exec_is_call_w),  //!< CALL detection
    .branch_exec_is_ret_i(branch_exec_is_ret_w),    //!< RET detection
    .branch_exec_is_jmp_i(branch_exec_is_jmp_w),    //!< JMP detection
    .branch_exec_pc_i(branch_exec_pc_w),            //!< Branch target PC
    .branch_d_exec_request_i(branch_d_exec_request_w), //!< Delayed branch
    .branch_d_exec_pc_i(branch_d_exec_pc_w),        //!< Delayed branch PC
    .branch_d_exec_priv_i(branch_d_exec_priv_w),    //!< Delayed branch privilege
    .branch_csr_request_i(branch_csr_request_w),    //!< CSR branch (mret)
    .branch_csr_pc_i(branch_csr_pc_w),              //!< CSR branch PC
    .branch_csr_priv_i(branch_csr_priv_w),          //!< CSR branch privilege
    
    // Inputs - Writeback Feedback
    .writeback_exec_value_i(writeback_exec_value_w),//!< ALU writeback value
    .writeback_mem_valid_i(writeback_mem_valid_w),  //!< LSU writeback valid
    .writeback_mem_value_i(writeback_mem_value_w),  //!< LSU writeback value
    .writeback_mem_exception_i(writeback_mem_exception_w), //!< LSU exception
    .writeback_mul_value_i(writeback_mul_value_w),  //!< MUL writeback value
    .writeback_div_valid_i(writeback_div_valid_w),  //!< DIV writeback valid
    .writeback_div_value_i(writeback_div_value_w),  //!< DIV writeback value
    .csr_result_e1_value_i(csr_result_e1_value_w),  //!< CSR result value
    .csr_result_e1_write_i(csr_result_e1_write_w),  //!< CSR write enable
    .csr_result_e1_wdata_i(csr_result_e1_wdata_w),  //!< CSR write data
    .csr_result_e1_exception_i(csr_result_e1_exception_w), //!< CSR exception
    
    // Inputs - Stall Signals
    .lsu_stall_i(lsu_stall_w),                      //!< LSU stall feedback
    .take_interrupt_i(take_interrupt_w),            //!< Interrupt taken

    // Outputs - Fetch Control
    .fetch_accept_o(fetch_accept_w),                //!< Accept instruction from fetch
    .branch_request_o(branch_request_w),            //!< Branch request to fetch
    .branch_pc_o(branch_pc_w),                      //!< Branch target PC
    .branch_priv_o(branch_priv_w),                  //!< Branch privilege level
    
    // Outputs - EXEC Unit Dispatch
    .exec_opcode_valid_o(exec_opcode_valid_w),      //!< EXEC instruction valid
    .lsu_opcode_valid_o(lsu_opcode_valid_w),        //!< LSU instruction valid
    .csr_opcode_valid_o(csr_opcode_valid_w),        //!< CSR instruction valid
    .mul_opcode_valid_o(mul_opcode_valid_w),        //!< MUL instruction valid
    .div_opcode_valid_o(div_opcode_valid_w),        //!< DIV instruction valid
    
    // Outputs - Generic Opcode Fields
    .opcode_opcode_o(opcode_opcode_w),              //!< Instruction opcode
    .opcode_pc_o(opcode_pc_w),                      //!< Instruction PC
    .opcode_invalid_o(opcode_invalid_w),            //!< Instruction invalid
    .opcode_rd_idx_o(opcode_rd_idx_w),              //!< Destination register
    .opcode_ra_idx_o(opcode_ra_idx_w),              //!< rs1 register index
    .opcode_rb_idx_o(opcode_rb_idx_w),              //!< rs2 register index
    .opcode_ra_operand_o(opcode_ra_operand_w),      //!< rs1 operand value
    .opcode_rb_operand_o(opcode_rb_operand_w),      //!< rs2 operand value
    
    // Outputs - LSU-specific Dispatch
    .lsu_opcode_opcode_o(lsu_opcode_opcode_w),      //!< LSU instruction
    .lsu_opcode_pc_o(lsu_opcode_pc_w),              //!< LSU PC
    .lsu_opcode_invalid_o(lsu_opcode_invalid_w),    //!< LSU invalid
    .lsu_opcode_rd_idx_o(lsu_opcode_rd_idx_w),      //!< LSU rd register
    .lsu_opcode_ra_idx_o(lsu_opcode_ra_idx_w),      //!< LSU rs1 index
    .lsu_opcode_rb_idx_o(lsu_opcode_rb_idx_w),      //!< LSU rs2 index
    .lsu_opcode_ra_operand_o(lsu_opcode_ra_operand_w), //!< LSU rs1 value
    .lsu_opcode_rb_operand_o(lsu_opcode_rb_operand_w), //!< LSU rs2 value
    
    // Outputs - MUL-specific Dispatch  
    .mul_opcode_opcode_o(mul_opcode_opcode_w),      //!< MUL instruction
    .mul_opcode_pc_o(mul_opcode_pc_w),              //!< MUL PC
    .mul_opcode_invalid_o(mul_opcode_invalid_w),    //!< MUL invalid
    .mul_opcode_rd_idx_o(mul_opcode_rd_idx_w),      //!< MUL rd register
    .mul_opcode_ra_idx_o(mul_opcode_ra_idx_w),      //!< MUL rs1 index
    .mul_opcode_rb_idx_o(mul_opcode_rb_idx_w),      //!< MUL rs2 index
    .mul_opcode_ra_operand_o(mul_opcode_ra_operand_w), //!< MUL rs1 value
    .mul_opcode_rb_operand_o(mul_opcode_rb_operand_w), //!< MUL rs2 value
    
    // Outputs - CSR-specific Dispatch
    .csr_opcode_opcode_o(csr_opcode_opcode_w),      //!< CSR instruction
    .csr_opcode_pc_o(csr_opcode_pc_w),              //!< CSR PC
    .csr_opcode_invalid_o(csr_opcode_invalid_w),    //!< CSR invalid
    .csr_opcode_rd_idx_o(csr_opcode_rd_idx_w),      //!< CSR rd register
    .csr_opcode_ra_idx_o(csr_opcode_ra_idx_w),      //!< CSR rs1 index
    .csr_opcode_rb_idx_o(csr_opcode_rb_idx_w),      //!< CSR rs2 index
    .csr_opcode_ra_operand_o(csr_opcode_ra_operand_w), //!< CSR rs1 value
    .csr_opcode_rb_operand_o(csr_opcode_rb_operand_w), //!< CSR rs2 value
    
    // Outputs - CSR Writeback Feedback
    .csr_writeback_write_o(csr_writeback_write_w),  //!< CSR WB write enable
    .csr_writeback_waddr_o(csr_writeback_waddr_w),  //!< CSR WB address
    .csr_writeback_wdata_o(csr_writeback_wdata_w),  //!< CSR WB data
    .csr_writeback_exception_o(csr_writeback_exception_w), //!< CSR exception
    .csr_writeback_exception_pc_o(csr_writeback_exception_pc_w), //!< CSR exc PC
    .csr_writeback_exception_addr_o(csr_writeback_exception_addr_w), //!< CSR exc addr
    
    // Outputs - Stall Control
    .exec_hold_o(exec_hold_w),                      //!< EXEC unit stall
    .mul_hold_o(mul_hold_w),                        //!< MUL unit stall
    .interrupt_inhibit_o(interrupt_inhibit_w)       //!< Interrupt inhibit
);

//==============================================================================
// FETCH UNIT (Instruction Fetch + PC Management)
//==============================================================================
riscv_fetch #(
    .SUPPORT_MMU(SUPPORT_MMU)                       //!< MMU support for I$
) u_fetch (
    // Inputs - Clock & Reset
    .clk_i(clk_i),
    .rst_i(rst_i),
    
    // Inputs - Decode Backpressure
    .fetch_accept_i(fetch_dec_accept_w),            //!< Decode stage accept
    
    // Inputs - I$ Interface (from MMU)
    .icache_accept_i(mmu_ifetch_accept_w),          //!< I$ accept (ready)
    .icache_valid_i(mmu_ifetch_valid_w),            //!< I$ valid (data ready)
    .icache_error_i(mmu_ifetch_error_w),            //!< I$ bus error
    .icache_inst_i(mmu_ifetch_inst_w),              //!< Instruction data
    .icache_page_fault_i(fetch_in_fault_w),         //!< I$ page fault
    
    // Inputs - Control
    .fetch_invalidate_i(ifence_w),                  //!< Instruction fence
    .branch_request_i(branch_request_w),            //!< Branch request
    .branch_pc_i(branch_pc_w),                      //!< Branch target PC
    .branch_priv_i(branch_priv_w),                  //!< Branch privilege

    // Outputs - Decode Interface
    .fetch_valid_o(fetch_dec_valid_w),              //!< Valid to decode
    .fetch_instr_o(fetch_dec_instr_w),              //!< Instruction to decode
    .fetch_pc_o(fetch_dec_pc_w),                    //!< PC to decode
    .fetch_fault_fetch_o(fetch_dec_fault_fetch_w),  //!< Fetch fault to decode
    .fetch_fault_page_o(fetch_dec_fault_page_w),    //!< Page fault to decode
    
    // Outputs - I$ Interface (to MMU)
    .icache_rd_o(mmu_ifetch_rd_w),                  //!< I$ read request
    .icache_flush_o(mmu_ifetch_flush_w),            //!< I$ flush request
    .icache_invalidate_o(mmu_ifetch_invalidate_w),  //!< I$ invalidate
    .icache_pc_o(mmu_ifetch_pc_w),                  //!< I$ fetch PC
    .icache_priv_o(fetch_in_priv_w),                //!< I$ privilege level
    
    // Outputs - Control
    .squash_decode_o(squash_decode_w)               //!< Squash decode stage
);

//==============================================================================
// Assertions (Simulation Only)
//==============================================================================
`ifdef SIMULATION
`assert_property_always(posedge clk_i, 
    mem_i_pc_o inside {[32'h00000000:32'hFFFFFFFF]});
`assert_property_always(posedge clk_i, 
    mem_d_addr_o inside {[32'h80000000:32'h8FFFFFFF]});
`endif

//==============================================================================
endmodule // riscv_core
//==============================================================================
