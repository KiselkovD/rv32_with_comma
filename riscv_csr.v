//==============================================================================
// Module     : riscv_csr
// 
// Brief      : RISC-V CSR Execution Unit (E-Stage)
// 
// Description: Single-cycle CSR instruction execution unit supporting all RISC-V
//              CSR instructions (CSRRW/RS/RC/RWI/RSI/RCI) + system instructions:
// 
//              • ECALL/EBREAK/WFI/FENCE/I/FENCE.VA/SFENCE.VMA
//              • MRET/SRET exception returns
//              • Early exception detection (illegal CSR access, priv violation)
//              • Interrupt pending logic + privilege level translation
//              • MMU control signals (priv/sum/mxr + SATP/TLB flush)
//              • Reset vector injection
// 
// Features:
//  • Precise CSR read-modify-write (set/clr operations)
//  • Early exception generation (E1 stage)
//  • SATP change → TLB flush detection
//  • MPRV privilege masking for MMU
//
//==============================================================================

module riscv_csr #(
    //==============================================================================
    // Configuration Parameters
    //==============================================================================
    parameter SUPPORT_MULDIV = 1,   //!< Enable M-extension (affects MISA)
    parameter SUPPORT_SUPER  = 1    //!< Enable Supervisor mode support
)(
    //==============================================================================
    // Clock & Reset
    //==============================================================================
    input           clk_i,              //!< System clock
    input           rst_i,              //!< Active-high synchronous reset
    
    //==============================================================================
    // External Interrupt
    //==============================================================================
    input           intr_i,             //!< External interrupt request
    
    //==============================================================================
    // Instruction Decode (Pipeline Issue)
    //==============================================================================
    input           opcode_valid_i,     //!< CSR instruction valid
    input  [ 31:0]  opcode_opcode_i,    //!< 32-bit CSR instruction
    input  [ 31:0]  opcode_pc_i,        //!< Instruction PC
    input           opcode_invalid_i,   //!< Illegal instruction flag
    input  [  4:0]  opcode_rd_idx_i,    //!< Destination register index
    input  [  4:0]  opcode_ra_idx_i,    //!< Source register 1 index (rs1)
    input  [  4:0]  opcode_rb_idx_i,    //!< Source register 2 index (rs2)
    input  [ 31:0]  opcode_ra_operand_i,//!< rs1 operand value
    input  [ 31:0]  opcode_rb_operand_i,//!< rs2 operand value
    
    //==============================================================================
    // Writeback Feedback (from WB stage)
    //==============================================================================
    input           csr_writeback_write_i,      //!< CSR writeback valid
    input  [ 11:0]  csr_writeback_waddr_i,      //!< CSR writeback address
    input  [ 31:0]  csr_writeback_wdata_i,      //!< CSR writeback data
    input  [  5:0]  csr_writeback_exception_i,  //!< Writeback exception code
    input  [ 31:0]  csr_writeback_exception_pc_i, //!< WB exception PC
    input  [ 31:0]  csr_writeback_exception_addr_i, //!< WB bad address
    
    //==============================================================================
    // System Configuration
    //==============================================================================
    input  [ 31:0]  cpu_id_i,           //!< CPU ID (hartid)
    input  [ 31:0]  reset_vector_i,     //!< Reset vector PC
    
    //==============================================================================
    // Stall Control
    //==============================================================================
    input           interrupt_inhibit_i,//!< Stall interrupts (pipeline squash)
    
    //==============================================================================
    // E1-Stage Results (CSR ALU)
    //==============================================================================
    output [ 31:0]  csr_result_e1_value_o,  //!< CSR read result
    output          csr_result_e1_write_o,  //!< Result writeback valid
    output [ 31:0]  csr_result_e1_wdata_o,  //!< CSR write data
    output [  5:0]  csr_result_e1_exception_o, //!< Early exception code
    
    //==============================================================================
    // CSR Branch Control (mret/sret/exception vectors)
    //==============================================================================
    output          branch_csr_request_o,   //!< CSR-generated branch
    output [ 31:0]  branch_csr_pc_o,        //!< Branch target PC
    output [  1:0]  branch_csr_priv_o,      //!< Branch privilege level
    
    //==============================================================================
    // Interrupt Control
    //==============================================================================
    output          take_interrupt_o,       //!< Take pending interrupt
    
    //==============================================================================
    // Pipeline Control
    //==============================================================================
    output          ifence_o,               //!< Instruction fence (I$ flush)
    
    //==============================================================================
    // MMU Interface
    //==============================================================================
    output [  1:0]  mmu_priv_d_o,           //!< Data privilege level (MPRV)
    output          mmu_sum_o,              //!< SUM (Supervisor User Memory)
    output          mmu_mxr_o,              //!< MXR (Execute from read-only)
    output          mmu_flush_o,            //!< TLB flush request
    output [ 31:0]  mmu_satp_o              //!< SATP register (page table root)
);

//==============================================================================
// Includes
//==============================================================================
`include "riscv_defs.v"                     //!< CSR constants/opcodes

//==============================================================================
// CSR Instruction Decode
//==============================================================================
// System instructions
wire ecall_w      = opcode_valid_i && ((opcode_opcode_i & `INST_ECALL_MASK)  == `INST_ECALL);     //!< ECALL
wire ebreak_w     = opcode_valid_i && ((opcode_opcode_i & `INST_EBREAK_MASK) == `INST_EBREAK);    //!< EBREAK
wire eret_w       = opcode_valid_i && ((opcode_opcode_i & `INST_ERET_MASK)   == `INST_ERET);      //!< MRET/SRET
wire [1:0] eret_priv_w = opcode_opcode_i[29:28]; //!< Return privilege level

// CSR read-modify-write instructions
wire csrrw_w      = opcode_valid_i && ((opcode_opcode_i & `INST_CSRRW_MASK)  == `INST_CSRRW);     //!< CSRRW
wire csrrs_w      = opcode_valid_i && ((opcode_opcode_i & `INST_CSRRS_MASK)  == `INST_CSRRS);     //!< CSRRS
wire csrrc_w      = opcode_valid_i && ((opcode_opcode_i & `INST_CSRRC_MASK)  == `INST_CSRRC);     //!< CSRRC
wire csrrwi_w     = opcode_valid_i && ((opcode_opcode_i & `INST_CSRRWI_MASK) == `INST_CSRRWI);    //!< CSRRWI
wire csrrsi_w     = opcode_valid_i && ((opcode_opcode_i & `INST_CSRRSI_MASK) == `INST_CSRRSI);    //!< CSRRSI
wire csrrci_w     = opcode_valid_i && ((opcode_opcode_i & `INST_CSRRCI_MASK) == `INST_CSRRCI);    //!< CSRRCI

// Fence instructions
wire wfi_w        = opcode_valid_i && ((opcode_opcode_i & `INST_WFI_MASK)    == `INST_WFI);       //!< WFI
wire fence_w      = opcode_valid_i && ((opcode_opcode_i & `INST_FENCE_MASK)  == `INST_FENCE);     //!< FENCE
wire sfence_w     = opcode_valid_i && ((opcode_opcode_i & `INST_SFENCE_MASK) == `INST_SFENCE);    //!< SFENCE.VMA
wire ifence_w_int = opcode_valid_i && ((opcode_opcode_i & `INST_IFENCE_MASK) == `INST_IFENCE);    //!< IFENCE

//==============================================================================
// CSR Access Control Logic
//==============================================================================
wire [1:0] current_priv_w;  //!< Current privilege level (from CSR file)
reg  [1:0] csr_priv_r;      //!< CSR target privilege [29:28]
reg         csr_readonly_r; //!< Read-only CSR (funct3[1:0]==3)
reg         csr_write_r;    //!< CSR write operation (rs1!=x0 or CSRRW/I)
reg         set_r;          //!< Set bits (CSRRS/RSI)
reg         clr_r;          //!< Clear bits (CSRRC/RCI)
reg         csr_fault_r;    //!< CSR access violation

reg  [31:0] data_r;         //!< Write data (rs1 or uimm[4:0])

always @ * begin
    // CSR operation decode
    set_r           = csrrw_w | csrrs_w | csrrwi_w | csrrsi_w;  //!< Bit set operations
    clr_r           = csrrw_w | csrrc_w | csrrwi_w | csrrci_w;  //!< Bit clear operations
    
    // CSR instruction fields
    csr_priv_r      = opcode_opcode_i[29:28];                   //!< CSR privilege bits
    csr_readonly_r  = (opcode_opcode_i[31:30] == 2'd3);         //!< Read-only CSR (funct3==3)
    csr_write_r     = (opcode_ra_idx_i != 5'b0) | csrrw_w | csrrwi_w; //!< Write operation
    
    // Write data source (rs1 vs immediate)
    data_r          = (csrrwi_w | csrrsi_w | csrrci_w) ? 
                      {27'b0, opcode_ra_idx_i} : opcode_ra_operand_i; //!< uimm[4:0] vs rs1

    // CSR access fault detection
    csr_fault_r     = SUPPORT_SUPER ? 
                      (opcode_valid_i && (set_r | clr_r) && 
                       ((csr_write_r && csr_readonly_r) || (current_priv_w < csr_priv_r))) : 1'b0;
                      //!< Write to RO CSR || insufficient privilege
end

//==============================================================================
// SATP Update Detection (TLB Flush)
//==============================================================================
wire satp_update_w = (opcode_valid_i && (set_r || clr_r) && csr_write_r && 
                      (opcode_opcode_i[31:20] == `CSR_SATP)); //!< SATP write → TLB flush

//==============================================================================
// CSR Register File Instance
//==============================================================================
wire        timer_irq_w    = 1'b0;          //!< Internal timer IRQ (unused)
wire [31:0] misa_w         = SUPPORT_MULDIV ? 
                             (`MISA_RV32 | `MISA_RVI | `MISA_RVM) : 
                             (`MISA_RV32 | `MISA_RVI); //!< MISA bitmap
wire [31:0] csr_rdata_w;                    //!< CSR read data
wire        csr_branch_w;                   //!< CSR branch request
wire [31:0] csr_target_w;                   //!< CSR branch target
wire [31:0] interrupt_w;                    //!< Pending interrupts
wire [31:0] status_reg_w;                   //!< mstatus register
wire [31:0] satp_reg_w;                     //!< SATP register

// CSR register file instantiation
riscv_csr_regfile #(
    .SUPPORT_MTIMECMP(1),                   //!< Enable MTIMECMP
    .SUPPORT_SUPER(SUPPORT_SUPER)           //!< Supervisor mode support
) u_csrfile (
    // Clock & Reset
    .clk_i(clk_i),
    .rst_i(rst_i),
    
    // External Interrupts
    .ext_intr_i(intr_i),
    .timer_intr_i(timer_irq_w),
    .cpu_id_i(cpu_id_i),
    .misa_i(misa_w),
    
    // CSR Read Port (combinatorial)
    .csr_ren_i(opcode_valid_i),
    .csr_raddr_i(opcode_opcode_i[31:20]),   //!< CSR address [11:0]
    .csr_rdata_o(csr_rdata_w),
    
    // Exception Interface (from WB stage)
    .exception_i(csr_writeback_exception_i),
    .exception_pc_i(csr_writeback_exception_pc_i),
    .exception_addr_i(csr_writeback_exception_addr_i),
    
    // CSR Write Port (from WB stage)
    .csr_waddr_i(csr_writeback_write_i ? csr_writeback_waddr_i : 12'b0),
    .csr_wdata_i(csr_writeback_wdata_i),
    
    // CSR Branch Control
    .csr_branch_o(csr_branch_w),
    .csr_target_o(csr_target_w),
    
    // Status Registers
    .priv_o(current_priv_w),                //!< Current privilege M/S/U
    .status_o(status_reg_w),
    .satp_o(satp_reg_w),
    
    // Interrupt Output
    .interrupt_o(interrupt_w)               //!< Pending + enabled interrupts
);

//==============================================================================
// E1-Stage CSR Results & Early Exceptions
//==============================================================================
// Pipeline registers (E1 stage)
reg                     rd_valid_e1_q;      //!< Result valid
reg  [ 31:0]            rd_result_e1_q;     //!< Read result (rd)
reg  [ 31:0]            csr_wdata_e1_q;     //!< CSR write data
reg  [`EXCEPTION_W-1:0] exception_e1_q;     //!< Early exception code

// Early exception: wrong privilege xRET
wire eret_fault_w = eret_w && (current_priv_w < eret_priv_w);

always @ (posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        rd_valid_e1_q   <= 1'b0;
        rd_result_e1_q  <= 32'b0;
        csr_wdata_e1_q  <= 32'b0;
        exception_e1_q  <= `EXCEPTION_W'b0;
    end else if (opcode_valid_i) begin
        // Result valid (no fault)
        rd_valid_e1_q   <= (set_r || clr_r) && ~csr_fault_r;
        
        // Result data (CSR value or invalid instr for mtval)
        if (opcode_invalid_i || csr_fault_r || eret_fault_w)
            rd_result_e1_q <= opcode_opcode_i;  //!< Record instr for mtval
        else
            rd_result_e1_q <= csr_rdata_w;      //!< Normal CSR read
        
        //==============================================================
        // EARLY EXCEPTION PRIORITY ENCODING
        //==============================================================
        if ((opcode_opcode_i & `INST_ECALL_MASK) == `INST_ECALL)
            exception_e1_q <= `EXCEPTION_ECALL + {4'b0, current_priv_w}; //!< ECALL
        else if (eret_fault_w)
            exception_e1_q <= `EXCEPTION_ILLEGAL_INSTRUCTION;            //!< Wrong priv xRET
        else if ((opcode_opcode_i & `INST_ERET_MASK) == `INST_ERET)
            exception_e1_q <= `EXCEPTION_ERET_U + {4'b0, eret_priv_w};   //!< Valid xRET
        else if ((opcode_opcode_i & `INST_EBREAK_MASK) == `INST_EBREAK)
            exception_e1_q <= `EXCEPTION_BREAKPOINT;                     //!< EBREAK
        else if (opcode_invalid_i || csr_fault_r)
            exception_e1_q <= `EXCEPTION_ILLEGAL_INSTRUCTION;            //!< Illegal CSR access
        else if (satp_update_w || ifence_w_int || sfence_w)
            exception_e1_q <= `EXCEPTION_FENCE;                          //!< Fence/TLB flush
        else
            exception_e1_q <= `EXCEPTION_W'b0;
        
        //==============================================================
        // CSR WRITE DATA (read-modify-write)
        //==============================================================
        if (set_r && clr_r)
            csr_wdata_e1_q <= data_r;                                   //!< Write rs1/uimm
        else if (set_r)
            csr_wdata_e1_q <= csr_rdata_w | data_r;                     //!< CSR |= rs1/uimm
        else if (clr_r)
            csr_wdata_e1_q <= csr_rdata_w & ~data_r;                    //!< CSR &= ~rs1/uimm
    end else begin
        // Bubble (stall/squash)
        rd_valid_e1_q   <= 1'b0;
        rd_result_e1_q  <= 32'b0;
        csr_wdata_e1_q  <= 32'b0;
        exception_e1_q  <= `EXCEPTION_W'b0;
    end
end

// E1-stage outputs
assign csr_result_e1_value_o     = rd_result_e1_q;      //!< rd writeback value
assign csr_result_e1_write_o     = rd_valid_e1_q;       //!< rd writeback valid
assign csr_result_e1_wdata_o     = csr_wdata_e1_q;      //!< CSR write data
assign csr_result_e1_exception_o = exception_e1_q;      //!< Early exception

//==============================================================================
// Interrupt Launch Control
//==============================================================================
reg take_interrupt_q;

always @ (posedge clk_i or posedge rst_i) begin
    if (rst_i)
        take_interrupt_q <= 1'b0;
    else
        take_interrupt_q <= (|interrupt_w) & ~interrupt_inhibit_i; //!< Pending & !stalled
end

assign take_interrupt_o = take_interrupt_q; //!< Take interrupt signal

//==============================================================================
// TLB Flush Control (SATP change + SFENCE.VMA)
//==============================================================================
reg tlb_flush_q;

always @ (posedge clk_i or posedge rst_i) begin
    if (rst_i)
        tlb_flush_q <= 1'b0;
    else
        tlb_flush_q <= satp_update_w || sfence_w; //!< SATP write || SFENCE.VMA
end

assign mmu_flush_o = tlb_flush_q;

//==============================================================================
// Instruction Fence Control (IFENCE)
//==============================================================================
reg ifence_q;

always @ (posedge clk_i or posedge rst_i) begin
    if (rst_i)
        ifence_q <= 1'b0;
    else
        ifence_q <= ifence_w_int;
end

assign ifence_o = ifence_q; //!< I$ + TLB instruction fetch flush

//==============================================================================
// CSR Branch Generation (Reset + Traps + Returns)
//==============================================================================
reg        branch_q;        //!< Branch request
reg [31:0] branch_target_q; //!< Branch target PC
reg        reset_q;         //!< Reset sequence active

always @ (posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        branch_target_q <= 32'b0;
        branch_q        <= 1'b0;
        reset_q         <= 1'b1;
    end else if (reset_q) begin
        // Reset vector injection
        branch_target_q <= reset_vector_i;
        branch_q        <= 1'b1;
        reset_q         <= 1'b0;
    end else begin
        // CSR-generated branches (mret/sret/exception vectors)
        branch_q        <= csr_branch_w;
        branch_target_q <= csr_target_w;
    end
end

assign branch_csr_request_o = branch_q;                     //!< Branch request
assign branch_csr_pc_o      = branch_target_q;              //!< Branch target
assign branch_csr_priv_o    = satp_reg_w[`SATP_MODE_R] ? 
                              current_priv_w : `PRIV_MACHINE; //!< Branch privilege

//==============================================================================
// MMU Control Signals (mstatus + SATP)
//==============================================================================
// MPRV: Use MPP privilege for memory access (instead of current)
assign mmu_priv_d_o = status_reg_w[`SR_MPRV_R] ? 
                      status_reg_w[`SR_MPP_R] : current_priv_w;

assign mmu_satp_o   = satp_reg_w;       //!< Page table root
assign mmu_sum_o    = status_reg_w[`SR_SUM_R]; //!< Supervisor User Memory access
assign mmu_mxr_o    = status_reg_w[`SR_MXR_R]; //!< Execute from read-only pages

//==============================================================================
endmodule // riscv_csr
//==============================================================================
