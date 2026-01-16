//==============================================================================
// Module     : riscv_csr_regfile
// 
// Brief      : RISC-V CSR Register File with Privilege Management & Interrupts
// 
// Description: Complete CSR storage and control unit supporting:
// 
//              • Machine Mode (M-mode) - 16+ CSRs (mstatus/mepc/mtvec/mip/mie...)
//              • Supervisor Mode (S-mode) - 8+ CSRs (sstatus/sepc/satp...)
//              • Privilege level transitions (M→S→U)
//              • Interrupt delegation (medeleg/mideleg)
//              • External + Timer interrupts (ROCC, MTIP, MEIP)
//              • Exception handling (precise PC recording)
//              • Cycle counter (mcycle/mcycleh)
//              • SIM_CTRL debug functions (Verilator)
//
// Parameters:
//  SUPPORT_MTIMECMP - Optional MTIMECMP interrupt (1=enabled)
//  SUPPORT_SUPER    - Supervisor mode support (0=M-mode only)
//
//==============================================================================

module riscv_csr_regfile #(
    //==============================================================================
    // Configuration Parameters
    //==============================================================================
    parameter SUPPORT_MTIMECMP = 1, //!< Enable MTIMECMP timer compare interrupt
    parameter SUPPORT_SUPER    = 0  //!< Enable Supervisor mode (S-mode) support
)(
    //==============================================================================
    // Clock & Reset
    //==============================================================================
    input           clk_i,      //!< System clock
    input           rst_i,      //!< Active-high synchronous reset
    
    //==============================================================================
    // External Interrupt Sources
    //==============================================================================
    input           ext_intr_i, //!< External interrupt input (MEIP/SEIP)
    input           timer_intr_i, //!< Timer interrupt input (MTIP/STIP)
    
    //==============================================================================
    // System Configuration
    //==============================================================================
    input  [31:0]   cpu_id_i,   //!< CPU ID (hartid, multi-core support)
    input  [31:0]   misa_i,     //!< MISA register (ISA support bitmap)
    
    //==============================================================================
    // Exception Interface
    //==============================================================================
    input  [5:0]    exception_i,        //!< Exception/Interrupt code
    input  [31:0]   exception_pc_i,     //!< Exception PC (return address)
    input  [31:0]   exception_addr_i,   //!< Faulting address (badaddr)
    
    //==============================================================================
    // CSR Read Port (from CSR instructions: CSRRW/RS/RC/RWI/RSI/RCI)
    //==============================================================================
    input           csr_ren_i,          //!< CSR read enable
    input  [11:0]   csr_raddr_i,        //!< CSR read address (12-bit)
    output [31:0]   csr_rdata_o,        //!< CSR read data
    
    //==============================================================================
    // CSR Write Port (from CSR instructions)
    //==============================================================================
    input  [11:0]   csr_waddr_i,        //!< CSR write address (12-bit)
    input  [31:0]   csr_wdata_i,        //!< CSR write data
    
    //==============================================================================
    // CSR Branch Control (mret/sret/exception vectors)
    //==============================================================================
    output          csr_branch_o,       //!< CSR-generated branch request
    output [31:0]   csr_target_o,       //!< CSR branch target address
    
    //==============================================================================
    // CSR Status Outputs (to pipeline & MMU)
    //==============================================================================
    output [1:0]    priv_o,             //!< Current privilege level (M/S/U)
    output [31:0]   status_o,           //!< mstatus register (interrupt enables)
    output [31:0]   satp_o              //!< SATP register (MMU page table root)
    
    //==============================================================================
    // Masked Interrupt Output (to pipeline issue stage)
    //==============================================================================
    output [31:0]   interrupt_o         //!< Pending + enabled interrupts bitmap
);

//==============================================================================
// Includes
//==============================================================================
`include "riscv_defs.v"                 //!< CSR addresses/masks/constants

//==============================================================================
// CSR Register Storage
//==============================================================================
// Machine Mode CSRs (mandatory)
reg [31:0]  csr_mepc_q;         //!< Machine Exception PC
reg [31:0]  csr_mcause_q;       //!< Machine Cause (interrupt/exception code)
reg [31:0]  csr_sr_q;           //!< MSTATUS (status register)
reg [31:0]  csr_mtvec_q;        //!< Machine Trap Vector
reg [31:0]  csr_mip_q;          //!< Machine Interrupt Pending
reg [31:0]  csr_mie_q;          //!< Machine Interrupt Enable
reg [1:0]   csr_mpriv_q;        //!< Machine Privilege Level (M/S/U)
reg [31:0]  csr_mcycle_q;       //!< Machine Cycle Counter (lower 32-bit)
reg [31:0]  csr_mcycle_h_q;     //!< Machine Cycle Counter (upper 32-bit)
reg [31:0]  csr_mscratch_q;     //!< Machine Scratch Register
reg [31:0]  csr_mtval_q;        //!< Machine Trap Value (badaddr)
reg [31:0]  csr_mtimecmp_q;     //!< Machine Timer Compare (optional)
reg         csr_mtime_ie_q;     //!< Machine Timer Compare Interrupt Enable
reg [31:0]  csr_medeleg_q;      //!< Machine Exception Delegation
reg [31:0]  csr_mideleg_q;      //!< Machine Interrupt Delegation

// Supervisor Mode CSRs (optional)
reg [31:0]  csr_sepc_q;         //!< Supervisor Exception PC
reg [31:0]  csr_stvec_q;        //!< Supervisor Trap Vector
reg [31:0]  csr_scause_q;       //!< Supervisor Cause
reg [31:0]  csr_stval_q;        //!< Supervisor Trap Value
reg [31:0]  csr_satp_q;         //!< Supervisor Address Translation (MMU)
reg [31:0]  csr_sscratch_q;     //!< Supervisor Scratch Register

//==============================================================================
// Interrupt Pending & Masking Logic
//==============================================================================
reg [31:0] irq_pending_r;       // Raw pending interrupts (MIP & MIE)
reg [31:0] irq_masked_r;        // Enabled + delegated interrupts
reg [1:0]  irq_priv_r;          // Target privilege level for interrupt

reg        m_enabled_r;         // Machine interrupts enabled
reg [31:0] m_interrupts_r;      // Machine interrupt bitmap
reg        s_enabled_r;         // Supervisor interrupts enabled
reg [31:0] s_interrupts_r;      // Supervisor interrupt bitmap

always @ * begin
    if (SUPPORT_SUPER) begin
        // Calculate pending interrupts (MIP & MIE intersection)
        irq_pending_r   = (csr_mip_q & csr_mie_q);
        
        // Global interrupt enable per privilege level
        m_enabled_r     = (csr_mpriv_q < `PRIV_MACHINE) || 
                          (csr_mpriv_q == `PRIV_MACHINE && csr_sr_q[`SR_MIE_R]);
        s_enabled_r     = (csr_mpriv_q < `PRIV_SUPER) || 
                          (csr_mpriv_q == `PRIV_SUPER && csr_sr_q[`SR_SIE_R]);
        
        // Delegate interrupts to supervisor (mideleg)
        m_interrupts_r  = m_enabled_r ? (irq_pending_r & ~csr_mideleg_q) : 32'b0;
        s_interrupts_r  = s_enabled_r ? (irq_pending_r &  csr_mideleg_q) : 32'b0;
        
        // Highest priority interrupt
        irq_masked_r    = (|m_interrupts_r) ? m_interrupts_r : s_interrupts_r;
        irq_priv_r      = (|m_interrupts_r) ? `PRIV_MACHINE : `PRIV_SUPER;
    end else begin
        // Machine-only mode (no delegation)
        irq_pending_r   = (csr_mip_q & csr_mie_q);
        irq_masked_r    = csr_sr_q[`SR_MIE_R] ? irq_pending_r : 32'b0;
        irq_priv_r      = `PRIV_MACHINE;
    end
end

// Latch interrupt target privilege level
reg [1:0] irq_priv_q;
always @ (posedge clk_i or posedge rst_i)
    if (rst_i)
        irq_priv_q <= `PRIV_MACHINE;
    else if (|irq_masked_r)
        irq_priv_q <= irq_priv_r;

assign interrupt_o = irq_masked_r; //!< Masked interrupt bitmap to pipeline

//==============================================================================
// MIP Update Control (prevent read-modify-write races)
//==============================================================================
reg csr_mip_upd_q; //!< MIP update pending flag

always @ (posedge clk_i or posedge rst_i) begin
    if (rst_i)
        csr_mip_upd_q <= 1'b0;
    else if ((csr_ren_i && csr_raddr_i == `CSR_MIP) || 
             (csr_ren_i && csr_raddr_i == `CSR_SIP))
        csr_mip_upd_q <= 1'b1;
    else if (csr_waddr_i == `CSR_MIP || csr_waddr_i == `CSR_SIP || (|exception_i))
        csr_mip_upd_q <= 1'b0;
end

wire buffer_mip_w = (csr_ren_i && csr_raddr_i == `CSR_MIP) | 
                    (csr_ren_i && csr_raddr_i == `CSR_SIP) | 
                    csr_mip_upd_q;

//==============================================================================
// CSR Read Port (CSRRW/RS/RC/RWI/RSI/RCI instructions)
//==============================================================================
reg [31:0] rdata_r; //!< Read data multiplexer

always @ * begin
    rdata_r = 32'b0;

    case (csr_raddr_i)
        //==============================================================
        // Machine Mode CSRs (mandatory)
        //==============================================================
        `CSR_MSCRATCH: rdata_r = csr_mscratch_q & `CSR_MSCRATCH_MASK;
        `CSR_MEPC:     rdata_r = csr_mepc_q & `CSR_MEPC_MASK;
        `CSR_MTVEC:    rdata_r = csr_mtvec_q & `CSR_MTVEC_MASK;
        `CSR_MCAUSE:   rdata_r = csr_mcause_q & `CSR_MCAUSE_MASK;
        `CSR_MTVAL:    rdata_r = csr_mtval_q & `CSR_MTVAL_MASK;
        `CSR_MSTATUS:  rdata_r = csr_sr_q & `CSR_MSTATUS_MASK;
        `CSR_MIP:      rdata_r = csr_mip_q & `CSR_MIP_MASK;
        `CSR_MIE:      rdata_r = csr_mie_q & `CSR_MIE_MASK;
        `CSR_MCYCLE,
        `CSR_MTIME:    rdata_r = csr_mcycle_q;
        `CSR_MTIMEH:   rdata_r = csr_mcycle_h_q;
        `CSR_MHARTID:  rdata_r = cpu_id_i;              //!< Read-only hart ID
        `CSR_MISA:     rdata_r = misa_i;                //!< Read-only ISA bitmap
        
        //==============================================================
        // Machine Delegation CSRs (S-mode only)
        //==============================================================
        `CSR_MEDELEG:  rdata_r = SUPPORT_SUPER ? (csr_medeleg_q & `CSR_MEDELEG_MASK) : 32'b0;
        `CSR_MIDELEG:  rdata_r = SUPPORT_SUPER ? (csr_mideleg_q & `CSR_MIDELEG_MASK) : 32'b0;
        
        //==============================================================
        // Non-standard CSRs
        //==============================================================
        `CSR_MTIMECMP: rdata_r = SUPPORT_MTIMECMP ? csr_mtimecmp_q : 32'b0;
        
        //==============================================================
        // Supervisor Mode CSRs (S-mode only)
        //==============================================================
        `CSR_SSTATUS:  rdata_r = SUPPORT_SUPER ? (csr_sr_q & `CSR_SSTATUS_MASK) : 32'b0;
        `CSR_SIP:      rdata_r = SUPPORT_SUPER ? (csr_mip_q & `CSR_SIP_MASK) : 32'b0;
        `CSR_SIE:      rdata_r = SUPPORT_SUPER ? (csr_mie_q & `CSR_SIE_MASK) : 32'b0;
        `CSR_SEPC:     rdata_r = SUPPORT_SUPER ? (csr_sepc_q & `CSR_SEPC_MASK) : 32'b0;
        `CSR_STVEC:    rdata_r = SUPPORT_SUPER ? (csr_stvec_q & `CSR_STVEC_MASK) : 32'b0;
        `CSR_SCAUSE:   rdata_r = SUPPORT_SUPER ? (csr_scause_q & `CSR_SCAUSE_MASK) : 32'b0;
        `CSR_STVAL:    rdata_r = SUPPORT_SUPER ? (csr_stval_q & `CSR_STVAL_MASK) : 32'b0;
        `CSR_SATP:     rdata_r = SUPPORT_SUPER ? (csr_satp_q & `CSR_SATP_MASK) : 32'b0;
        `CSR_SSCRATCH: rdata_r = SUPPORT_SUPER ? (csr_sscratch_q & `CSR_SSCRATCH_MASK) : 32'b0;
        
        default:       rdata_r = 32'b0;
    endcase
end

assign csr_rdata_o = rdata_r;   //!< CSR read data output
assign priv_o      = csr_mpriv_q; //!< Current privilege level
assign status_o    = csr_sr_q;    //!< Status register (mstatus)
assign satp_o      = csr_satp_q;  //!< MMU page table root

//==============================================================================
// CSR Next-State Logic (Write + Exception Handling)
//==============================================================================
// Next-state registers
reg [31:0]  csr_mepc_r,     csr_mcause_r,    csr_mtval_r;
reg [31:0]  csr_sr_r,       csr_mtvec_r,     csr_mip_r;
reg [31:0]  csr_mie_r,      csr_medeleg_r,   csr_mideleg_r;
reg [1:0]   csr_mpriv_r;
reg [31:0]  csr_mcycle_r,   csr_mscratch_r,  csr_mtimecmp_r;
reg         csr_mtime_ie_r;

// Supervisor next-state registers
reg [31:0]  csr_sepc_r,     csr_stvec_r,     csr_scause_r;
reg [31:0]  csr_stval_r,    csr_satp_r,      csr_sscratch_r;

reg [31:0]  csr_mip_next_q; // Pending MIP updates
reg [31:0]  csr_mip_next_r; // Combinatorial MIP next state

// Exception type detection
wire is_exception_w = ((exception_i & `EXCEPTION_TYPE_MASK) == `EXCEPTION_EXCEPTION);
wire exception_s_w  = SUPPORT_SUPER ? 
                      ((csr_mpriv_q <= `PRIV_SUPER) & is_exception_w & 
                       csr_medeleg_q[{1'b0, exception_i[`EXCEPTION_SUBTYPE_R]}) : 1'b0;

always @ * begin
    // Default: hold current state
    csr_mip_next_r  = csr_mip_next_q;
    csr_mepc_r      = csr_mepc_q;
    csr_sr_r        = csr_sr_q;
    csr_mcause_r    = csr_mcause_q;
    csr_mtval_r     = csr_mtval_q;
    csr_mtvec_r     = csr_mtvec_q;
    csr_mip_r       = csr_mip_q;
    csr_mie_r       = csr_mie_q;
    csr_mpriv_r     = csr_mpriv_q;
    csr_mscratch_r  = csr_mscratch_q;
    csr_mcycle_r    = csr_mcycle_q + 32'd1;     //!< Auto-increment cycle counter
    csr_mtimecmp_r  = csr_mtimecmp_q;
    csr_mtime_ie_r  = csr_mtime_ie_q;
    csr_medeleg_r   = csr_medeleg_q;
    csr_mideleg_r   = csr_mideleg_q;
    
    // Supervisor registers (default hold)
    csr_sepc_r      = csr_sepc_q;
    csr_stvec_r     = csr_stvec_q;
    csr_scause_r    = csr_scause_q;
    csr_stval_r     = csr_stval_q;
    csr_satp_r      = csr_satp_q;
    csr_sscratch_r  = csr_sscratch_q;

    //==============================================================
    // INTERRUPT HANDLING (highest priority)
    //==============================================================
    if ((exception_i & `EXCEPTION_TYPE_MASK) == `EXCEPTION_INTERRUPT) begin
        // Machine Mode Interrupt
        if (irq_priv_q == `PRIV_MACHINE) begin
            csr_sr_r[`SR_MPIE_R] = csr_sr_r[`SR_MIE_R];     // Save previous IE
            csr_sr_r[`SR_MPP_R]  = csr_mpriv_q;             // Save previous privilege
            csr_sr_r[`SR_MIE_R]  = 1'b0;                    // Disable interrupts
            csr_mpriv_r          = `PRIV_MACHINE;           // Enter machine mode
            csr_mepc_r           = exception_pc_i;          // Save return PC
            csr_mtval_r          = 32'b0;                   // Clear trap value
            
            // Priority encoded cause
            if (interrupt_o[`IRQ_M_SOFT])
                csr_mcause_r = `MCAUSE_INTERRUPT + 32'd`IRQ_M_SOFT;
            else if (interrupt_o[`IRQ_M_TIMER])
                csr_mcause_r = `MCAUSE_INTERRUPT + 32'd`IRQ_M_TIMER;
            else if (interrupt_o[`IRQ_M_EXT])
                csr_mcause_r = `MCAUSE_INTERRUPT + 32'd`IRQ_M_EXT;
        end
        // Supervisor Mode Interrupt  
        else begin
            csr_sr_r[`SR_SPIE_R] = csr_sr_r[`SR_SIE_R];     // Save previous IE
            csr_sr_r[`SR_SPP_R]  = (csr_mpriv_q == `PRIV_SUPER);
            csr_sr_r[`SR_SIE_R]  = 1'b0;                    // Disable interrupts
            csr_mpriv_r          = `PRIV_SUPER;             // Enter supervisor mode
            csr_sepc_r           = exception_pc_i;          // Save return PC
            csr_stval_r          = 32'b0;
            
            // Priority encoded cause
            if (interrupt_o[`IRQ_S_SOFT])
                csr_scause_r = `MCAUSE_INTERRUPT + 32'd`IRQ_S_SOFT;
            else if (interrupt_o[`IRQ_S_TIMER])
                csr_scause_r = `MCAUSE_INTERRUPT + 32'd`IRQ_S_TIMER;
            else if (interrupt_o[`IRQ_S_EXT])
                csr_scause_r = `MCAUSE_INTERRUPT + 32'd`IRQ_S_EXT;
        end
    end
    
    //==============================================================
    // EXCEPTION RETURN (mret/sret)
    //==============================================================
    else if (exception_i >= `EXCEPTION_ERET_U && exception_i <= `EXCEPTION_ERET_M) begin
        // MRET - Return from Machine Mode
        if (exception_i[1:0] == `PRIV_MACHINE) begin
            csr_mpriv_r          = csr_sr_r[`SR_MPP_R];     // Restore previous privilege
            csr_sr_r[`SR_MIE_R]  = csr_sr_r[`SR_MPIE_R];    // Restore interrupt enable
            csr_sr_r[`SR_MPIE_R] = 1'b1;                    // Enable interrupts
            csr_sr_r[`SR_MPP_R]  = `SR_MPP_U;               // Next trap → User mode
        end
        // SRET - Return from Supervisor Mode
        else begin
            csr_mpriv_r          = csr_sr_r[`SR_SPP_R] ? `PRIV_SUPER : `PRIV_USER;
            csr_sr_r[`SR_SIE_R]  = csr_sr_r[`SR_SPIE_R];    // Restore interrupt enable
            csr_sr_r[`SR_SPIE_R] = 1'b1;                    // Enable interrupts
            csr_sr_r[`SR_SPP_R]  = 1'b0;                    // Next trap → User mode
        end
    end
    
    //==============================================================
    // SUPERVISOR EXCEPTIONS (delegated from M-mode)
    //==============================================================
    else if (is_exception_w && exception_s_w) begin
        // Save previous state
        csr_sr_r[`SR_SPIE_R] = csr_sr_r[`SR_SIE_R];
        csr_sr_r[`SR_SPP_R]  = (csr_mpriv_q == `PRIV_SUPER);
        
        // Disable interrupts, enter supervisor mode
        csr_sr_r[`SR_SIE_R]  = 1'b0;
        csr_mpriv_r          = `PRIV_SUPER;
        csr_sepc_r           = exception_pc_i;
        
        // Record faulting address
        case (exception_i)
            `EXCEPTION_MISALIGNED_FETCH,
            `EXCEPTION_FAULT_FETCH,
            `EXCEPTION_PAGE_FAULT_INST:     csr_stval_r = exception_pc_i;
            `EXCEPTION_ILLEGAL_INSTRUCTION,
            `EXCEPTION_MISALIGNED_LOAD,
            `EXCEPTION_FAULT_LOAD,
            `EXCEPTION_MISALIGNED_STORE,
            `EXCEPTION_FAULT_STORE,
            `EXCEPTION_PAGE_FAULT_LOAD,
            `EXCEPTION_PAGE_FAULT_STORE:    csr_stval_r = exception_addr_i;
            default:                        csr_stval_r = 32'b0;
        endcase
        
        csr_scause_r = {28'b0, exception_i[3:0]};
    end
    
    //==============================================================
    // MACHINE EXCEPTIONS (not delegated)
    //==============================================================
    else if (is_exception_w) begin
        // Save previous state
        csr_sr_r[`SR_MPIE_R] = csr_sr_r[`SR_MIE_R];
        csr_sr_r[`SR_MPP_R]  = csr_mpriv_q;
        
        // Disable interrupts, enter machine mode
        csr_sr_r[`SR_MIE_R]  = 1'b0;
        csr_mpriv_r          = `PRIV_MACHINE;
        csr_mepc_r           = exception_pc_i;
        
        // Record faulting address
        case (exception_i)
            `EXCEPTION_MISALIGNED_FETCH,
            `EXCEPTION_FAULT_FETCH,
            `EXCEPTION_PAGE_FAULT_INST:     csr_mtval_r = exception_pc_i;
            `EXCEPTION_ILLEGAL_INSTRUCTION,
            `EXCEPTION_MISALIGNED_LOAD,
            `EXCEPTION_FAULT_LOAD,
            `EXCEPTION_MISALIGNED_STORE,
            `EXCEPTION_FAULT_STORE,
            `EXCEPTION_PAGE_FAULT_LOAD,
            `EXCEPTION_PAGE_FAULT_STORE:    csr_mtval_r = exception_addr_i;
            default:                        csr_mtval_r = 32'b0;
        endcase
        
        csr_mcause_r = {28'b0, exception_i[3:0]};
    end
    
    //==============================================================
    // CSR WRITE OPERATIONS (CSRRW/RS/RC instructions)
    //==============================================================
    else begin
        case (csr_waddr_i)
            // Machine Mode Writes
            `CSR_MSCRATCH: csr_mscratch_r = csr_wdata_i & `CSR_MSCRATCH_MASK;
            `CSR_MEPC:     csr_mepc_r     = csr_wdata_i & `CSR_MEPC_MASK;
            `CSR_MTVEC:    csr_mtvec_r    = csr_wdata_i & `CSR_MTVEC_MASK;
            `CSR_MCAUSE:   csr_mcause_r   = csr_wdata_i & `CSR_MCAUSE_MASK;
            `CSR_MTVAL:    csr_mtval_r    = csr_wdata_i & `CSR_MTVAL_MASK;
            `CSR_MSTATUS:  csr_sr_r       = csr_wdata_i & `CSR_MSTATUS_MASK;
            `CSR_MIP:      csr_mip_r      = csr_wdata_i & `CSR_MIP_MASK;
            `CSR_MIE:      csr_mie_r      = csr_wdata_i & `CSR_MIE_MASK;
            `CSR_MEDELEG:  csr_medeleg_r  = csr_wdata_i & `CSR_MEDELEG_MASK;
            `CSR_MIDELEG:  csr_mideleg_r  = csr_wdata_i & `CSR_MIDELEG_MASK;
            
            // Non-standard MTIMECMP (auto-generates interrupt)
            `CSR_MTIMECMP: begin
                csr_mtimecmp_r = csr_wdata_i & `CSR_MTIMECMP_MASK;
                csr_mtime_ie_r = 1'b1;
            end
            
            // Supervisor Mode Writes
            `CSR_SEPC:     csr_sepc_r     = csr_wdata_i & `CSR_SEPC_MASK;
            `CSR_STVEC:    csr_stvec_r    = csr_wdata_i & `CSR_STVEC_MASK;
            `CSR_SCAUSE:   csr_scause_r   = csr_wdata_i & `CSR_SCAUSE_MASK;
            `CSR_STVAL:    csr_stval_r    = csr_wdata_i & `CSR_STVAL_MASK;
            `CSR_SATP:     csr_satp_r     = csr_wdata_i & `CSR_SATP_MASK;
            `CSR_SSCRATCH: csr_sscratch_r = csr_wdata_i & `CSR_SSCRATCH_MASK;
            
            // Supervisor views of Machine registers (masked writes)
            `CSR_SSTATUS:  csr_sr_r       = (csr_sr_r & ~`CSR_SSTATUS_MASK) | (csr_wdata_i & `CSR_SSTATUS_MASK);
            `CSR_SIP:      csr_mip_r      = (csr_mip_r & ~`CSR_SIP_MASK) | (csr_wdata_i & `CSR_SIP_MASK);
            `CSR_SIE:      csr_mie_r      = (csr_mie_r & ~`CSR_SIE_MASK) | (csr_wdata_i & `CSR_SIE_MASK);
            
            default: ;
        endcase
    end

    //==============================================================
    // EXTERNAL INTERRUPT SOURCES (auto-set MIP bits)
    //==============================================================
    // External interrupt (MEIP/SEIP routing via mideleg)
    if (ext_intr_i && csr_mideleg_q[`SR_IP_MEIP_R])
        csr_mip_next_r[`SR_IP_SEIP_R] = 1'b1;
    if (ext_intr_i && ~csr_mideleg_q[`SR_IP_MEIP_R])
        csr_mip_next_r[`SR_IP_MEIP_R] = 1'b1;
        
    // Timer interrupt (MTIP/STIP routing via mideleg)  
    if (timer_intr_i && csr_mideleg_q[`SR_IP_MTIP_R])
        csr_mip_next_r[`SR_IP_STIP_R] = 1'b1;
    if (timer_intr_i && ~csr_mideleg_q[`SR_IP_MTIP_R])
        csr_mip_next_r[`SR_IP_MTIP_R] = 1'b1;

    // Optional internal timer compare match
    if (SUPPORT_MTIMECMP && csr_mcycle_q == csr_mtimecmp_q) begin
        if (csr_mideleg_q[`SR_IP_MTIP_R])
            csr_mip_next_r[`SR_IP_STIP_R] = csr_mtime_ie_q;
        else
            csr_mip_next_r[`SR_IP_MTIP_R] = csr_mtime_ie_q;
        csr_mtime_ie_r = 1'b0;  // Clear pending interrupt
    end

    // Apply pending MIP updates
    csr_mip_r = csr_mip_r | csr_mip_next_r;
end

//==============================================================================
// Sequential Logic - Register Updates
//==============================================================================
`ifdef verilator
`define HAS_SIM_CTRL
`endif
`ifdef verilog_sim  
`define HAS_SIM_CTRL
`endif

always @ (posedge clk_i or posedge rst_i) begin
    if (rst_i) begin
        // Reset all Machine CSRs to initial state
        csr_mepc_q         <= 32'b0;
        csr_sr_q           <= 32'b0;
        csr_mcause_q       <= 32'b0;
        csr_mtval_q        <= 32'b0;
        csr_mtvec_q        <= 32'b0;
        csr_mip_q          <= 32'b0;
        csr_mie_q          <= 32'b0;
        csr_mpriv_q        <= `PRIV_MACHINE;        //!< Boot in Machine mode
        csr_mcycle_q       <= 32'b0;
        csr_mcycle_h_q     <= 32'b0;
        csr_mscratch_q     <= 32'b0;
        csr_mtimecmp_q     <= 32'b0;
        csr_mtime_ie_q     <= 1'b0;
        csr_medeleg_q      <= 32'b0;
        csr_mideleg_q      <= 32'b0;
        
        // Reset Supervisor CSRs (if enabled)
        csr_sepc_q         <= 32'b0;
        csr_stvec_q        <= 32'b0;
        csr_scause_q       <= 32'b0;
        csr_stval_q        <= 32'b0;
        csr_satp_q         <= 32'b0;
        csr_sscratch_q     <= 32'b0;
        
        csr_mip_next_q     <= 32'b0;
    end else begin
        // Update Machine CSRs
        csr_mepc_q         <= csr_mepc_r;
        csr_sr_q           <= csr_sr_r;
        csr_mcause_q       <= csr_mcause_r;
        csr_mtval_q        <= csr_mtval_r;
        csr_mtvec_q        <= csr_mtvec_r;
        csr_mip_q          <= csr_mip_r;
        csr_mie_q          <= csr_mie_r;
        csr_mpriv_q        <= SUPPORT_SUPER ? csr_mpriv_r : `PRIV_MACHINE;
        csr_mcycle_q       <= csr_mcycle_r;
        csr_mscratch_q     <= csr_mscratch_r;
        csr_mtimecmp_q     <= SUPPORT_MTIMECMP ? csr_mtimecmp_r : 32'b0;
        csr_mtime_ie_q     <= SUPPORT_MTIMECMP ? csr_mtime_ie_r : 1'b0;
        csr_medeleg_q      <= SUPPORT_SUPER ? (csr_medeleg_r & `CSR_MEDELEG_MASK) : 32'b0;
        csr_mideleg_q      <= SUPPORT_SUPER ? (csr_mideleg_r & `CSR_MIDELEG_MASK) : 32'b0;
        
        // Update Supervisor CSRs (masked writes)
        csr_sepc_q         <= SUPPORT_SUPER ? (csr_sepc_r     & `CSR_SEPC_MASK)     : 32'b0;
        csr_stvec_q        <= SUPPORT_SUPER ? (csr_stvec_r    & `CSR_STVEC_MASK)    : 32'b0;
        csr_scause_q       <= SUPPORT_SUPER ? (csr_scause_r   & `CSR_SCAUSE_MASK)   : 32'b0;
        csr_stval_q        <= SUPPORT_SUPER ? (csr_stval_r    & `CSR_STVAL_MASK)    : 32'b0;
        csr_satp_q         <= SUPPORT_SUPER ? (csr_satp_r     & `CSR_SATP_MASK)     : 32'b0;
        csr_sscratch_q     <= SUPPORT_SUPER ? (csr_sscratch_r & `CSR_SSCRATCH_MASK) : 32'b0;
        
        // Buffer MIP updates during read-modify-write
        csr_mip_next_q     <= buffer_mip_w ? csr_mip_next_r : 32'b0;
        
        // Overflow cycle counter (64-bit)
        if (csr_mcycle_q == 32'hFFFFFFFF)
            csr_mcycle_h_q <= csr_mcycle_h_q + 32'd1;

`ifdef HAS_SIM_CTRL
        // Simulation control functions (Verilator)
        if ((csr_waddr_i == `CSR_DSCRATCH || csr_waddr_i == `CSR_SIM_CTRL) && ~(|exception_i)) begin
            case (csr_wdata_i & 32'hFF000000)
                `CSR_SIM_CTRL_EXIT: begin
                    $finish;
                    $finish;
                end
                `CSR_SIM_CTRL_PUTC: begin
                    $write("%c", csr_wdata_i[7:0]);
                end
            endcase
        end
`endif
    end
end

//==============================================================================
// CSR Branch Generation (Trap Vector + Exception Return)
//==============================================================================
reg        branch_r;        //!< CSR branch request
reg [31:0] branch_target_r; //!< CSR branch target

always @ * begin
    branch_r        = 1'b0;
    branch_target_r = 32'b0;

    //==============================================================
    // INTERRUPT → Trap Vector
    //==============================================================
    if (exception_i == `EXCEPTION_INTERRUPT) begin
        branch_r        = 1'b1;
        branch_target_r = (irq_priv_q == `PRIV_MACHINE) ? csr_mtvec_q : csr_stvec_q;
    end
    
    //==============================================================
    // EXCEPTION RETURN (mret/sret)
    //==============================================================
    else if (exception_i >= `EXCEPTION_ERET_U && exception_i <= `EXCEPTION_ERET_M) begin
        if (exception_i[1:0] == `PRIV_MACHINE) begin
            branch_r        = 1'b1;
            branch_target_r = csr_mepc_q;  //!< Return from machine trap
        end else begin
            branch_r        = 1'b1;
            branch_target_r = csr_sepc_q;  //!< Return from supervisor trap
        end
    end
    
    //==============================================================
    // SUPERVISOR EXCEPTION → stvec
    //==============================================================
    else if (is_exception_w && exception_s_w) begin
        branch_r        = 1'b1;
        branch_target_r = csr_stvec_q;
    end
    
    //==============================================================
    // MACHINE EXCEPTION → mtvec
    //==============================================================
    else if (is_exception_w) begin
        branch_r        = 1'b1;
        branch_target_r = csr_mtvec_q;
    end
    
    //==============================================================
    // FENCE → PC+4 (pipeline flush)
    //==============================================================
    else if (exception_i == `EXCEPTION_FENCE) begin
        branch_r        = 1'b1;
        branch_target_r = exception_pc_i + 32'd4;
    end
end

assign csr_branch_o = branch_r;     //!< Branch request to pipeline
assign csr_target_o = branch_target_r; //!< Branch target address

//==============================================================================
// Verilator Debug Functions
//==============================================================================
`ifdef verilator
function [31:0] get_mcycle; /*verilator public*/
    get_mcycle = csr_mcycle_q;
endfunction
`endif

//==============================================================================
endmodule // riscv_csr_regfile
//==============================================================================

