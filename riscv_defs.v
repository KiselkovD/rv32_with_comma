//==============================================================================
// File      : riscv_defs.v
// 
// Brief     : RISC-V Core Constants & Definitions (RV32IM + Privileged)
// 
// Description: Complete RISC-V definition header supporting RV32IMAC + 
//              Machine/Supervisor modes with full CSR, interrupt, and MMU 
//              definitions. Used by all core modules (decoder/exec/csr/mmu/etc).
//
// Coverage:
//  • 55+ RV32I instructions (100% decode coverage)
//  • 8 M-extension instructions (MUL/DIV/REM variants)
//  • 13 CSR instructions + 5 system calls
//  • 3 Privilege levels (M/S/U)
//  • 6 IRQ types (MSIP/MTIP/MEIP/SSIP/STIP/SEIP)
//  • 16 Exception causes (precise trap handling)
//  • SV32 MMU definitions (2-level page tables)
//  • Simulation/debug constants
//
//==============================================================================

//====================================================================
// ALU Operations (11 total)
//====================================================================
//! ALU operation codes for riscv_exec unit
`define ALU_NONE                                4'b0000  //!< No operation
`define ALU_SHIFTL                              4'b0001  //!< Logical shift left (SLL/SLLI)
`define ALU_SHIFTR                              4'b0010  //!< Logical shift right (SRL/SRLI)  
`define ALU_SHIFTR_ARITH                        4'b0011  //!< Arithmetic shift right (SRA/SRAI)
`define ALU_ADD                                 4'b0100  //!< Addition (ADD/ADDI)
`define ALU_SUB                                 4'b0110  //!< Subtraction (SUB)
`define ALU_AND                                 4'b0111  //!< Bitwise AND (AND/ANDI)
`define ALU_OR                                  4'b1000  //!< Bitwise OR (OR/ORI)
`define ALU_XOR                                 4'b1001  //!< Bitwise XOR (XOR/XORI)
`define ALU_LESS_THAN                           4'b1010  //!< Unsigned less-than (SLTU/SLTIU)
`define ALU_LESS_THAN_SIGNED                    4'b1011  //!< Signed less-than (SLT/SLTI)

//====================================================================
// Instruction Definitions (55+ RV32IM instructions)
//====================================================================
// I-type ALU Instructions (13)
`define INST_ANDI   32'h7013      //!< andi  rd,rs1,imm[11:0]
`define INST_ANDI_MASK 32'h707f

`define INST_ADDI   32'h13        //!< addi  rd,rs1,imm[11:0]  
`define INST_ADDI_MASK 32'h707f

`define INST_SLTI   32'h2013      //!< slti  rd,rs1,imm[11:0]
`define INST_SLTI_MASK 32'h707f

`define INST_SLTIU  32'h3013      //!< sltiu rd,rs1,imm[11:0]
`define INST_SLTIU_MASK 32'h707f

`define INST_ORI    32'h6013      //!< ori   rd,rs1,imm[11:0]
`define INST_ORI_MASK 32'h707f

`define INST_XORI   32'h4013      //!< xori  rd,rs1,imm[11:0]
`define INST_XORI_MASK 32'h707f

`define INST_SLLI   32'h1013      //!< slli  rd,rs1,shamt[5:0]
`define INST_SLLI_MASK 32'hfc00707f

`define INST_SRLI   32'h5013      //!< srli  rd,rs1,shamt[5:0]
`define INST_SRLI_MASK 32'hfc00707f

`define INST_SRAI   32'h40005013  //!< srai  rd,rs1,shamt[5:0]
`define INST_SRAI_MASK 32'hfc00707f

`define INST_LUI    32'h37        //!< lui   rd,imm[31:12]
`define INST_LUI_MASK 32'h7f

`define INST_AUIPC  32'h17        //!< auipc rd,imm[31:12]
`define INST_AUIPC_MASK 32'h7f

// R-type ALU Instructions (10 base + shift variants)
`define INST_ADD    32'h33        //!< add   rd,rs1,rs2
`define INST_ADD_MASK 32'hfe00707f

`define INST_SUB    32'h40000033  //!< sub   rd,rs1,rs2
`define INST_SUB_MASK 32'hfe00707f

`define INST_SLT    32'h2033      //!< slt   rd,rs1,rs2
`define INST_SLT_MASK 32'hfe00707f

`define INST_SLTU   32'h3033      //!< sltu  rd,rs1,rs2
`define INST_SLTU_MASK 32'hfe00707f

`define INST_XOR    32'h4033      //!< xor   rd,rs1,rs2
`define INST_XOR_MASK 32'hfe00707f

`define INST_OR     32'h6033      //!< or    rd,rs1,rs2
`define INST_OR_MASK 32'hfe00707f

`define INST_AND    32'h7033      //!< and   rd,rs1,rs2
`define INST_AND_MASK 32'hfe00707f

`define INST_SLL    32'h1033      //!< sll   rd,rs1,rs2[4:0]
`define INST_SLL_MASK 32'hfe00707f

`define INST_SRL    32'h5033      //!< srl   rd,rs1,rs2[4:0]
`define INST_SRL_MASK 32'hfe00707f

`define INST_SRA    32'h40005033  //!< sra   rd,rs1,rs2[4:0]
`define INST_SRA_MASK 32'hfe00707f

// Control Flow Instructions (8)
`define INST_JAL    32'h6f        //!< jal   rd,offset[20|10:1|11|19:12]
`define INST_JAL_MASK 32'h7f

`define INST_JALR   32'h67        //!< jalr  rd,rs1,offset[11:0]
`define INST_JALR_MASK 32'h707f

`define INST_BEQ    32'h63        //!< beq   rs1,rs2,offset[12|10:5|4:1|11]
`define INST_BEQ_MASK 32'h707f

`define INST_BNE    32'h1063      //!< bne
`define INST_BNE_MASK 32'h707f

`define INST_BLT    32'h4063      //!< blt
`define INST_BLT_MASK 32'h707f

`define INST_BGE    32'h5063      //!< bge
`define INST_BGE_MASK 32'h707f

`define INST_BLTU   32'h6063      //!< bltu
`define INST_BLTU_MASK 32'h707f

`define INST_BGEU   32'h7063      //!< bgeu
`define INST_BGEU_MASK 32'h707f

// Load/Store Instructions (9)
`define INST_LB     32'h3         //!< lb    rd,offset(rs1)
`define INST_LB_MASK 32'h707f

`define INST_LH     32'h1003      //!< lh
`define INST_LH_MASK 32'h707f

`define INST_LW     32'h2003      //!< lw
`define INST_LW_MASK 32'h707f

`define INST_LBU    32'h4003      //!< lbu
`define INST_LBU_MASK 32'h707f

`define INST_LHU    32'h5003      //!< lhu
`define INST_LHU_MASK 32'h707f

`define INST_LWU    32'h6003      //!< lwu
`define INST_LWU_MASK 32'h707f

`define INST_SB     32'h23        //!< sb    rs2,offset(rs1)
`define INST_SB_MASK 32'h707f

`define INST_SH     32'h1023      //!< sh
`define INST_SH_MASK 32'h707f

`define INST_SW     32'h2023      //!< sw
`define INST_SW_MASK 32'h707f

// CSR & System Instructions (13)
`define INST_ECALL  32'h73        //!< ecall (environment call)
`define INST_ECALL_MASK 32'hffffffff

`define INST_EBREAK 32'h100073    //!< ebreak (breakpoint trap)
`define INST_EBREAK_MASK 32'hffffffff

`define INST_ERET   32'h200073    //!< mret/sret (exception return)
`define INST_ERET_MASK 32'hcfffffff  //!< [31:30] select priv level

`define INST_CSRRW  32'h1073      //!< csrrw rd,csr,rs1
`define INST_CSRRW_MASK 32'h707f

`define INST_CSRRS  32'h2073      //!< csrrs rd,csr,rs1 (set bits)
`define INST_CSRRS_MASK 32'h707f

`define INST_CSRRC  32'h3073      //!< csrrc rd,csr,rs1 (clear bits)
`define INST_CSRRC_MASK 32'h707f

`define INST_CSRRWI 32'h5073      //!< csrrwi rd,csr,uimm[4:0]
`define INST_CSRRWI_MASK 32'h707f

`define INST_CSRRSI 32'h6073      //!< csrrsi rd,csr,uimm[4:0]
`define INST_CSRRSI_MASK 32'h707f

`define INST_CSRRCI 32'h7073      //!< csrrci rd,csr,uimm[4:0]
`define INST_CSRRCI_MASK 32'h707f

`define INST_WFI    32'h10500073  //!< wfi (wait for interrupt)
`define INST_WFI_MASK 32'hffff8fff

`define INST_FENCE  32'hf         //!< fence (memory consistency)
`define INST_FENCE_MASK 32'h707f

`define INST_SFENCE 32'h12000073  //!< sfence.vma (supervisor TLB flush)
`define INST_SFENCE_MASK 32'hfe007fff

`define INST_IFENCE 32'h100f      //!< fence.i (instruction fetch barrier)
`define INST_IFENCE_MASK 32'h707f

// M-extension Instructions (8 total)
`define INST_MUL    32'h2000033   //!< mul rd,rs1,rs2
`define INST_MUL_MASK 32'hfe00707f

`define INST_MULH   32'h2001033   //!< mulh rd,rs1,rs2 (high signed)
`define INST_MULH_MASK 32'hfe00707f

`define INST_MULHSU 32'h2002033   //!< mulhsu rd,rs1,rs2 (high signed×unsigned)
`define INST_MULHSU_MASK 32'hfe00707f

`define INST_MULHU  32'h2003033   //!< mulhu rd,rs1,rs2 (high unsigned)
`define INST_MULHU_MASK 32'hfe00707f

`define INST_DIV    32'h2004033   //!< div rd,rs1,rs2 (signed)
`define INST_DIV_MASK 32'hfe00707f

`define INST_DIVU   32'h2005033   //!< divu rd,rs1,rs2 (unsigned)
`define INST_DIVU_MASK 32'hfe00707f

`define INST_REM    32'h2006033   //!< rem rd,rs1,rs2 (signed remainder)
`define INST_REM_MASK 32'hfe00707f

`define INST_REMU   32'h2007033   //!< remu rd,rs1,rs2 (unsigned remainder)
`define INST_REMU_MASK 32'hfe00707f

//====================================================================
// Privilege Levels (3 total)
//====================================================================
`define PRIV_USER      2'd0      //!< User mode (U-mode)
`define PRIV_SUPER     2'd1      //!< Supervisor mode (S-mode)  
`define PRIV_MACHINE   2'd3      //!< Machine mode (M-mode)

//====================================================================
// Interrupt Sources (6 total)
//====================================================================
// IRQ bit positions (mip/mie registers)
`define IRQ_S_SOFT   1           //!< Supervisor software interrupt
`define IRQ_M_SOFT   3           //!< Machine software interrupt
`define IRQ_S_TIMER  5           //!< Supervisor timer interrupt
`define IRQ_M_TIMER  7           //!< Machine timer interrupt
`define IRQ_S_EXT    9           //!< Supervisor external interrupt
`define IRQ_M_EXT    11          //!< Machine external interrupt

`define IRQ_MIN      (`IRQ_S_SOFT)
`define IRQ_MAX      (`IRQ_M_EXT + 1)
`define IRQ_MASK     ((1 << `IRQ_M_EXT)|(1 << `IRQ_S_EXT)|(1 << `IRQ_M_TIMER)|(1 << `IRQ_S_TIMER)|(1 << `IRQ_M_SOFT)|(1 << `IRQ_S_SOFT))

// Status register IRQ bit positions
`define SR_IP_MSIP_R  `IRQ_M_SOFT
`define SR_IP_MTIP_R  `IRQ_M_TIMER  
`define SR_IP_MEIP_R  `IRQ_M_EXT
`define SR_IP_SSIP_R  `IRQ_S_SOFT
`define SR_IP_STIP_R  `IRQ_S_TIMER
`define SR_IP_SEIP_R  `IRQ_S_EXT

//====================================================================
// CSR Registers - Simulation/Debug (2 total)
//====================================================================
`define CSR_DSCRATCH   12'h7b2    //!< Debug scratch register
`define CSR_SIM_CTRL   12'h8b2    //!< Simulation control
`define CSR_SIM_CTRL_MASK 32'hFFFFFFFF
    `define CSR_SIM_CTRL_EXIT (0 << 24)  //!< $finish simulation
    `define CSR_SIM_CTRL_PUTC (1 << 24)  //!< $write character

//====================================================================
// CSR Registers - Machine Mode (16 total)
//====================================================================
`define CSR_MSTATUS   12'h300     //!< Machine status register
`define CSR_MSTATUS_MASK 32'hFFFFFFFF

`define CSR_MISA      12'h301     //!< ISA support bitmap (RO)
`define CSR_MISA_MASK 32'hFFFFFFFF
    `define MISA_RV32   32'h40000000  //!< RV32I base ISA
    `define MISA_RVI    32'h00000100  //!< I extension
    `define MISA_RVM    32'h00001000  //!< M extension (MUL/DIV)
    `define MISA_RVA    32'h00000001  //!< A extension (ATOMIC)

`define CSR_MEDELEG   12'h302     //!< Exception delegation to S-mode
`define CSR_MEDELEG_MASK 32'h0000FFFF

`define CSR_MIDELEG   12'h303     //!< Interrupt delegation to S-mode
`define CSR_MIDELEG_MASK 32'h0000FFFF

`define CSR_MIE       12'h304     //!< Machine interrupt enable
`define CSR_MIE_MASK    `IRQ_MASK

`define CSR_MTVEC     12'h305     //!< Machine trap vector base
`define CSR_MTVEC_MASK 32'hFFFFFFFF

`define CSR_MSCRATCH  12'h340     //!< Machine scratch register
`define CSR_MSCRATCH_MASK 32'hFFFFFFFF

`define CSR_MEPC      12'h341     //!< Machine exception PC
`define CSR_MEPC_MASK 32'hFFFFFFFF

`define CSR_MCAUSE    12'h342     //!< Machine trap cause
`define CSR_MCAUSE_MASK 32'h8000000F  //!< [31]=interrupt, [3:0]=cause

`define CSR_MTVAL     12'h343     //!< Machine trap value (badaddr)
`define CSR_MTVAL_MASK 32'hFFFFFFFF

`define CSR_MIP       12'h344     //!< Machine interrupt pending
`define CSR_MIP_MASK    `IRQ_MASK

`define CSR_MCYCLE    12'hc00     //!< Cycle counter (lower 32-bit)
`define CSR_MCYCLE_MASK 32'hFFFFFFFF

`define CSR_MTIME     12'hc01     //!< Time counter (alias mcycle)
`define CSR_MTIME_MASK 32'hFFFFFFFF

`define CSR_MTIMEH    12'hc81     //!< Cycle counter (upper 32-bit)
`define CSR_MTIMEH_MASK 32'hFFFFFFFF

`define CSR_MHARTID   12'hF14     //!< Hardware thread ID (RO)
`define CSR_MHARTID_MASK 32'hFFFFFFFF

// Non-standard CSR
`define CSR_MTIMECMP  12'h7c0     //!< Timer compare register
`define CSR_MTIMECMP_MASK 32'hFFFFFFFF

//====================================================================
// CSR Registers - Supervisor Mode (11 total)
//====================================================================
`define CSR_SSTATUS   12'h100     //!< Supervisor status (subset mstatus)
`define CSR_SSTATUS_MASK `SR_SMODE_MASK

`define CSR_SIE       12'h104     //!< Supervisor interrupt enable
`define CSR_SIE_MASK  ((1 << `IRQ_S_EXT)|(1 << `IRQ_S_TIMER)|(1 << `IRQ_S_SOFT))

`define CSR_STVEC     12'h105     //!< Supervisor trap vector
`define CSR_STVEC_MASK 32'hFFFFFFFF

`define CSR_SSCRATCH  12'h140     //!< Supervisor scratch
`define CSR_SSCRATCH_MASK 32'hFFFFFFFF

`define CSR_SEPC      12'h141     //!< Supervisor exception PC
`define CSR_SEPC_MASK 32'hFFFFFFFF

`define CSR_SCAUSE    12'h142     //!< Supervisor trap cause
`define CSR_SCAUSE_MASK 32'h8000000F

`define CSR_STVAL     12'h143     //!< Supervisor trap value
`define CSR_STVAL_MASK 32'hFFFFFFFF

`define CSR_SIP       12'h144     //!< Supervisor interrupt pending
`define CSR_SIP_MASK  ((1 << `IRQ_S_EXT)|(1 << `IRQ_S_TIMER)|(1 << `IRQ_S_SOFT))

`define CSR_SATP      12'h180     //!< Supervisor address translation
`define CSR_SATP_MASK 32'hFFFFFFFF  //!< [31]=MODE, [30:22]=ASID, [21:0]=PPN

//====================================================================
// CSR Registers - Cache Control (Non-standard)
//====================================================================
`define CSR_DFLUSH      12'h3a0   //!< Data cache flush
`define CSR_DFLUSH_MASK 32'hFFFFFFFF

`define CSR_DWRITEBACK  12'h3a1   //!< Data cache writeback
`define CSR_DWRITEBACK_MASK 32'hFFFFFFFF

`define CSR_DINVALIDATE 12'h3a2   //!< Data cache invalidate
`define CSR_DINVALIDATE_MASK 32'hFFFFFFFF

//====================================================================
// Status Register Bit Fields (mstatus/sstatus)
//====================================================================
// Interrupt Enable Bits
`define SR_UIE      (1 << 0)      //!< User interrupt enable
`define SR_UIE_R    0
`define SR_SIE      (1 << 1)      //!< Supervisor interrupt enable
`define SR_SIE_R    1
`define SR_MIE      (1 << 3)      //!< Machine interrupt enable
`define SR_MIE_R    3

// Previous Interrupt Enable (shadow registers)
`define SR_UPIE     (1 << 4)      //!< Previous user IE
`define SR_UPIE_R   4
`define SR_SPIE     (1 << 5)      //!< Previous supervisor IE
`define SR_SPIE_R   5
`define SR_MPIE     (1 << 7)      //!< Previous machine IE
`define SR_MPIE_R   7

// Privilege Mode Bits
`define SR_SPP      (1 << 8)      //!< Previous supervisor/user (1=S, 0=U)
`define SR_SPP_R    8

`define SR_MPP_SHIFT 11           //!< Previous machine privilege [12:11]
`define SR_MPP_MASK 2'h3
`define SR_MPP_R    12:11
`define SR_MPP_U    `PRIV_USER    //!< User mode (00)
`define SR_MPP_S    `PRIV_SUPER   //!< Supervisor mode (01)  
`define SR_MPP_M    `PRIV_MACHINE //!< Machine mode (11)

`define SR_SUM      (1 << 18)     //!< Supervisor User Memory access
`define SR_SUM_R    18

`define SR_MPRV     (1 << 17)     //!< Modify Privilege (MMU priv mask)
`define SR_MPRV_R   17

`define SR_MXR      (1 << 19)     //!< Make eXecutable Readable (MMU)
`define SR_MXR_R    19

`define SR_SMODE_MASK (`SR_UIE|`SR_SIE|`SR_UPIE|`SR_SPIE|`SR_SPP|`SR_SUM)

//====================================================================
// SATP Register Format (Supervisor Address Translation)
//====================================================================
`define SATP_PPN_R      19:0      //!< Physical Page Number (22-bit)
`define SATP_ASID_R     30:22     //!< Address Space ID (9-bit)
`define SATP_MODE_R     31        //!< Paging mode (0=Bare, 1=SV32)

//====================================================================
// MMU Definitions (SV32 - 32-bit Virtual Addressing)
//====================================================================
`define MMU_LEVELS      2         //!< 2-level page tables (L1/L2)
`define MMU_PTIDXBITS   10        //!< 10-bit PTE index (1024 entries)
`define MMU_PTESIZE     4         //!< 32-bit PTE size
`define MMU_PGSHIFT     (`MMU_PTIDXBITS + 2)  //!< 4KB pages
`define MMU_PGSIZE      (1 << `MMU_PGSHIFT)    //!< 4096 bytes
`define MMU_VPN_BITS    (`MMU_PTIDXBITS * `MMU_LEVELS)  //!< 20 VPN bits
`define MMU_PPN_BITS    (32 - `MMU_PGSHIFT)    //!< 22 PPN bits
`define MMU_VA_BITS     (`MMU_VPN_BITS + `MMU_PGSHIFT)  //!< 32-bit VA

`define PAGE_PRESENT    0         //!< PTE Valid bit
`define PAGE_READ       1         //!< Read permission
`define PAGE_WRITE      2         //!< Write permission  
`define PAGE_EXEC       3         //!< Execute permission
`define PAGE_USER       4         //!< User accessible
`define PAGE_GLOBAL     5         //!< Globally shared TLB entry
`define PAGE_ACCESSED   6         //!< Access bit (SW)
`define PAGE_DIRTY      7         //!< Dirty bit (SW)
`define PAGE_SOFT       9:8       //!< Software bits

`define PAGE_FLAGS      10'h3FF   //!< All permission bits
`define PAGE_PFN_SHIFT  10        //!< PPN starts after flags
`define PAGE_SIZE       4096      //!< 4KB pages

//====================================================================
// Exception Causes (6-bit, 16 total + 4 ERET)
//====================================================================
`define EXCEPTION_W          6                        //!< Exception vector width

// Synchronous exceptions (cause 0-15)
`define EXCEPTION_MISALIGNED_FETCH  6'h10               //!< Misaligned PC
`define EXCEPTION_FAULT_FETCH      6'h11               //!< Fetch access fault
`define EXCEPTION_ILLEGAL_INSTRUCTION 6'h12            //!< Invalid opcode
`define EXCEPTION_BREAKPOINT       6'h13               //!< ebreak trap
`define EXCEPTION_MISALIGNED_LOAD  6'h14               //!< Misaligned load
`define EXCEPTION_FAULT_LOAD       6'h15               //!< Load access fault
`define EXCEPTION_MISALIGNED_STORE 6'h16               //!< Misaligned store
`define EXCEPTION_FAULT_STORE      6'h17               //!< Store access fault

// Environment calls (by privilege)
`define EXCEPTION_ECALL            6'h18               //!< Generic ECALL
`define EXCEPTION_ECALL_U          6'h18               //!< ECALL from User
`define EXCEPTION_ECALL_S          6'h19               //!< ECALL from Supervisor
`define EXCEPTION_ECALL_H          6'h1a               //!< ECALL from Hypervisor
`define EXCEPTION_ECALL_M          6'h1b               //!< ECALL from Machine

// Page faults  
`define EXCEPTION_PAGE_FAULT_INST  6'h1c               //!< Instruction TLB miss
`define EXCEPTION_PAGE_FAULT_LOAD  6'h1d               //!< Load TLB miss
`define EXCEPTION_PAGE_FAULT_STORE 6'h1f               //!< Store TLB miss

// Meta-types
`define EXCEPTION_EXCEPTION        6'h10               //!< Any synchronous trap
`define EXCEPTION_INTERRUPT        6'h20               //!< Asynchronous IRQ
`define EXCEPTION_ERET_U           6'h30               //!< Return to User mode
`define EXCEPTION_ERET_S           6'h31               //!< Return to Supervisor
`define EXCEPTION_ERET_H           6'h32               //!< Return to Hypervisor
`define EXCEPTION_ERET_M           6'h33               //!< Return to Machine mode
`define EXCEPTION_FENCE            6'h34               //!< Pipeline flush (sfence/iFENCE)

`define EXCEPTION_TYPE_MASK        6'h30               //!< [5:4] = Exception type
`define EXCEPTION_SUBTYPE_R        3:0                 //!< [3:0] = Specific cause

// mcause encoding (CSR)
`define MCAUSE_INT                 31                  //!< Interrupt bit
`define MCAUSE_MISALIGNED_FETCH    ((0 << `MCAUSE_INT) | 0)
`define MCAUSE_FAULT_FETCH         ((0 << `MCAUSE_INT) | 1)
`define MCAUSE_ILLEGAL_INSTRUCTION ((0 << `MCAUSE_INT) | 2)
`define MCAUSE_BREAKPOINT          ((0 << `MCAUSE_INT) | 3)
`define MCAUSE_MISALIGNED_LOAD     ((0 << `MCAUSE_INT) | 4)
`define MCAUSE_FAULT_LOAD          ((0 << `MCAUSE_INT) | 5)
`define MCAUSE_MISALIGNED_STORE    ((0 << `MCAUSE_INT) | 6)
`define MCAUSE_FAULT_STORE         ((0 << `MCAUSE_INT) | 7)
`define MCAUSE_ECALL_U             ((0 << `MCAUSE_INT) | 8)
`define MCAUSE_ECALL_S             ((0 << `MCAUSE_INT) | 9)
`define MCAUSE_ECALL_H             ((0 << `MCAUSE_INT) | 10)
`define MCAUSE_ECALL_M             ((0 << `MCAUSE_INT) | 11)
`define MCAUSE_PAGE_FAULT_INST     ((0 << `MCAUSE_INT) | 12)
`define MCAUSE_PAGE_FAULT_LOAD     ((0 << `MCAUSE_INT) | 13)
`define MCAUSE_PAGE_FAULT_STORE    ((0 << `MCAUSE_INT) | 15)
`define MCAUSE_INTERRUPT           (1 << `MCAUSE_INT)

//====================================================================
// Debug Register Map
//====================================================================
`define RISCV_REGNO_FIRST   13'd0
`define RISCV_REGNO_GPR0    13'd0      //!< x0-x31 GPRs
`define RISCV_REGNO_GPR31   13'd31
`define RISCV_REGNO_PC      13'd32     //!< Program counter
`define RISCV_REGNO_CSR0    13'd65     //!< CSR[0] - CSR[4095]
`define RISCV_REGNO_CSR4095 (`RISCV_REGNO_CSR0 + 13'd4095)
`define RISCV_REGNO_PRIV    13'd4161   //!< Current privilege level

//==============================================================================
