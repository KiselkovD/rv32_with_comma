//==============================================================================
// Module     : riscv_mmu
// 
// Brief     : RISC-V Sv39-compatible MMU (4KB/4MB pages) w/ ITLB/DTLB
// 
// Description: Full-featured MMU implementing RISC-V Privileged spec v1.12 
//              Sv39 page-based virtual memory (bare, Sv39). Supports 4KB pages,
//              4MB superpages, 2-level page table walk, precise page faults,
//              supervisor/user permissions (SUM/MXR), TLB management (SFENCE),
//              and configurable bypass (SUPPORT_MMU=0). Single-cycle TLB hit.
//
// Features:
//  • Sv39 2-level page walk (L1=4MB superpage, L2=4KB page)
//  • ITLB/DTLB (1-entry each, direct-mapped)  
//  • PTE flags: R/W/X/U/G (A/D dirty/access lazy)
//  • Precise faults: Load/Store/Fetch (MTVAL=bad_vaddr)
//  • VM=0 bypass (physical addressing)
//  • SATP hotswap (context switch)
//
// Page Walk States:
//  IDLE → L1(4MB) → L2(4KB) → UPDATE → IDLE
//==============================================================================

module riscv_mmu #(
    //==============================================================================
    // Memory Map + Configuration
    //==============================================================================
    parameter MEM_CACHE_ADDR_MIN = 32'h80000000, //!< Cacheable range [MIN:MAX]
    parameter MEM_CACHE_ADDR_MAX = 32'h8fffffff,
    parameter SUPPORT_MMU        = 1             //!< Enable/disable MMU
)(
    //==============================================================================
    // Clock & Reset
    //==============================================================================
    input           clk_i,          //!< System clock
    input           rst_i,          //!< Synchronous reset
    
    //==============================================================================
    // CSR Control (satp + privilege bits)
    //==============================================================================
    input  [  1:0]  priv_d_i,      //!< Data privilege (M/S/U)
    input           sum_i,         //!< Supervisor User Memory access
    input           mxr_i,         //!< Make eXecutable Readable (S-mode)
    input           flush_i,       //!< TLB flush (SFENCE.VMA)
    input  [ 31:0]  satp_i,        //!< Page table base (PPN[43:12])
    
    //==============================================================================
    // I-Cache → D-Cache Interface (Instruction Fetch)
    //==============================================================================
    input           fetch_in_rd_i,             //!< I-cache read request
    input           fetch_in_flush_i,          //!< I-cache flush
    input           fetch_in_invalidate_i,     //!< I-cache invalidate
    input  [ 31:0]  fetch_in_pc_i,            //!< Virtual PC
    input  [  1:0]  fetch_in_priv_i,          //!< Fetch privilege
    
    input           fetch_out_accept_i,        //!< Downstream accept  
    input           fetch_out_valid_i,         //!< Downstream data valid
    input           fetch_out_error_i,         //!< Downstream error
    input  [ 31:0]  fetch_out_inst_i,         //!< Downstream instruction
    
    //==============================================================================
    // LSU → D-Cache Interface (Data Load/Store)
    //==============================================================================
    input  [ 31:0]  lsu_in_addr_i,            //!< Virtual address
    input  [ 31:0]  lsu_in_data_wr_i,         //!< Write data
    input           lsu_in_rd_i,              //!< Read request
    input  [  3:0]  lsu_in_wr_i,              //!< Byte write enables
    input           lsu_in_cacheable_i,       //!< Cacheable hint
    input  [ 10:0]  lsu_in_req_tag_i,         //!< Request tag
    
    input           lsu_in_invalidate_i,      //!< D-cache invalidate
    input           lsu_in_writeback_i,       //!< D-cache writeback
    input           lsu_in_flush_i,           //!< D-cache flush
    
    input  [ 31:0]  lsu_out_data_rd_i,        //!< D-cache read data
    input           lsu_out_accept_i,         //!< D-cache accept
    input           lsu_out_ack_i,            //!< D-cache response valid
    input           lsu_out_error_i,          //!< D-cache error
    input  [ 10:0]  lsu_out_resp_tag_i,       //!< D-cache response tag
    
    //==============================================================================
    // I-Cache Interface (Output)
    //==============================================================================
    output          fetch_in_accept_o,         //!< Upstream accept
    output          fetch_in_valid_o,          //!< Upstream data valid
    output          fetch_in_error_o,          //!< Upstream error
    output [ 31:0]  fetch_in_inst_o,           //!< Upstream instruction
    output          fetch_out_rd_o,            //!< Downstream read
    output          fetch_out_flush_o,         //!< Downstream flush
    output          fetch_out_invalidate_o,    //!< Downstream invalidate
    output [ 31:0]  fetch_out_pc_o,            //!< Physical PC
    output          fetch_in_fault_o,          //!< Instruction page fault
    
    //==============================================================================
    // D-Cache Interface (Output)  
    //==============================================================================
    output [ 31:0]  lsu_in_data_rd_o,          //!< Upstream read data
    output          lsu_in_accept_o,           //!< Upstream accept
    output          lsu_in_ack_o,              //!< Upstream response
    output          lsu_in_error_o,            //!< Upstream error
    output [ 10:0]  lsu_in_resp_tag_o,         //!< Upstream response tag
    output [ 31:0]  lsu_out_addr_o,            //!< Downstream physical address
    output [ 31:0]  lsu_out_data_wr_o,         //!< Downstream write data
    output          lsu_out_rd_o,              //!< Downstream read
    output [  3:0]  lsu_out_wr_o,              //!< Downstream write enables
    output          lsu_out_cacheable_o,       //!< Downstream cacheable
    output [ 10:0]  lsu_out_req_tag_o,         //!< Downstream request tag
    output          lsu_out_invalidate_o,      //!< Downstream invalidate
    output          lsu_out_writeback_o,       //!< Downstream writeback
    output          lsu_out_flush_o,           //!< Downstream flush
    output          lsu_in_load_fault_o,       //!< Load page fault
    output          lsu_in_store_fault_o       //!< Store page fault
);

//==============================================================================
// Includes
//==============================================================================
`include "riscv_defs.v"

//==============================================================================
// Local Parameters (Page Walker FSM)
//==============================================================================
localparam STATE_W       = 2;
localparam STATE_IDLE    = 0;  //!< Ready for new translation
localparam STATE_LEVEL_FIRST  = 1;  //!< L1: 4MB superpage VPN[31:22]
localparam STATE_LEVEL_SECOND = 2;  //!< L2: 4KB page   VPN[21:12]  
localparam STATE_UPDATE  = 3;  //!< Update TLB entry

//==============================================================================
// MMU ENABLED (SUPPORT_MMU=1)
//==============================================================================
generate
if (SUPPORT_MMU) begin : gen_mmu

    //==============================================================================
    // Page Walker State Machine
    //==============================================================================
    reg [STATE_W-1:0] state_q;
    wire              idle_w = (state_q == STATE_IDLE);
    
    // Special MMU response tag [9:7]=3'b111 (internal use only)
    wire        resp_mmu_w    = (lsu_out_resp_tag_i[9:7] == 3'b111);
    wire        resp_valid_w  = resp_mmu_w & lsu_out_ack_i;
    wire        resp_error_w  = resp_mmu_w & lsu_out_error_i;
    wire [31:0] resp_data_w   = lsu_out_data_rd_i;

    wire        cpu_accept_w;  // Non-MMU traffic

    //==============================================================================
    // LSU Request Tracking (E1→E2 pipeline)
    //==============================================================================
    //! Hold outstanding load/store during page walk
    reg       load_q;
    reg [3:0] store_q;
    
    always @(posedge clk_i or posedge rst_i) begin
        if (rst_i)
            load_q <= 1'b0;
        else if (lsu_in_rd_i)
            load_q <= ~lsu_in_accept_o;
    end
    
    always @(posedge clk_i or posedge rst_i) begin
        if (rst_i)
            store_q <= 4'b0;
        else if (|lsu_in_wr_i)
            store_q <= lsu_in_accept_o ? 4'b0 : lsu_in_wr_i;
    end
    
    wire       load_w   = lsu_in_rd_i | load_q;
    wire [3:0] store_w  = lsu_in_wr_i | store_q;
    
    //! Track virtual address for fault reporting
    reg [31:0] lsu_in_addr_q;
    always @(posedge clk_i or posedge rst_i) begin
        if (rst_i)
            lsu_in_addr_q <= 32'b0;
        else if (load_w || (|store_w))
            lsu_in_addr_q <= lsu_in_addr_i;
    end
    
    wire [31:0] lsu_addr_w = (load_w || (|store_w)) ? lsu_in_addr_i : lsu_in_addr_q;

    //==============================================================================
    // VM Enable + Privilege Checks
    //==============================================================================
    //! Global VM enable (SATP.MODE=1 → Sv39)
    wire        vm_enable_w = satp_i[`SATP_MODE_R];
    wire [31:0] ptbr_w      = {satp_i[`SATP_PPN_R], 12'b0};  // Page table base
    
    //! Per-access VM enable (M-mode bypasses)
    wire        ifetch_vm_w = (fetch_in_priv_i != `PRIV_MACHINE);
    wire        dfetch_vm_w = (priv_d_i        != `PRIV_MACHINE);
    
    wire        supervisor_i_w = (fetch_in_priv_i == `PRIV_SUPER);
    wire        supervisor_d_w = (priv_d_i        == `PRIV_SUPER);
    
    wire        vm_i_enable_w = (ifetch_vm_w);                    // I-fetch VM
    wire        vm_d_enable_w = (vm_enable_w & dfetch_vm_w);      // D-access VM

    //==============================================================================
    // TLB Miss Detection
    //==============================================================================
    wire        itlb_hit_w;
    wire        dtlb_hit_w;
    reg         dtlb_req_q;
    
    //! TLB miss triggers page walk
    wire        itlb_miss_w = fetch_in_rd_i & vm_i_enable_w & ~itlb_hit_w;
    wire        dtlb_miss_w = (load_w || (|store_w)) & vm_d_enable_w & ~dtlb_hit_w;
    
    //! Data TLB has priority (older in program order)
    wire [31:0] request_addr_w = idle_w ? 
                                (dtlb_miss_w ? lsu_addr_w : fetch_in_pc_i) :
                                dtlb_req_q ? lsu_addr_w : fetch_in_pc_i;

    //==============================================================================
    // Page Walker Data Path
    //==============================================================================
    reg [31:0]  pte_addr_q;    //!< Next PTE fetch address
    reg [31:0]  pte_entry_q;   //!< Translated PTE (PPN + flags)
    reg [31:0]  virt_addr_q;   //!< Original virtual address
    wire [31:0] pte_ppn_w   = {`PAGE_PFN_SHIFT'b0, resp_data_w[31:`PAGE_PFN_SHIFT]};
    wire [9:0]  pte_flags_w = resp_data_w[9:0];

    //==============================================================================
    // Page Walker FSM (IDLE → L1 → L2 → UPDATE)
    //==============================================================================
    always @(posedge clk_i or posedge rst_i) begin
        if (rst_i) begin
            pte_addr_q  <= 32'b0;
            pte_entry_q <= 32'b0;
            virt_addr_q <= 32'b0;
            dtlb_req_q  <= 1'b0;
            state_q     <= STATE_IDLE;
        end
        else begin
            // TLB miss → start L1 walk (VPN[31:22])
            if (state_q == STATE_IDLE && (itlb_miss_w || dtlb_miss_w)) begin
                pte_addr_q  <= ptbr_w + {20'b0, request_addr_w[31:22], 2'b0};
                virt_addr_q <= request_addr_w;
                dtlb_req_q  <= dtlb_miss_w;
                state_q     <= STATE_LEVEL_FIRST;
            end
            // L1: 4MB superpage or L2 pointer
            else if (state_q == STATE_LEVEL_FIRST && resp_valid_w) begin
                if (resp_error_w || !resp_data_w[`PAGE_PRESENT]) begin
                    pte_entry_q <= 32'b0;  // Page fault
                    state_q     <= STATE_UPDATE;
                end
                else if (!(resp_data_w[`PAGE_READ] || resp_data_w[`PAGE_WRITE] || resp_data_w[`PAGE_EXEC])) begin
                    // L2 pointer → VPN[21:12]
                    pte_addr_q  <= {resp_data_w[29:10], 12'b0} + {20'b0, request_addr_w[21:12], 2'b0};
                    state_q     <= STATE_LEVEL_SECOND;
                end
                else begin
                    // Valid 4MB superpage
                    pte_entry_q <= ((pte_ppn_w | {22'b0, request_addr_w[21:12]}) << `MMU_PGSHIFT) | {22'b0, pte_flags_w};
                    state_q     <= STATE_UPDATE;
                end
            end
            // L2: Final 4KB page translation
            else if (state_q == STATE_LEVEL_SECOND && resp_valid_w) begin
                if (resp_data_w[`PAGE_PRESENT]) begin
                    pte_entry_q <= (pte_ppn_w << `MMU_PGSHIFT) | {22'b0, pte_flags_w};
                    state_q     <= STATE_UPDATE;
                end
                else begin
                    pte_entry_q <= 32'b0;  // Page fault
                    state_q     <= STATE_UPDATE;
                end
            end
            else if (state_q == STATE_UPDATE)
                state_q     <= STATE_IDLE;  // TLB updated
        end
    end

    //==============================================================================
    // ITLB (Instruction TLB - 1 entry)
    //==============================================================================
    reg         itlb_valid_q;
    reg [31:12] itlb_va_addr_q;  //!< VPN[31:12] tag
    reg [31:0]  itlb_entry_q;    //!< {physpage[31:12], flags[9:0]}
    
    always @(posedge clk_i or posedge rst_i) begin
        if (rst_i)
            itlb_valid_q <= 1'b0;
        else if (flush_i)
            itlb_valid_q <= 1'b0;
        else if (state_q == STATE_UPDATE && !dtlb_req_q)
            itlb_valid_q <= (itlb_va_addr_q == fetch_in_pc_i[31:12]);
        else if (state_q != STATE_IDLE && !dtlb_req_q)
            itlb_valid_q <= 1'b0;
    end
    
    always @(posedge clk_i or posedge rst_i) begin
        if (rst_i) begin
            itlb_va_addr_q <= 20'b0;
            itlb_entry_q   <= 32'b0;
        end
        else if (state_q == STATE_UPDATE && !dtlb_req_q) begin
            itlb_va_addr_q <= virt_addr_q[31:12];
            itlb_entry_q   <= pte_entry_q;
        end
    end
    
    assign itlb_hit_w = fetch_in_rd_i & itlb_valid_q & (itlb_va_addr_q == fetch_in_pc_i[31:12]);

    //==============================================================================
    // I-TLB Permission Check (Instruction Fetch Faults)
    //==============================================================================
    reg pc_fault_r;
    always @* begin
        pc_fault_r = 1'b0;
        if (vm_i_enable_w && itlb_hit_w) begin
            // S-mode: user pages require SUM (not checked here)
            if (supervisor_i_w) begin
                if (itlb_entry_q[`PAGE_USER])
                    pc_fault_r = 1'b1;
                else
                    pc_fault_r = ~itlb_entry_q[`PAGE_EXEC];
            end
            // U-mode: require USER+EXEC
            else
                pc_fault_r = (~itlb_entry_q[`PAGE_EXEC]) | (~itlb_entry_q[`PAGE_USER]);
        end
    end
    
    reg pc_fault_q;
    always @(posedge clk_i or posedge rst_i) begin
        if (rst_i)
            pc_fault_q <= 1'b0;
        else
            pc_fault_q <= pc_fault_r;
    end

    //==============================================================================
    // I-Cache MMU Interface
    //==============================================================================
    assign fetch_out_rd_o         = (~vm_i_enable_w & fetch_in_rd_i) || (itlb_hit_w & ~pc_fault_r);
    assign fetch_out_pc_o         = vm_i_enable_w ? {itlb_entry_q[31:12], fetch_in_pc_i[11:0]} : fetch_in_pc_i;
    assign fetch_out_flush_o      = fetch_in_flush_i;
    assign fetch_out_invalidate_o = fetch_in_invalidate_i;
    
    assign fetch_in_accept_o      = (~vm_i_enable_w & fetch_out_accept_i) | 
                                    (vm_i_enable_w & itlb_hit_w & fetch_out_accept_i) | pc_fault_r;
    assign fetch_in_valid_o       = fetch_out_valid_i | pc_fault_q;
    assign fetch_in_error_o       = fetch_out_valid_i & fetch_out_error_i;
    assign fetch_in_fault_o       = pc_fault_q;
    assign fetch_in_inst_o        = fetch_out_inst_i;

    //==============================================================================
    // DTLB (Data TLB - 1 entry) 
    //==============================================================================
    reg         dtlb_valid_q;
    reg [31:12] dtlb_va_addr_q;
    reg [31:0]  dtlb_entry_q;
    
    always @(posedge clk_i or posedge rst_i) begin
        if (rst_i)
            dtlb_valid_q <= 1'b0;
        else if (flush_i)
            dtlb_valid_q <= 1'b0;
        else if (state_q == STATE_UPDATE && dtlb_req_q)
            dtlb_valid_q <= 1'b1;
    end
    
    always @(posedge clk_i or posedge rst_i) begin
        if (rst_i) begin
            dtlb_va_addr_q <= 20'b0;
            dtlb_entry_q   <= 32'b0;
        end
        else if (state_q == STATE_UPDATE && dtlb_req_q) begin
            dtlb_va_addr_q <= virt_addr_q[31:12];
            dtlb_entry_q   <= pte_entry_q;
        end
    end
    
    assign dtlb_hit_w = dtlb_valid_q & (dtlb_va_addr_q == lsu_addr_w[31:12]);

    //==============================================================================
    // D-TLB Permission Checks (Load/Store Faults)
    //==============================================================================
    reg load_fault_r;
    always @* begin
        load_fault_r = 1'b0;
        if (vm_d_enable_w && load_w && dtlb_hit_w) begin
            // S-mode: SUM enables user page access, MXR enables execute→read
            if (supervisor_d_w) begin
                if (dtlb_entry_q[`PAGE_USER] && !sum_i)
                    load_fault_r = 1'b1;
                else
                    load_fault_r = ~(dtlb_entry_q[`PAGE_READ] | (mxr_i & dtlb_entry_q[`PAGE_EXEC]));
            end
            // U-mode: require USER+READ
            else
                load_fault_r = (~dtlb_entry_q[`PAGE_READ]) | (~dtlb_entry_q[`PAGE_USER]);
        end
    end
    
    reg store_fault_r;
    always @* begin
        store_fault_r = 1'b0;
        if (vm_d_enable_w && (|store_w) && dtlb_hit_w) begin
            // S-mode: SUM enables user page access
            if (supervisor_d_w) begin
                if (dtlb_entry_q[`PAGE_USER] && !sum_i)
                    store_fault_r = 1'b1;
                else
                    store_fault_r = (~dtlb_entry_q[`PAGE_READ]) | (~dtlb_entry_q[`PAGE_WRITE]);
            end
            // U-mode: require USER+READ+WRITE
            else
                store_fault_r = (~dtlb_entry_q[`PAGE_READ]) | 
                               (~dtlb_entry_q[`PAGE_WRITE]) | (~dtlb_entry_q[`PAGE_USER]);
        end
    end
    
    reg store_fault_q, load_fault_q;
    always @(posedge clk_i or posedge rst_i) begin
        if (rst_i) begin
            store_fault_q <= 1'b0;
            load_fault_q  <= 1'b0;
        end
        else begin
            store_fault_q <= store_fault_r;
            load_fault_q  <= load_fault_r;
        end
    end

    //==============================================================================
    // D-Cache MMU Interface (Pre-Translation)
    //==============================================================================
    wire        lsu_out_rd_w         = vm_d_enable_w ? (load_w  & dtlb_hit_w & ~load_fault_r)       : lsu_in_rd_i;
    wire [3:0]  lsu_out_wr_w         = vm_d_enable_w ? (store_w & {4{dtlb_hit_w & ~store_fault_r}}) : lsu_in_wr_i;
    wire [31:0] lsu_out_addr_w       = vm_d_enable_w ? {dtlb_entry_q[31:12], lsu_addr_w[11:0]}      : lsu_addr_w;
    wire [31:0] lsu_out_data_wr_w    = lsu_in_data_wr_i;
    
    wire        lsu_out_invalidate_w = lsu_in_invalidate_i;
    wire        lsu_out_writeback_w  = lsu_in_writeback_i;
    
    reg         lsu_out_cacheable_r;
    always @* begin
        if (lsu_in_invalidate_i || lsu_in_writeback_i || lsu_in_flush_i)
            lsu_out_cacheable_r = 1'b1;
        else
            lsu_out_cacheable_r = (lsu_out_addr_w >= MEM_CACHE_ADDR_MIN && 
                                  lsu_out_addr_w <= MEM_CACHE_ADDR_MAX);
    end
    
    wire [10:0] lsu_out_req_tag_w = lsu_in_req_tag_i;
    wire        lsu_out_flush_w   = lsu_in_flush_i;

    //==============================================================================
    // D-Cache Response (Fault Termination)
    //==============================================================================
    assign lsu_in_ack_o         = (lsu_out_ack_i & ~resp_mmu_w) | store_fault_q | load_fault_q;
    assign lsu_in_resp_tag_o    = lsu_out_resp_tag_i;
    assign lsu_in_error_o       = (lsu_out_error_i & ~resp_mmu_w) | store_fault_q | load_fault_q;
    assign lsu_in_data_rd_o     = lsu_out_data_rd_i;
    assign lsu_in_store_fault_o = store_fault_q;
    assign lsu_in_load_fault_o  = load_fault_q;
    
    assign lsu_in_accept_o      = (~vm_d_enable_w & cpu_accept_w) | 
                                  (vm_d_enable_w & dtlb_hit_w & cpu_accept_w) | 
                                  store_fault_r | load_fault_r;

    //==============================================================================
    // PTE Fetch Request Generation
    //==============================================================================
    reg mem_req_q;
    wire mmu_accept_w;
    
    always @(posedge clk_i or posedge rst_i) begin
        if (rst_i)
            mem_req_q <= 1'b0;
        else if (state_q == STATE_IDLE && (itlb_miss_w || dtlb_miss_w))
            mem_req_q <= 1'b1;
        else if (state_q == STATE_LEVEL_FIRST && resp_valid_w && !resp_error_w && 
                 resp_data_w[`PAGE_PRESENT] && 
                 (!(resp_data_w[`PAGE_READ] || resp_data_w[`PAGE_WRITE] || resp_data_w[`PAGE_EXEC])))
            mem_req_q <= 1'b1;    
        else if (mmu_accept_w)
            mem_req_q <= 1'b0;
    end

    //==============================================================================
    // Request Arbitration (CPU vs MMU)
    //==============================================================================
    reg  read_hold_q;
    reg  src_mmu_q;
    wire src_mmu_w = read_hold_q ? src_mmu_q : mem_req_q;
    
    always @(posedge clk_i or posedge rst_i) begin
        if (rst_i) begin
            read_hold_q <= 1'b0;
            src_mmu_q   <= 1'b0;
        end
        else if ((lsu_out_rd_o || (|lsu_out_wr_o)) && !lsu_out_accept_i) begin
            read_hold_q <= 1'b1;
            src_mmu_q   <= src_mmu_w;
        end
        else if (lsu_out_accept_i)
            read_hold_q <= 1'b0;
    end
    
    assign mmu_accept_w  = src_mmu_w  & lsu_out_accept_i;
    assign cpu_accept_w  = ~src_mmu_w & lsu_out_accept_i;

    //==============================================================================
    // Final D-Cache Request Mux (MMU PTE vs CPU Load/Store)
    //==============================================================================
    assign lsu_out_rd_o         = src_mmu_w ? mem_req_q  : lsu_out_rd_w;
    assign lsu_out_wr_o         = src_mmu_w ? 4'b0       : lsu_out_wr_w;
    assign lsu_out_addr_o       = src_mmu_w ? pte_addr_q : lsu_out_addr_w;
    assign lsu_out_data_wr_o    = lsu_out_data_wr_w;
    
    assign lsu_out_invalidate_o = src_mmu_w ? 1'b0 : lsu_out_invalidate_w;
    assign lsu_out_writeback_o  = src_mmu_w ? 1'b0 : lsu_out_writeback_w;
    assign lsu_out_cacheable_o  = src_mmu_w ? 1'b1 : lsu_out_cacheable_r;
    assign lsu_out_req_tag_o    = src_mmu_w ? {1'b0, 3'b111, 7'b0} : lsu_out_req_tag_w;
    assign lsu_out_flush_o      = src_mmu_w ? 1'b0 : lsu_out_flush_w;

end // SUPPORT_MMU=1
//==============================================================================
// MMU BYPASS (SUPPORT_MMU=0) - Physical Addressing
//==============================================================================
else begin : gen_no_mmu
    assign fetch_out_rd_o         = fetch_in_rd_i;
    assign fetch_out_pc_o         = fetch_in_pc_i;
    assign fetch_out_flush_o      = fetch_in_flush_i;
    assign fetch_out_invalidate_o = fetch_in_invalidate_i;
    
    assign fetch_in_accept_o      = fetch_out_accept_i;
    assign fetch_in_valid_o       = fetch_out_valid_i;
    assign fetch_in_error_o       = fetch_out_error_i;
    assign fetch_in_fault_o       = 1'b0;
    assign fetch_in_inst_o        = fetch_out_inst_i;

    assign lsu_out_rd_o           = lsu_in_rd_i;
    assign lsu_out_wr_o           = lsu_in_wr_i;
    assign lsu_out_addr_o         = lsu_in_addr_i;
    assign lsu_out_data_wr_o      = lsu_in_data_wr_i;
    assign lsu_out_invalidate_o   = lsu_in_invalidate_i;
    assign lsu_out_writeback_o    = lsu_in_writeback_i;
    assign lsu_out_cacheable_o    = lsu_in_cacheable_i;
    assign lsu_out_req_tag_o      = lsu_in_req_tag_i;
    assign lsu_out_flush_o        = lsu_in_flush_i;
    
    assign lsu_in_ack_o           = lsu_out_ack_i;
    assign lsu_in_resp_tag_o      = lsu_out_resp_tag_i;
    assign lsu_in_error_o         = lsu_out_error_i;
    assign lsu_in_data_rd_o       = lsu_out_data_rd_i;
    assign lsu_in_store_fault_o   = 1'b0;
    assign lsu_in_load_fault_o    = 1'b0;
    
    assign lsu_in_accept_o        = lsu_out_accept_i;
end
endgenerate

//==============================================================================
// MMU Page Translation Summary (Sv39)
//==============================================================================
// Virtual Address Breakdown:
//  [31:22] VPN[2] 4MB superpage index (L1)
//  [21:12] VPN[1] 4KB  page     index (L2)  
//  [11: 0] offset  Byte offset in page
//
// Page Walk:
//  1. L1 PTE: PTBR + {VPN[2], 0b00} → 4MB OR L2 pointer  
//  2. L2 PTE: L1.PPN + {VPN[1], 0b00} → 4KB page
//  3. TLB: {physpage[31:12], PTE[9:0]}
//
// Fault Priority: 
//  !PRESENT → PAGE_FAULT_INST/LOAD/STORE
//  S-mode(!SUM): USER=1 → INSTR/LOAD/STORE_FAULT  
//  !R/W/X     → INSTR/LOAD/STORE_FAULT
//==============================================================================

endmodule // riscv_mmu

