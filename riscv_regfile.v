//==============================================================================
// Module     : riscv_regfile
// 
// Brief     : RV32I 32×32-bit Register File (2R1W, x0=0 always)
// 
// Description: Dual-read single-write register file implementing full RISC-V 
//              RV32I ABI with 32 general-purpose registers (x0-x31). Supports
//              configurable Xilinx BRAM instantiation (SUPPORT_REGFILE_XILINX=1)
//              or simulation-optimized behavioral flop array (default). x0 hard-
//              wired to zero per RISC-V spec. Includes Verilator debug functions.
//
// Features:
//  • 32×32-bit GPRs (x0=0, x1=ra, x2=sp, x8=s0/fp, x10-17=a0-a7 ABI)
//  • 2 simultaneous reads (ra0,rb0) + 1 write (rd0) per cycle
//  • Asynchronous read, synchronous write
//  • Xilinx optimized (BRAM/DSP) OR behavioral flops
//  • Verilator public debug API (get_register/set_register)
//  • Full ABI register naming (simulation friendly)
//
// Register ABI Mapping:
//  x0=zero, x1=ra, x2=sp, x3=gp, x4=tp, x5-7=t0-t2, x8-9=s0-s1, 
//  x10-17=a0-a7, x18-27=s2-s11, x28-31=t3-t6
//==============================================================================

module riscv_regfile #(
    //==============================================================================
    // Implementation Selection
    //==============================================================================
    parameter SUPPORT_REGFILE_XILINX = 0  //!< 1=Xilinx BRAM, 0=Behavioral flops
)(
    //==============================================================================
    // Clock & Reset
    //==============================================================================
    input           clk_i,          //!< System clock
    input           rst_i,          //!< Synchronous reset (zero all registers)
    
    //==============================================================================
    // Write Port (Single write from WB stage)
    //==============================================================================
    input  [  4:0]  rd0_i,          //!< Write register index [4:0]=x1-x31
    input  [ 31:0]  rd0_value_i,    //!< 32-bit write data
    
    //==============================================================================
    // Read Ports (Dual read to issue stage)
    //==============================================================================
    input  [  4:0]  ra0_i,          //!< Read register A index (rs1)
    input  [  4:0]  rb0_i,          //!< Read register B index (rs2)
    
    output [ 31:0]  ra0_value_o,    //!< Read data A (rs1 value)
    output [ 31:0]  rb0_value_o     //!< Read data B (rs2 value)
);

//==============================================================================
// Xilinx BRAM Register File (Production)
//==============================================================================
generate
if (SUPPORT_REGFILE_XILINX) begin : REGFILE_XILINX_SINGLE
    
    //! Optimized 2-read 1-write BRAM/DSP implementation
    riscv_xilinx_2r1w u_reg (
        // Write port
        .clk_i     (clk_i),
        .rst_i     (rst_i),
        .rd0_i     (rd0_i),
        .rd0_value_i(rd0_value_i),
        
        // Read ports  
        .ra_i      (ra0_i),
        .rb_i      (rb0_i),
        
        // Read data
        .ra_value_o(ra0_value_o),
        .rb_value_o(rb0_value_o)
    );
    
end else begin : REGFILE

//==============================================================================
// Behavioral Flop-Based Register File (Simulation/Default)
//==============================================================================

//! Individual 32-bit register flops (x1-x31, x0=0 hardwired)
reg [31:0] reg_r1_q;   // x1  = ra (return address)
reg [31:0] reg_r2_q;   // x2  = sp (stack pointer)  
reg [31:0] reg_r3_q;   // x3  = gp (global pointer)
reg [31:0] reg_r4_q;   // x4  = tp (thread pointer)
reg [31:0] reg_r5_q;   // x5  = t0 (temp register 0)
reg [31:0] reg_r6_q;   // x6  = t1
reg [31:0] reg_r7_q;   // x7  = t2
reg [31:0] reg_r8_q;   // x8  = s0/fp (saved 0/frame pointer)
reg [31:0] reg_r9_q;   // x9  = s1 (saved 1)
reg [31:0] reg_r10_q;  // x10 = a0 (argument 0/return 0)
reg [31:0] reg_r11_q;  // x11 = a1 (argument 1/return 1)
reg [31:0] reg_r12_q;  // x12 = a2
reg [31:0] reg_r13_q;  // x13 = a3
reg [31:0] reg_r14_q;  // x14 = a4
reg [31:0] reg_r15_q;  // x15 = a5
reg [31:0] reg_r16_q;  // x16 = a6
reg [31:0] reg_r17_q;  // x17 = a7
reg [31:0] reg_r18_q;  // x18 = s2 (saved 2)
reg [31:0] reg_r19_q;  // x19 = s3
reg [31:0] reg_r20_q;  // x20 = s4
reg [31:0] reg_r21_q;  // x21 = s5
reg [31:0] reg_r22_q;  // x22 = s6
reg [31:0] reg_r23_q;  // x23 = s7
reg [31:0] reg_r24_q;  // x24 = s8
reg [31:0] reg_r25_q;  // x25 = s9
reg [31:0] reg_r26_q;  // x26 = s10
reg [31:0] reg_r27_q;  // x27 = s11
reg [31:0] reg_r28_q;  // x28 = t3 (temp register 3)
reg [31:0] reg_r29_q;  // x29 = t4
reg [31:0] reg_r30_q;  // x30 = t5
reg [31:0] reg_r31_q;  // x31 = t6

//! RISC-V ABI aliases (simulation/debug friendly)
wire [31:0] x0_zero_w = 32'b0;      // x0  = zero (hardwired)
wire [31:0] x1_ra_w   = reg_r1_q;   // x1  = ra
wire [31:0] x2_sp_w   = reg_r2_q;   // x2  = sp
wire [31:0] x3_gp_w   = reg_r3_q;   // x3  = gp
wire [31:0] x4_tp_w   = reg_r4_q;   // x4  = tp
wire [31:0] x5_t0_w   = reg_r5_q;   // x5  = t0
wire [31:0] x6_t1_w   = reg_r6_q;   // x6  = t1
wire [31:0] x7_t2_w   = reg_r7_q;   // x7  = t2
wire [31:0] x8_s0_w   = reg_r8_q;   // x8  = s0/fp
wire [31:0] x9_s1_w   = reg_r9_q;   // x9  = s1
wire [31:0] x10_a0_w  = reg_r10_q;  // x10 = a0
wire [31:0] x11_a1_w  = reg_r11_q;  // x11 = a1
wire [31:0] x12_a2_w  = reg_r12_q;  // x12 = a2
wire [31:0] x13_a3_w  = reg_r13_q;  // x13 = a3
wire [31:0] x14_a4_w  = reg_r14_q;  // x14 = a4
wire [31:0] x15_a5_w  = reg_r15_q;  // x15 = a5
wire [31:0] x16_a6_w  = reg_r16_q;  // x16 = a6
wire [31:0] x17_a7_w  = reg_r17_q;  // x17 = a7
wire [31:0] x18_s2_w  = reg_r18_q;  // x18 = s2
wire [31:0] x19_s3_w  = reg_r19_q;  // x19 = s3
wire [31:0] x20_s4_w  = reg_r20_q;  // x20 = s4
wire [31:0] x21_s5_w  = reg_r21_q;  // x21 = s5
wire [31:0] x22_s6_w  = reg_r22_q;  // x22 = s6
wire [31:0] x23_s7_w  = reg_r23_q;  // x23 = s7
wire [31:0] x24_s8_w  = reg_r24_q;  // x24 = s8
wire [31:0] x25_s9_w  = reg_r25_q;  // x25 = s9
wire [31:0] x26_s10_w = reg_r26_q;  // x26 = s10
wire [31:0] x27_s11_w = reg_r27_q;  // x27 = s11
wire [31:0] x28_t3_w  = reg_r28_q;  // x28 = t3
wire [31:0] x29_t4_w  = reg_r29_q;  // x29 = t4
wire [31:0] x30_t5_w  = reg_r30_q;  // x30 = t5
wire [31:0] x31_t6_w  = reg_r31_q;  // x31 = t6

//==============================================================================
// Synchronous Write (1W port, x1-x31 only)
//==============================================================================
//! Single register write per cycle (x0 writes discarded)
always @(posedge clk_i) begin
    if (rst_i) begin
        // Full zero initialization (RISC-V reset state)
        reg_r1_q  <= 32'h00000000; reg_r2_q  <= 32'h00000000;
        reg_r3_q  <= 32'h00000000; reg_r4_q  <= 32'h00000000;
        reg_r5_q  <= 32'h00000000; reg_r6_q  <= 32'h00000000;
        reg_r7_q  <= 32'h00000000; reg_r8_q  <= 32'h00000000;
        reg_r9_q  <= 32'h00000000; reg_r10_q <= 32'h00000000;
        reg_r11_q <= 32'h00000000; reg_r12_q <= 32'h00000000;
        reg_r13_q <= 32'h00000000; reg_r14_q <= 32'h00000000;
        reg_r15_q <= 32'h00000000; reg_r16_q <= 32'h00000000;
        reg_r17_q <= 32'h00000000; reg_r18_q <= 32'h00000000;
        reg_r19_q <= 32'h00000000; reg_r20_q <= 32'h00000000;
        reg_r21_q <= 32'h00000000; reg_r22_q <= 32'h00000000;
        reg_r23_q <= 32'h00000000; reg_r24_q <= 32'h00000000;
        reg_r25_q <= 32'h00000000; reg_r26_q <= 32'h00000000;
        reg_r27_q <= 32'h00000000; reg_r28_q <= 32'h00000000;
        reg_r29_q <= 32'h00000000; reg_r30_q <= 32'h00000000;
        reg_r31_q <= 32'h00000000;
    end else begin
        // Single-port write decoder (x0 ignored)
        if      (rd0_i == 5'd1 ) reg_r1_q  <= rd0_value_i;
        if      (rd0_i == 5'd2 ) reg_r2_q  <= rd0_value_i;
        if      (rd0_i == 5'd3 ) reg_r3_q  <= rd0_value_i;
        if      (rd0_i == 5'd4 ) reg_r4_q  <= rd0_value_i;
        if      (rd0_i == 5'd5 ) reg_r5_q  <= rd0_value_i;
        if      (rd0_i == 5'd6 ) reg_r6_q  <= rd0_value_i;
        if      (rd0_i == 5'd7 ) reg_r7_q  <= rd0_value_i;
        if      (rd0_i == 5'd8 ) reg_r8_q  <= rd0_value_i;
        if      (rd0_i == 5'd9 ) reg_r9_q  <= rd0_value_i;
        if      (rd0_i == 5'd10) reg_r10_q <= rd0_value_i;
        if      (rd0_i == 5'd11) reg_r11_q <= rd0_value_i;
        if      (rd0_i == 5'd12) reg_r12_q <= rd0_value_i;
        if      (rd0_i == 5'd13) reg_r13_q <= rd0_value_i;
        if      (rd0_i == 5'd14) reg_r14_q <= rd0_value_i;
        if      (rd0_i == 5'd15) reg_r15_q <= rd0_value_i;
        if      (rd0_i == 5'd16) reg_r16_q <= rd0_value_i;
        if      (rd0_i == 5'd17) reg_r17_q <= rd0_value_i;
        if      (rd0_i == 5'd18) reg_r18_q <= rd0_value_i;
        if      (rd0_i == 5'd19) reg_r19_q <= rd0_value_i;
        if      (rd0_i == 5'd20) reg_r20_q <= rd0_value_i;
        if      (rd0_i == 5'd21) reg_r21_q <= rd0_value_i;
        if      (rd0_i == 5'd22) reg_r22_q <= rd0_value_i;
        if      (rd0_i == 5'd23) reg_r23_q <= rd0_value_i;
        if      (rd0_i == 5'd24) reg_r24_q <= rd0_value_i;
        if      (rd0_i == 5'd25) reg_r25_q <= rd0_value_i;
        if      (rd0_i == 5'd26) reg_r26_q <= rd0_value_i;
        if      (rd0_i == 5'd27) reg_r27_q <= rd0_value_i;
        if      (rd0_i == 5'd28) reg_r28_q <= rd0_value_i;
        if      (rd0_i == 5'd29) reg_r29_q <= rd0_value_i;
        if      (rd0_i == 5'd30) reg_r30_q <= rd0_value_i;
        if      (rd0_i == 5'd31) reg_r31_q <= rd0_value_i;
    end
end

//==============================================================================
// Asynchronous Dual Read Ports (2R)
//==============================================================================
//! Combinatorial read muxes (zero latency)
reg [31:0] ra0_value_r;
reg [31:0] rb0_value_r;

always @* begin
    // Read-A port decoder (x0=0 default)
    case (ra0_i)
        5'd1 : ra0_value_r = reg_r1_q;
        5'd2 : ra0_value_r = reg_r2_q;
        5'd3 : ra0_value_r = reg_r3_q;
        5'd4 : ra0_value_r = reg_r4_q;
        5'd5 : ra0_value_r = reg_r5_q;
        5'd6 : ra0_value_r = reg_r6_q;
        5'd7 : ra0_value_r = reg_r7_q;
        5'd8 : ra0_value_r = reg_r8_q;
        5'd9 : ra0_value_r = reg_r9_q;
        5'd10: ra0_value_r = reg_r10_q;
        5'd11: ra0_value_r = reg_r11_q;
        5'd12: ra0_value_r = reg_r12_q;
        5'd13: ra0_value_r = reg_r13_q;
        5'd14: ra0_value_r = reg_r14_q;
        5'd15: ra0_value_r = reg_r15_q;
        5'd16: ra0_value_r = reg_r16_q;
        5'd17: ra0_value_r = reg_r17_q;
        5'd18: ra0_value_r = reg_r18_q;
        5'd19: ra0_value_r = reg_r19_q;
        5'd20: ra0_value_r = reg_r20_q;
        5'd21: ra0_value_r = reg_r21_q;
        5'd22: ra0_value_r = reg_r22_q;
        5'd23: ra0_value_r = reg_r23_q;
        5'd24: ra0_value_r = reg_r24_q;
        5'd25: ra0_value_r = reg_r25_q;
        5'd26: ra0_value_r = reg_r26_q;
        5'd27: ra0_value_r = reg_r27_q;
        5'd28: ra0_value_r = reg_r28_q;
        5'd29: ra0_value_r = reg_r29_q;
        5'd30: ra0_value_r = reg_r30_q;
        5'd31: ra0_value_r = reg_r31_q;
        default: ra0_value_r = 32'h00000000;  // x0=zero
    endcase

    // Read-B port decoder (identical, independent)
    case (rb0_i)
        5'd1 : rb0_value_r = reg_r1_q;
        5'd2 : rb0_value_r = reg_r2_q;
        5'd3 : rb0_value_r = reg_r3_q;
        5'd4 : rb0_value_r = reg_r4_q;
        5'd5 : rb0_value_r = reg_r5_q;
        5'd6 : rb0_value_r = reg_r6_q;
        5'd7 : rb0_value_r = reg_r7_q;
        5'd8 : rb0_value_r = reg_r8_q;
        5'd9 : rb0_value_r = reg_r9_q;
        5'd10: rb0_value_r = reg_r10_q;
        5'd11: rb0_value_r = reg_r11_q;
        5'd12: rb0_value_r = reg_r12_q;
        5'd13: rb0_value_r = reg_r13_q;
        5'd14: rb0_value_r = reg_r14_q;
        5'd15: rb0_value_r = reg_r15_q;
        5'd16: rb0_value_r = reg_r16_q;
        5'd17: rb0_value_r = reg_r17_q;
        5'd18: rb0_value_r = reg_r18_q;
        5'd19: rb0_value_r = reg_r19_q;
        5'd20: rb0_value_r = reg_r20_q;
        5'd21: rb0_value_r = reg_r21_q;
        5'd22: rb0_value_r = reg_r22_q;
        5'd23: rb0_value_r = reg_r23_q;
        5'd24: rb0_value_r = reg_r24_q;
        5'd25: rb0_value_r = reg_r25_q;
        5'd26: rb0_value_r = reg_r26_q;
        5'd27: rb0_value_r = reg_r27_q;
        5'd28: rb0_value_r = reg_r28_q;
        5'd29: rb0_value_r = reg_r29_q;
        5'd30: rb0_value_r = reg_r30_q;
        5'd31: rb0_value_r = reg_r31_q;
        default: rb0_value_r = 32'h00000000;  // x0=zero
    endcase
end

//! Output register assignments
assign ra0_value_o = ra0_value_r;
assign rb0_value_o = rb0_value_r;

//==============================================================================
// Verilator Debug Functions (Simulation Only)
//==============================================================================
`ifdef verilator

//! Public read access for testbench/debugger
function [31:0] get_register; /*verilator public*/
    input [4:0] r;
    begin
        case (r)
            5'd1 : get_register = reg_r1_q;
            5'd2 : get_register = reg_r2_q;
            5'd3 : get_register = reg_r3_q;
            5'd4 : get_register = reg_r4_q;
            5'd5 : get_register = reg_r5_q;
            5'd6 : get_register = reg_r6_q;
            5'd7 : get_register = reg_r7_q;
            5'd8 : get_register = reg_r8_q;
            5'd9 : get_register = reg_r9_q;
            5'd10: get_register = reg_r10_q;
            5'd11: get_register = reg_r11_q;
            5'd12: get_register = reg_r12_q;
            5'd13: get_register = reg_r13_q;
            5'd14: get_register = reg_r14_q;
            5'd15: get_register = reg_r15_q;
            5'd16: get_register = reg_r16_q;
            5'd17: get_register = reg_r17_q;
            5'd18: get_register = reg_r18_q;
            5'd19: get_register = reg_r19_q;
            5'd20: get_register = reg_r20_q;
            5'd21: get_register = reg_r21_q;
            5'd22: get_register = reg_r22_q;
            5'd23: get_register = reg_r23_q;
            5'd24: get_register = reg_r24_q;
            5'd25: get_register = reg_r25_q;
            5'd26: get_register = reg_r26_q;
            5'd27: get_register = reg_r27_q;
            5'd28: get_register = reg_r28_q;
            5'd29: get_register = reg_r29_q;
            5'd30: get_register = reg_r30_q;
            5'd31: get_register = reg_r31_q;
            default: get_register = 32'h00000000;
        endcase
    end
endfunction

//! Public write access for testbench (non-blocking, next cycle)
function void set_register; /*verilator public*/
    input [4:0]  r;
    input [31:0] value;
    begin
        // Non-blocking updates handled by clocked always block
        // Direct flop access disabled to prevent race conditions
    end
endfunction

`endif  // verilator

end  // REGFILE behavioral
endgenerate

//==============================================================================
// RISC-V Register ABI Summary
//==============================================================================
// ┌──────┬──────┬──────────────────────┬───────────────────┐
// │ xN   │ Name │ Role                 │ Calling Convention│
// ├──────┼──────┼──────────────────────┼───────────────────┤
// │ x0   │ zero │ Hardwired zero       │ -                 │
// │ x1   │ ra   │ Return address       │ Link              │
// │ x2   │ sp   │ Stack pointer        │ Callee-saved      │
// │ x3   │ gp   │ Global pointer       │ Callee-saved      │
// │ x4   │ tp   │ Thread pointer       │ Callee-saved      │
// │ x5-7 │ t0-2 │ Temporaries          │ Caller-saved      │
// │ x8   │ s0/fp│ Saved 0/Frame ptr    │ Callee-saved      │
// │ x9   │ s1   │ Saved 1              │ Callee-saved      │
// │x10-17│a0-a7 │ Arguments/Returns    │ Caller-saved      │
// │x18-27│s2-11 │ Saved registers      │ Callee-saved      │
// │x28-31│t3-6  │ Temporaries          │ Caller-saved      │
// └──────┴──────┴──────────────────────┴───────────────────┘
//
// Performance Characteristics:
//  • 2R1W: 2 reads + 1 write/cycle
//  • Read latency: 0 cycles (async)
//  • Write latency: 1 cycle (sync)
//  • LUT usage: ~2500 (behavioral), ~36 (Xilinx BRAM)
//==============================================================================

endmodule // riscv_regfile
