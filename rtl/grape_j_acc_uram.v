// ==============================================================================
// rtl/grape_j_acc_uram.v - XCKU5PMini-GRAPE-v4.0 (Patch 5: s0 Addr FF + CH=2)
//
// 32K x 256-bit (32 x URAM288 = 1 MB) Simple Dual-Port j-Particle Accumulator.
//   - Patch 5 Timing Closure Fix (-0.113 ns Top-1 Path Eliminated):
//     1) Dedicated 0-LUT input register stage (s0: uram_raddr_s0) breaks the
//        combinational jacc_rd_addr -> uram_raddr MUX -> URAM address path.
//     2) (* ram_style = "ultra", cascade_height = 2 *) splits the 4-deep URAM
//        address cascade into 2-deep pairs, saving ~0.45 ns of CAS_OUT->CAS_IN
//        cascade delay while preserving exact 32 x URAM288 utilization.
//   - Dedicated URAM288 internal OREG (r_*_s2 <= r_*_s1) + full 3-tap RAW
//     forwarding (we_s3, we_s4, we_s5) for Distance-1/2/3 Read-First safety.
//   - DMA readout (rd_data) has exact 3-cycle registered latency (s0 -> s1 -> s2).
// ==============================================================================
`timescale 1ns / 1ps

module grape_j_acc_uram #(
    parameter integer DEPTH = 32768,
    parameter integer AW    = 15
)(
    input  wire           clk,
    input  wire           rst,

    // Clear port (zeroes j_acc[0..N_J-1] at start of tile)
    input  wire           clr_we,
    input  wire [AW-1:0]  clr_addr,

    // Streaming RMW update port from grape_j_reduce_tree (1 update / cycle)
    input  wire           upd_valid,
    input  wire [AW-1:0]  upd_addr,
    input  wire [63:0]    upd_fx,
    input  wire [63:0]    upd_fy,
    input  wire [63:0]    upd_fz,
    input  wire [63:0]    upd_pt,

    // DMA readout port (exact 3-cycle registered latency: s0 -> s1 -> s2 OREG)
    input  wire           rd_en,
    input  wire [AW-1:0]  rd_addr,
    output wire [255:0]   rd_data
);

    // ------------------------------------------------------------------
    // Stage 0: Dedicated 0-LUT Input Register Stage (breaks URAM addr path!)
    // ------------------------------------------------------------------
    (* max_fanout = 16 *) reg [AW-1:0] uram_raddr_s0;
    reg          v_s0;
    reg [AW-1:0] a_s0;
    reg [63:0]   d_fx_s0, d_fy_s0, d_fz_s0, d_pt_s0;

    // ------------------------------------------------------------------
    // Stage 1..5 RMW Control & 3-Tap Forwarding Registers
    // ------------------------------------------------------------------
    reg          v_s1, v_s2;
    reg [AW-1:0] a_s1, a_s2;
    reg [63:0]   d_fx_s1, d_fy_s1, d_fz_s1, d_pt_s1;
    reg [63:0]   d_fx_s2, d_fy_s2, d_fz_s2, d_pt_s2;

    reg          we_s3, we_s4, we_s5;
    reg [AW-1:0] a_s3,  a_s4,  a_s5;
    reg [63:0]   w_fx_s3, w_fy_s3, w_fz_s3, w_pt_s3;
    reg [63:0]   w_fx_s4, w_fy_s4, w_fz_s4, w_pt_s4;
    reg [63:0]   w_fx_s5, w_fy_s5, w_fz_s5, w_pt_s5;

    // Strict single write port mux (outside URAM always block per UG901)
    wire          uram_we    = clr_we | we_s3;
    wire [AW-1:0] uram_waddr = clr_we ? clr_addr : a_s3;
    wire [63:0]   uram_wfx   = clr_we ? 64'd0 : w_fx_s3;
    wire [63:0]   uram_wfy   = clr_we ? 64'd0 : w_fy_s3;
    wire [63:0]   uram_wfz   = clr_we ? 64'd0 : w_fz_s3;
    wire [63:0]   uram_wpt   = clr_we ? 64'd0 : w_pt_s3;

    // ------------------------------------------------------------------
    // Strict UG901 UltraRAM Inference Block with Internal OREG & CH=2:
    //   4 x (32K x 64b) = 32 URAM288, 3-cycle total read (s0 -> s1 -> s2 OREG)
    // ------------------------------------------------------------------
    (* ram_style = "ultra", cascade_height = 2 *) reg [63:0] mem_fx [0:DEPTH-1];
    (* ram_style = "ultra", cascade_height = 2 *) reg [63:0] mem_fy [0:DEPTH-1];
    (* ram_style = "ultra", cascade_height = 2 *) reg [63:0] mem_fz [0:DEPTH-1];
    (* ram_style = "ultra", cascade_height = 2 *) reg [63:0] mem_pt [0:DEPTH-1];

    reg [63:0] r_fx_s1, r_fy_s1, r_fz_s1, r_pt_s1;
    reg [63:0] r_fx_s2, r_fy_s2, r_fz_s2, r_pt_s2;

    always @(posedge clk) begin
        if (uram_we) begin
            mem_fx[uram_waddr] <= uram_wfx;
            mem_fy[uram_waddr] <= uram_wfy;
            mem_fz[uram_waddr] <= uram_wfz;
            mem_pt[uram_waddr] <= uram_wpt;
        end
        // Stage 1: URAM288 array read from 0-LUT registered uram_raddr_s0
        r_fx_s1 <= mem_fx[uram_raddr_s0];
        r_fy_s1 <= mem_fy[uram_raddr_s0];
        r_fz_s1 <= mem_fz[uram_raddr_s0];
        r_pt_s1 <= mem_pt[uram_raddr_s0];
        // Stage 2: URAM288 internal OREG output register
        r_fx_s2 <= r_fx_s1;
        r_fy_s2 <= r_fy_s1;
        r_fz_s2 <= r_fz_s1;
        r_pt_s2 <= r_pt_s1;
    end

    // Registered DMA readout output (exact 3-cycle latency from rd_addr)
    assign rd_data = {r_pt_s2, r_fz_s2, r_fy_s2, r_fx_s2};

    // ------------------------------------------------------------------
    // Full 3-Tap Forwarding (d=1,2,3) + Pure FF-to-FF 4x64-bit Accumulator
    // ------------------------------------------------------------------
    wire hit_s3 = we_s3 && (a_s3 == a_s2);
    wire hit_s4 = we_s4 && (a_s4 == a_s2);
    wire hit_s5 = we_s5 && (a_s5 == a_s2);

    wire [63:0] base_fx = hit_s3 ? w_fx_s3 : (hit_s4 ? w_fx_s4 : (hit_s5 ? w_fx_s5 : r_fx_s2));
    wire [63:0] base_fy = hit_s3 ? w_fy_s3 : (hit_s4 ? w_fy_s4 : (hit_s5 ? w_fy_s5 : r_fy_s2));
    wire [63:0] base_fz = hit_s3 ? w_fz_s3 : (hit_s4 ? w_fz_s4 : (hit_s5 ? w_fz_s5 : r_fz_s2));
    wire [63:0] base_pt = hit_s3 ? w_pt_s3 : (hit_s4 ? w_pt_s4 : (hit_s5 ? w_pt_s5 : r_pt_s2));

    always @(posedge clk) begin
        uram_raddr_s0 <= rd_en ? rd_addr : upd_addr;

        if (rst) begin
            v_s0  <= 1'b0;
            v_s1  <= 1'b0;
            v_s2  <= 1'b0;
            we_s3 <= 1'b0;
            we_s4 <= 1'b0;
            we_s5 <= 1'b0;
        end else begin
            v_s0  <= upd_valid;
            v_s1  <= v_s0;
            v_s2  <= v_s1;
            we_s3 <= v_s2;
            we_s4 <= we_s3;
            we_s5 <= we_s4;
        end

        a_s0    <= upd_addr;
        d_fx_s0 <= upd_fx;
        d_fy_s0 <= upd_fy;
        d_fz_s0 <= upd_fz;
        d_pt_s0 <= upd_pt;

        a_s1    <= a_s0;
        d_fx_s1 <= d_fx_s0;
        d_fy_s1 <= d_fy_s0;
        d_fz_s1 <= d_fz_s0;
        d_pt_s1 <= d_pt_s0;

        a_s2    <= a_s1;
        d_fx_s2 <= d_fx_s1;
        d_fy_s2 <= d_fy_s1;
        d_fz_s2 <= d_fz_s1;
        d_pt_s2 <= d_pt_s1;

        a_s3    <= a_s2;
        w_fx_s3 <= base_fx + d_fx_s2;
        w_fy_s3 <= base_fy + d_fy_s2;
        w_fz_s3 <= base_fz + d_fz_s2;
        w_pt_s3 <= base_pt + d_pt_s2;

        a_s4    <= a_s3;
        w_fx_s4 <= w_fx_s3;
        w_fy_s4 <= w_fy_s3;
        w_fz_s4 <= w_fz_s3;
        w_pt_s4 <= w_pt_s3;

        a_s5    <= a_s4;
        w_fx_s5 <= w_fx_s4;
        w_fy_s5 <= w_fy_s4;
        w_fz_s5 <= w_fz_s4;
        w_pt_s5 <= w_pt_s4;
    end

endmodule
