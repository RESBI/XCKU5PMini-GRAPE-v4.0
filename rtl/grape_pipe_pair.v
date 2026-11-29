// ==============================================================================
// rtl/grape_pipe_pair.v - XCKU5PMini-GRAPE-v4.0
//
// Paired Dual-Pipe Tile sharing 2x True Dual-Port (TDP) RAMB18E2 Chebyshev ROMs
// and exporting both i-side snapshots and j-side reaction vectors (fx,fy,fz,pt).
// ==============================================================================
`timescale 1ns / 1ps

module grape_pipe_pair (
    input  wire        clk,
    input  wire        rst,

    // Pipe 0 shadow load, i-snapshot, and j-reaction output
    input  wire        p0_shad_we,
    output wire [63:0] p0_snap_fx,
    output wire [63:0] p0_snap_fy,
    output wire [63:0] p0_snap_fz,
    output wire [63:0] p0_snap_pot,
    output wire        p0_snap_pulse,
    output wire [63:0] p0_j_out_fx,
    output wire [63:0] p0_j_out_fy,
    output wire [63:0] p0_j_out_fz,
    output wire [63:0] p0_j_out_pt,
    output wire        p0_j_out_valid,
    output wire [14:0] p0_j_out_idx,

    // Pipe 1 shadow load, i-snapshot, and j-reaction output
    input  wire        p1_shad_we,
    output wire [63:0] p1_snap_fx,
    output wire [63:0] p1_snap_fy,
    output wire [63:0] p1_snap_fz,
    output wire [63:0] p1_snap_pot,
    output wire        p1_snap_pulse,
    output wire [63:0] p1_j_out_fx,
    output wire [63:0] p1_j_out_fy,
    output wire [63:0] p1_j_out_fz,
    output wire [63:0] p1_j_out_pt,

    // Shared shadow i-particle data & bank swap
    input  wire [31:0] i_shad_x,
    input  wire [31:0] i_shad_y,
    input  wire [31:0] i_shad_z,
    input  wire [17:0] i_shad_m18,
    input  wire [14:0] i_shad_idx,
    input  wire        i_shad_en,
    input  wire        i_bank_swap,

    // Symmetric Newton's 3rd Law controls
    input  wire        sym_en,
    input  wire        sym_diag_en,

    // Global parameters
    input  wire [31:0] eps_fix,
    input  wire [63:0] eps2_fix,
    input  wire [5:0]  scale_shift,

    // Broadcast j-stream
    input  wire        j_valid,
    input  wire        j_first,
    input  wire        j_last,
    input  wire [31:0] j_x,
    input  wire [31:0] j_y,
    input  wire [31:0] j_z,
    input  wire [17:0] j_m18,
    input  wire [14:0] j_idx
);

`include "grape_dsp_luts.vh"

wire [7:0]  p0_addr, p1_addr;
reg  [33:0] p0_rf_s7, p0_rp_s7, p0_rf_s8, p0_rp_s8;
reg  [33:0] p1_rf_s7, p1_rp_s7, p1_rf_s8, p1_rp_s8;

// Shared True Dual-Port RAMB18E2 ROM inference (DOA_REG=1, DOB_REG=1, No Reset)
always @(posedge clk) begin
    p0_rf_s7 <= rom_inv_r3[p0_addr];
    p0_rp_s7 <= rom_inv_r1[p0_addr];
    p0_rf_s8 <= p0_rf_s7;
    p0_rp_s8 <= p0_rp_s7;

    p1_rf_s7 <= rom_inv_r3[p1_addr];
    p1_rp_s7 <= rom_inv_r1[p1_addr];
    p1_rf_s8 <= p1_rf_s7;
    p1_rp_s8 <= p1_rp_s7;
end

grape_dsp_pipe u_pipe0 (
    .clk          (clk),
    .rst          (rst),
    .i_shad_we    (p0_shad_we),
    .i_shad_x     (i_shad_x),
    .i_shad_y     (i_shad_y),
    .i_shad_z     (i_shad_z),
    .i_shad_m18   (i_shad_m18),
    .i_shad_idx   (i_shad_idx),
    .i_shad_en    (i_shad_en),
    .i_bank_swap  (i_bank_swap),
    .sym_en       (sym_en),
    .sym_diag_en  (sym_diag_en),
    .rom_addr     (p0_addr),
    .rom_rf_data  (p0_rf_s8),
    .rom_rp_data  (p0_rp_s8),
    .out_snap_fx  (p0_snap_fx),
    .out_snap_fy  (p0_snap_fy),
    .out_snap_fz  (p0_snap_fz),
    .out_snap_pot (p0_snap_pot),
    .snap_pulse   (p0_snap_pulse),
    .eps_fix      (eps_fix),
    .eps2_fix     (eps2_fix),
    .scale_shift  (scale_shift),
    .j_valid      (j_valid),
    .j_first      (j_first),
    .j_last       (j_last),
    .j_x          (j_x),
    .j_y          (j_y),
    .j_z          (j_z),
    .j_m18        (j_m18),
    .j_idx        (j_idx),
    .j_out_fx     (p0_j_out_fx),
    .j_out_fy     (p0_j_out_fy),
    .j_out_fz     (p0_j_out_fz),
    .j_out_pt     (p0_j_out_pt),
    .j_out_valid  (p0_j_out_valid),
    .j_out_idx    (p0_j_out_idx)
);

grape_dsp_pipe u_pipe1 (
    .clk          (clk),
    .rst          (rst),
    .i_shad_we    (p1_shad_we),
    .i_shad_x     (i_shad_x),
    .i_shad_y     (i_shad_y),
    .i_shad_z     (i_shad_z),
    .i_shad_m18   (i_shad_m18),
    .i_shad_idx   (i_shad_idx),
    .i_shad_en    (i_shad_en),
    .i_bank_swap  (i_bank_swap),
    .sym_en       (sym_en),
    .sym_diag_en  (sym_diag_en),
    .rom_addr     (p1_addr),
    .rom_rf_data  (p1_rf_s8),
    .rom_rp_data  (p1_rp_s8),
    .out_snap_fx  (p1_snap_fx),
    .out_snap_fy  (p1_snap_fy),
    .out_snap_fz  (p1_snap_fz),
    .out_snap_pot (p1_snap_pot),
    .snap_pulse   (p1_snap_pulse),
    .eps_fix      (eps_fix),
    .eps2_fix     (eps2_fix),
    .scale_shift  (scale_shift),
    .j_valid      (j_valid),
    .j_first      (j_first),
    .j_last       (j_last),
    .j_x          (j_x),
    .j_y          (j_y),
    .j_z          (j_z),
    .j_m18        (j_m18),
    .j_idx        (j_idx),
    .j_out_fx     (p1_j_out_fx),
    .j_out_fy     (p1_j_out_fy),
    .j_out_fz     (p1_j_out_fz),
    .j_out_pt     (p1_j_out_pt),
    .j_out_valid  (),
    .j_out_idx    ()
);

endmodule
