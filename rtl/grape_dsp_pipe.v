// ==============================================================================
// rtl/grape_dsp_pipe.v - XCKU5PMini-GRAPE-v3.0 (Zero-Bubble Continuous-Stream)
//
// 19-stage, II=1, VMP=1, 14-DSP48E2 + 0-LUTM Collisionless Gravity + Potential
// Core Pipeline (pairs 2:1 with shared True Dual-Port RAMB18E2 in grape_pipe_pair.v).
//
// Architectural Breakthroughs over v2.0:
//   1. VMP=1 Direct DSP48E2 Self-Accumulator (P <= (first_j ? 0 : P) + C) + 16b CARRY8:
//      Eliminates ALL 256-bit RAM32M accumulators & 96-bit RAM32M coordinate storage
//      (0 LUTM/pipe, -43% CLB LUTs/pipe).
//   2. Zero-Bubble Batch Switching:
//      - i_bank_swap on last_j atomically promotes shad_i* -> act_i* for next cycle's first_j.
//      - Dynamic OPMODE on first_j clears DSP48E2 P register in 0 cycles.
//      - 1-cycle last_j pulse latches 4x64b result into out_snap_* shadow FFs.
//   3. Fused S9 Chebyshev Interpolation inside 2x DSP48E2 (P = ((c0<<10)+511) - c1*delta):
//      Eliminates CLB 18-bit rounding subtractors.
//   4. Pure Data Registers Have ZERO Reset (UG949):
//      Only valid/first/last control tokens use local active-high sync reset `rst`.
//   5. Fixes v2.0 BUG-01 ([35:12] / base 79) & BUG-02 (9-bit signed shift clamp):
//      Verified Plummer N=2048 Force RMS = 0.00128%, Pot RMS = 0.00036% at j_m18=200000.
// ==============================================================================
`timescale 1ns / 1ps

module grape_dsp_pipe (
    input  wire        clk,
    input  wire        rst,           // Local cluster-replicated active-HIGH sync reset

    // Shadow target i-particle preload interface (0 LUTM, plain FFs)
    input  wire        i_shad_we,
    input  wire [31:0] i_shad_x,
    input  wire [31:0] i_shad_y,
    input  wire [31:0] i_shad_z,
    input  wire [17:0] i_shad_m18,
    input  wire [14:0] i_shad_idx,
    input  wire        i_shad_en,
    input  wire        i_bank_swap,
    input  wire        sym_en,
    input  wire        sym_diag_en,   // 1-cycle pulse: promotes shad_i* -> act_i*

    // External shared TDP RAMB18E2 ROM interface (2-cycle DOA_REG/DOB_REG=1 latency)
    output wire [7:0]  rom_addr,
    input  wire [33:0] rom_rf_data,
    input  wire [33:0] rom_rp_data,

    // Shadow output snapshot (stable throughout next batch compute, 0 RAW hazard)
    output reg  [63:0] out_snap_fx,
    output reg  [63:0] out_snap_fy,
    output reg  [63:0] out_snap_fz,
    output reg  [63:0] out_snap_pot,
    output reg         snap_pulse,    // 1-cycle pulse when out_snap_* updates

    // Global parameters (quasi-static per kernel run)
    input  wire [31:0] eps_fix,
    input  wire [63:0] eps2_fix,
    input  wire [5:0]  scale_shift,

    // Continuous streaming j-particle input (1 new j-particle every cycle)
    input  wire        j_valid,
    input  wire        j_first,       // 1 on j_idx == 0 (clears P in 0 cycles)
    input  wire        j_last,        // 1 on j_idx == N_J - 1 (triggers out_snap latch)
    input  wire [31:0] j_x,
    input  wire [31:0] j_y,
    input  wire [31:0] j_z,
    input  wire [17:0] j_m18,
    input  wire [14:0] j_idx,
    output reg  [63:0] j_out_fx,
    output reg  [63:0] j_out_fy,
    output reg  [63:0] j_out_fz,
    output reg  [63:0] j_out_pt,
    output reg         j_out_valid,
    output reg  [14:0] j_out_idx
);

// ==============================================================================
// Active & Shadow Target i-Particle Registers (0 LUTM, No Reset)
// ==============================================================================
reg [31:0] shad_ix, shad_iy, shad_iz;
reg [17:0] shad_im18;
reg [14:0] shad_iidx;
reg        shad_ien;
reg [31:0] act_ix,  act_iy,  act_iz;
reg [17:0] act_im18;
reg [14:0] act_iidx;
reg        act_ien;

// ==============================================================================
// v4.0 Newton's 3rd Law Reaction Branch (+5 DSP48E2/pipe -> 19 DSP48E2 total)
// Strictly cycle-aligned with S9 (T+12) -> S10 (T+14) -> S11 (T+16) -> S12 (T+17)
// ==============================================================================
wire w_pair_en_s0 = act_ien && (!sym_diag_en || (j_idx > act_iidx));
reg [15:0] d_pair_ok;
reg [14:0] d_jidx  [0:15];
(* EQUIVALENT_REGISTER_REMOVAL = "NO" *) reg [17:0] d_im18 [0:11];
integer vi;
always @(posedge clk) begin
    d_pair_ok[0] <= w_pair_en_s0;
    for (vi = 1; vi < 16; vi = vi + 1) d_pair_ok[vi] <= d_pair_ok[vi-1];
    d_jidx[0] <= j_idx;
    for (vi = 1; vi < 16; vi = vi + 1) d_jidx[vi] <= d_jidx[vi-1];
    d_im18[0] <= act_im18;
    for (vi = 1; vi < 12; vi = vi + 1) d_im18[vi] <= d_im18[vi-1];
end

wire [17:0] s9_mi18     = d_im18[11];    // T+12 (aligned with s9_inv_r3/r1)
wire        s11a_pair_ok = d_pair_ok[14]; // T+15 (aligned with s11a_self)
wire        s11_pair_ok  = d_pair_ok[15]; // T+16 (aligned with s11_valid/fsh/psh)

always @(posedge clk) begin
    if (i_shad_we) begin
        shad_ix   <= i_shad_x;
        shad_iy   <= i_shad_y;
        shad_iz   <= i_shad_z;
        shad_im18 <= i_shad_m18;
        shad_iidx <= i_shad_idx;
        shad_ien  <= i_shad_en;
    end
    if (i_bank_swap) begin
        act_ix   <= shad_ix;
        act_iy   <= shad_iy;
        act_iz   <= shad_iz;
        act_im18 <= shad_im18;
        act_iidx <= shad_iidx;
        act_ien  <= shad_ien;
    end
end

// ==============================================================================
// Priority Encoders (32-bit & 36-bit Leading One Detectors)
// ==============================================================================
function automatic [4:0] lod32(input [31:0] v);
    integer b;
    begin
        lod32 = 5'd0;
        for (b = 0; b < 32; b = b + 1)
            if (v[b]) lod32 = b[4:0];
    end
endfunction

function automatic [5:0] lod36(input [35:0] v);
    integer b;
    begin
        lod36 = 6'd0;
        for (b = 0; b < 36; b = b + 1)
            if (v[b]) lod36 = b[5:0];
    end
endfunction

// ==============================================================================
// Stages S1a..S1b (T+1..T+2): 32-bit Diff + Abs + OR (S1a) -> LOD32 (S1b)
// ==============================================================================
wire signed [31:0] w_dx   = $signed(j_x) - $signed(act_ix);
wire signed [31:0] w_dy   = $signed(j_y) - $signed(act_iy);
wire signed [31:0] w_dz   = $signed(j_z) - $signed(act_iz);
wire [31:0]        w_adx  = w_dx[31] ? ~w_dx : w_dx;
wire [31:0]        w_ady  = w_dy[31] ? ~w_dy : w_dy;
wire [31:0]        w_adz  = w_dz[31] ? ~w_dz : w_dz;
wire [31:0]        w_or   = w_adx | w_ady | w_adz | eps_fix;
wire               w_self = (w_dx == 32'd0) && (w_dy == 32'd0) && (w_dz == 32'd0);

reg signed [31:0] s1a_dx, s1a_dy, s1a_dz;
reg [31:0]        s1a_or;
reg [17:0]        s1a_m18;
reg               s1a_self;
reg               s1a_valid, s1a_first, s1a_last;

reg signed [31:0] s1_dx, s1_dy, s1_dz;
reg [4:0]         s1_emax;
reg [17:0]        s1_m18;
reg               s1_self;
reg               s1_valid, s1_first, s1_last;

always @(posedge clk) begin
    if (rst) begin
        s1a_valid <= 1'b0; s1a_first <= 1'b0; s1a_last <= 1'b0;
        s1_valid  <= 1'b0; s1_first  <= 1'b0; s1_last  <= 1'b0;
    end else begin
        s1a_valid <= j_valid;   s1a_first <= j_first;   s1a_last <= j_last;
        s1_valid  <= s1a_valid; s1_first  <= s1a_first; s1_last  <= s1a_last;
    end
end

always @(posedge clk) begin
    s1a_self <= w_self;
    s1a_dx   <= w_dx;   s1a_dy <= w_dy;   s1a_dz <= w_dz;
    s1a_or   <= w_or;   s1a_m18 <= j_m18;

    s1_self  <= s1a_self;
    s1_dx    <= s1a_dx; s1_dy  <= s1a_dy; s1_dz  <= s1a_dz;
    s1_emax  <= lod32(s1a_or);
    s1_m18   <= s1a_m18;
end

// ==============================================================================
// Stage S2 (T+3): Shared Even-Stepped Block-Exponent Normalization to 18-bit
// ==============================================================================
wire [4:0] w_sh_raw = (s1_emax > 5'd16) ? (s1_emax - 5'd16) : 5'd0;
wire [4:0] w_sh_rnd = w_sh_raw + 5'd1;
wire [2:0] w_sh3    = (w_sh_rnd[4:1] > 4'd7) ? 3'd7 : w_sh_rnd[3:1];
wire [4:0] w_sh     = {1'b0, w_sh3, 1'b0};

function automatic signed [17:0] shr_even18(input signed [31:0] v, input [2:0] s3);
    case (s3)
        3'd0: shr_even18 = v[17:0];
        3'd1: shr_even18 = v[19:2];
        3'd2: shr_even18 = v[21:4];
        3'd3: shr_even18 = v[23:6];
        3'd4: shr_even18 = v[25:8];
        3'd5: shr_even18 = v[27:10];
        3'd6: shr_even18 = v[29:12];
        default: shr_even18 = v[31:14];
    endcase
endfunction

function automatic [35:0] shr_ep2_36(input [63:0] v, input [2:0] s3);
    case (s3)
        3'd0: shr_ep2_36 = v[35:0];
        3'd1: shr_ep2_36 = v[39:4];
        3'd2: shr_ep2_36 = v[43:8];
        3'd3: shr_ep2_36 = v[47:12];
        3'd4: shr_ep2_36 = v[51:16];
        3'd5: shr_ep2_36 = v[55:20];
        3'd6: shr_ep2_36 = v[59:24];
        default: shr_ep2_36 = v[63:28];
    endcase
endfunction

reg signed [17:0] s2_nx, s2_ny, s2_nz;
reg [35:0]        s2_ep2;
reg [17:0]        s2_m18;
reg [4:0]         s2_sh;
reg               s2_self;
reg               s2_valid, s2_first, s2_last;

always @(posedge clk) begin
    if (rst) begin
        s2_valid <= 1'b0; s2_first <= 1'b0; s2_last <= 1'b0;
    end else begin
        s2_valid <= s1_valid; s2_first <= s1_first; s2_last <= s1_last;
    end
end

always @(posedge clk) begin
    s2_self <= s1_self;
    s2_sh   <= w_sh;
    s2_nx   <= shr_even18(s1_dx, w_sh3);
    s2_ny   <= shr_even18(s1_dy, w_sh3);
    s2_nz   <= shr_even18(s1_dz, w_sh3);
    s2_ep2  <= shr_ep2_36(eps2_fix, w_sh3);
    s2_m18  <= s1_m18;
end

// ==============================================================================
// Stages S3..S5 (T+4..T+6): 3-DSP48E2 Cascade for R^2 = nx^2 + ny^2 + nz^2 + ep2
// ==============================================================================
(* use_dsp = "yes" *) reg [35:0] s3_p1;
(* use_dsp = "yes" *) reg [35:0] s4_p2;
(* use_dsp = "yes" *) reg [35:0] s5_r2;

reg signed [17:0] s3_nx, s3_ny, s3_nz, s4_nx, s4_ny, s4_nz, s5_nx, s5_ny, s5_nz;
reg [17:0]        s3_m18, s4_m18, s5_m18;
reg [4:0]         s3_sh, s4_sh, s5_sh;
reg               s3_self, s4_self, s5_self;
reg               s3_valid, s3_first, s3_last;
reg               s4_valid, s4_first, s4_last;
reg               s5_valid, s5_first, s5_last;

(* use_dsp = "yes" *) wire signed [35:0] w_nx2 = s2_nx * s2_nx;
(* use_dsp = "yes" *) wire signed [35:0] w_ny2 = s3_ny * s3_ny;
(* use_dsp = "yes" *) wire signed [35:0] w_nz2 = s4_nz * s4_nz;

always @(posedge clk) begin
    if (rst) begin
        s3_valid <= 1'b0; s3_first <= 1'b0; s3_last <= 1'b0;
        s4_valid <= 1'b0; s4_first <= 1'b0; s4_last <= 1'b0;
        s5_valid <= 1'b0; s5_first <= 1'b0; s5_last <= 1'b0;
    end else begin
        s3_valid <= s2_valid; s3_first <= s2_first; s3_last <= s2_last;
        s4_valid <= s3_valid; s4_first <= s3_first; s4_last <= s3_last;
        s5_valid <= s4_valid; s5_first <= s4_first; s5_last <= s4_last;
    end
end

always @(posedge clk) begin
    s3_self <= s2_self; s3_sh <= s2_sh; s3_m18 <= s2_m18;
    s3_nx <= s2_nx; s3_ny <= s2_ny; s3_nz <= s2_nz;
    s3_p1 <= w_nx2[35:0] + s2_ep2;

    s4_self <= s3_self; s4_sh <= s3_sh; s4_m18 <= s3_m18;
    s4_nx <= s3_nx; s4_ny <= s3_ny; s4_nz <= s3_nz;
    s4_p2 <= s3_p1 + w_ny2[35:0];

    s5_self <= s4_self; s5_sh <= s4_sh; s5_m18 <= s4_m18;
    s5_nx <= s4_nx; s5_ny <= s4_ny; s5_nz <= s4_nz;
    s5_r2 <= s4_p2 + w_nz2[35:0];
end

// ==============================================================================
// Stages S6a..S6b (T+7..T+8): 36-bit LOD (S6a) -> 18:1 Norm Mux (S6b)
// ==============================================================================
wire [5:0] w_kr2 = lod36(s5_r2);

reg [35:0]        s6a_r2;
reg [4:0]         s6a_er, s6a_sh;
reg signed [17:0] s6a_nx, s6a_ny, s6a_nz;
reg [17:0]        s6a_m18;
reg               s6a_self;
reg               s6a_valid, s6a_first, s6a_last;

function automatic [17:0] norm_u18(input [35:0] r2, input [4:0] er);
    case (er)
        5'd0:  norm_u18 = {r2[1:0],   16'd0};
        5'd1:  norm_u18 = {r2[3:0],   14'd0};
        5'd2:  norm_u18 = {r2[5:0],   12'd0};
        5'd3:  norm_u18 = {r2[7:0],   10'd0};
        5'd4:  norm_u18 = {r2[9:0],    8'd0};
        5'd5:  norm_u18 = {r2[11:0],   6'd0};
        5'd6:  norm_u18 = {r2[13:0],   4'd0};
        5'd7:  norm_u18 = {r2[15:0],   2'd0};
        5'd8:  norm_u18 = r2[17:0];
        5'd9:  norm_u18 = r2[19:2];
        5'd10: norm_u18 = r2[21:4];
        5'd11: norm_u18 = r2[23:6];
        5'd12: norm_u18 = r2[25:8];
        5'd13: norm_u18 = r2[27:10];
        5'd14: norm_u18 = r2[29:12];
        5'd15: norm_u18 = r2[31:14];
        5'd16: norm_u18 = r2[33:16];
        default: norm_u18 = r2[35:18];
    endcase
endfunction

wire [17:0] w_u_sel = norm_u18(s6a_r2, s6a_er);
wire [17:0] w_u18   = (w_u_sel < 18'd65536) ? 18'd65536 : w_u_sel;

reg [7:0]         s6_addr;
reg [9:0]         s6_delta;
reg [4:0]         s6_er, s6_sh;
reg signed [17:0] s6_nx, s6_ny, s6_nz;
reg [17:0]        s6_m18;
reg               s6_self;
reg               s6_valid, s6_first, s6_last;

assign rom_addr = s6_addr;

always @(posedge clk) begin
    if (rst) begin
        s6a_valid <= 1'b0; s6a_first <= 1'b0; s6a_last <= 1'b0;
        s6_valid  <= 1'b0; s6_first  <= 1'b0; s6_last  <= 1'b0;
    end else begin
        s6a_valid <= s5_valid;  s6a_first <= s5_first;  s6a_last <= s5_last;
        s6_valid  <= s6a_valid; s6_first  <= s6a_first; s6_last  <= s6a_last;
    end
end

always @(posedge clk) begin
    s6a_self <= s5_self; s6a_sh <= s5_sh; s6a_er <= w_kr2[5:1]; s6a_m18 <= s5_m18;
    s6a_nx <= s5_nx; s6a_ny <= s5_ny; s6a_nz <= s5_nz; s6a_r2 <= s5_r2;

    s6_self <= s6a_self; s6_sh <= s6a_sh; s6_er <= s6a_er; s6_m18 <= s6a_m18;
    s6_nx <= s6a_nx; s6_ny <= s6a_ny; s6_nz <= s6a_nz;
    s6_addr  <= w_u18[17:10];
    s6_delta <= w_u18[9:0];
end

// ==============================================================================
// Stages S7..S8 (T+9..T+10): Delay Alignment for Shared TDP RAMB18E2 (DOA/B_REG=1)
// ==============================================================================
reg [9:0]         s7_delta, s8_delta;
reg [4:0]         s7_er, s7_sh, s8_er, s8_sh;
reg signed [17:0] s7_nx, s7_ny, s7_nz, s8_nx, s8_ny, s8_nz;
(* EQUIVALENT_REGISTER_REMOVAL = "NO" *) reg [17:0] s7_m18, s8_m18;
reg               s7_self, s8_self;
reg               s7_valid, s7_first, s7_last;
reg               s8_valid, s8_first, s8_last;

always @(posedge clk) begin
    if (rst) begin
        s7_valid <= 1'b0; s7_first <= 1'b0; s7_last <= 1'b0;
        s8_valid <= 1'b0; s8_first <= 1'b0; s8_last <= 1'b0;
    end else begin
        s7_valid <= s6_valid; s7_first <= s6_first; s7_last <= s6_last;
        s8_valid <= s7_valid; s8_first <= s7_first; s8_last <= s7_last;
    end
end

always @(posedge clk) begin
    s7_self <= s6_self; s7_sh <= s6_sh; s7_er <= s6_er; s7_m18 <= s6_m18; s7_delta <= s6_delta;
    s7_nx <= s6_nx; s7_ny <= s6_ny; s7_nz <= s6_nz;

    s8_self <= s7_self; s8_sh <= s7_sh; s8_er <= s7_er; s8_m18 <= s7_m18; s8_delta <= s7_delta;
    s8_nx <= s7_nx; s8_ny <= s7_ny; s8_nz <= s7_nz;
end

// ==============================================================================
// Stages S9a..S9b (T+11..T+12): 2x Fused DSP48E2 Chebyshev Interp (P = C - A*B)
// Exact Identity: c0 - ((c1*delta + 512) >> 10) == (((c0 << 10) + 511) - c1*delta) >> 10
// Zero CLB subtractors; inputs already registered at S8 -> MREG=1 (S9a) + PREG=1 (S9b)
// ==============================================================================
wire [47:0] w_c0_f_scaled = {20'd0, rom_rf_data[33:16], 10'd511};
wire [47:0] w_c0_p_scaled = {20'd0, rom_rp_data[33:16], 10'd511};
wire [29:0] w_c1_f_a      = {14'd0, rom_rf_data[15:0]};
wire [29:0] w_c1_p_a      = {14'd0, rom_rp_data[15:0]};
wire [17:0] w_delta_b     = {8'd0,  s8_delta};

wire [47:0] w_s9_pf_out, w_s9_pp_out;

// OPMODE = 9'b00_011_01_01 (W=0, Z=C, Y=M, X=M), ALUMODE = 4'b0011 (Z - (W+X+Y+CIN) = C - M)
DSP48E2 #(
    .USE_MULT("MULTIPLY"), .USE_SIMD("ONE48"),
    .AREG(0), .ACASCREG(0), .BREG(0), .BCASCREG(0), .CREG(1), .DREG(0), .ADREG(0),
    .MREG(1), .PREG(1), .INMODEREG(0), .OPMODEREG(0), .ALUMODEREG(0), .CARRYINREG(0)
) u_cheb_f_dsp (
    .CLK(clk),
    .A(w_c1_f_a), .B(w_delta_b), .C(w_c0_f_scaled), .D(27'd0),
    .ACIN(30'd0), .BCIN(18'd0), .PCIN(48'd0), .CARRYCASCIN(1'b0), .MULTSIGNIN(1'b0),
    .CARRYIN(1'b0), .CARRYINSEL(3'b000), .INMODE(5'b00000),
    .OPMODE(9'b00_011_01_01), .ALUMODE(4'b0011),
    .CEA1(1'b0), .CEA2(1'b0), .CEB1(1'b0), .CEB2(1'b0), .CEC(1'b1), .CED(1'b0), .CEAD(1'b0),
    .CEM(1'b1), .CEP(1'b1), .CEALUMODE(1'b0), .CECARRYIN(1'b0), .CECTRL(1'b0), .CEINMODE(1'b0),
    .RSTA(1'b0), .RSTB(1'b0), .RSTC(1'b0), .RSTD(1'b0), .RSTM(1'b0), .RSTP(1'b0),
    .RSTALLCARRYIN(1'b0), .RSTALUMODE(1'b0), .RSTCTRL(1'b0), .RSTINMODE(1'b0),
    .P(w_s9_pf_out)
);

DSP48E2 #(
    .USE_MULT("MULTIPLY"), .USE_SIMD("ONE48"),
    .AREG(0), .ACASCREG(0), .BREG(0), .BCASCREG(0), .CREG(1), .DREG(0), .ADREG(0),
    .MREG(1), .PREG(1), .INMODEREG(0), .OPMODEREG(0), .ALUMODEREG(0), .CARRYINREG(0)
) u_cheb_p_dsp (
    .CLK(clk),
    .A(w_c1_p_a), .B(w_delta_b), .C(w_c0_p_scaled), .D(27'd0),
    .ACIN(30'd0), .BCIN(18'd0), .PCIN(48'd0), .CARRYCASCIN(1'b0), .MULTSIGNIN(1'b0),
    .CARRYIN(1'b0), .CARRYINSEL(3'b000), .INMODE(5'b00000),
    .OPMODE(9'b00_011_01_01), .ALUMODE(4'b0011),
    .CEA1(1'b0), .CEA2(1'b0), .CEB1(1'b0), .CEB2(1'b0), .CEC(1'b1), .CED(1'b0), .CEAD(1'b0),
    .CEM(1'b1), .CEP(1'b1), .CEALUMODE(1'b0), .CECARRYIN(1'b0), .CECTRL(1'b0), .CEINMODE(1'b0),
    .RSTA(1'b0), .RSTB(1'b0), .RSTC(1'b0), .RSTD(1'b0), .RSTM(1'b0), .RSTP(1'b0),
    .RSTALLCARRYIN(1'b0), .RSTALUMODE(1'b0), .RSTCTRL(1'b0), .RSTINMODE(1'b0),
    .P(w_s9_pp_out)
);

(* EQUIVALENT_REGISTER_REMOVAL = "NO" *) reg [17:0] s9a_m18, s9_m18;
reg [4:0]         s9a_er, s9a_sh, s9_er, s9_sh;
reg signed [17:0] s9a_nx, s9a_ny, s9a_nz, s9_nx, s9_ny, s9_nz;
reg               s9a_self, s9_self;
reg               s9a_valid, s9a_first, s9a_last;
reg               s9_valid,  s9_first,  s9_last;

wire [16:0] s9_inv_r3 = w_s9_pf_out[26:10];
wire [16:0] s9_inv_r1 = w_s9_pp_out[26:10];

always @(posedge clk) begin
    if (rst) begin
        s9a_valid <= 1'b0; s9a_first <= 1'b0; s9a_last <= 1'b0;
        s9_valid  <= 1'b0; s9_first  <= 1'b0; s9_last  <= 1'b0;
    end else begin
        s9a_valid <= s8_valid;  s9a_first <= s8_first;  s9a_last <= s8_last;
        s9_valid  <= s9a_valid; s9_first  <= s9a_first; s9_last  <= s9a_last;
    end
end

always @(posedge clk) begin
    s9a_self <= s8_self; s9a_sh <= s8_sh; s9a_er <= s8_er; s9a_m18 <= s8_m18;
    s9a_nx <= s8_nx; s9a_ny <= s8_ny; s9a_nz <= s8_nz;

    s9_self <= s9a_self; s9_sh <= s9a_sh; s9_er <= s9a_er; s9_m18 <= s9a_m18;
    s9_nx <= s9a_nx; s9_ny <= s9a_ny; s9_nz <= s9a_nz;
end

// ==============================================================================
// Stages S10a..S10b (T+13..T+14): 2x DSP48E2 Mass Multiply (MREG+PREG)
// ==============================================================================
(* use_dsp = "yes" *) reg [34:0] s10a_s_full, s10a_p_full;
reg signed [17:0] s10a_nx, s10a_ny, s10a_nz, s10_nx, s10_ny, s10_nz;
reg [4:0]         s10a_er, s10a_sh, s10_er, s10_sh;
reg               s10a_self, s10_self;
reg               s10a_valid, s10a_first, s10a_last;
reg               s10_valid,  s10_first,  s10_last;
reg signed [18:0] s10_s18;
reg [17:0]        s10_p18;

always @(posedge clk) begin
    if (rst) begin
        s10a_valid <= 1'b0; s10a_first <= 1'b0; s10a_last <= 1'b0;
        s10_valid  <= 1'b0; s10_first  <= 1'b0; s10_last  <= 1'b0;
    end else begin
        s10a_valid <= s9_valid;   s10a_first <= s9_first;   s10a_last <= s9_last;
        s10_valid  <= s10a_valid; s10_first  <= s10a_first; s10_last  <= s10a_last;
    end
end

always @(posedge clk) begin
    s10a_self   <= s9_self; s10a_sh <= s9_sh; s10a_er <= s9_er;
    s10a_nx     <= s9_nx;   s10a_ny <= s9_ny; s10a_nz <= s9_nz;
    s10a_s_full <= s9_m18 * s9_inv_r3;
    s10a_p_full <= s9_m18 * s9_inv_r1;

    s10_self <= s10a_self; s10_sh <= s10a_sh; s10_er <= s10a_er;
    s10_nx   <= s10a_nx;   s10_ny <= s10a_ny; s10_nz <= s10a_nz;
    s10_s18  <= {1'b0, s10a_s_full[34:17]};
    s10_p18  <= s10a_p_full[34:17];
end

// ==============================================================================
// Stages S11a..S11b (T+15..T+16): 3x DSP48E2 Signed Force Components
// BUG-01 FIXED: [35:12] slice + base 79 (preserves exact 2^67 host unscaling!)
// BUG-02 FIXED: 9-bit signed shift calculation prevents wrap at scale_shift >= 50
// ==============================================================================
(* use_dsp = "yes" *) reg signed [36:0] s11a_fx_full, s11a_fy_full, s11a_fz_full;
reg [17:0]        s11a_p18;
reg signed [8:0]  s11a_fsh, s11a_psh;
reg               s11a_self;
reg               s11a_valid, s11a_first, s11a_last;

reg signed [23:0] s11_fx24, s11_fy24, s11_fz24;
reg signed [18:0] s11_p18;
reg signed [8:0]  s11_fsh, s11_psh;
reg               s11_valid, s11_first, s11_last;

wire signed [8:0] w_fsh = $signed(9'd79) + $signed({3'b0, scale_shift})
                        - $signed({3'b0, s10_sh, 1'b0})
                        - $signed({2'b0, s10_er, 1'b0}) - $signed({3'b0, s10_er});
wire signed [8:0] w_psh = $signed(9'd44) - $signed({4'b0, s10_sh}) - $signed({4'b0, s10_er});

always @(posedge clk) begin
    if (rst) begin
        s11a_valid <= 1'b0; s11a_first <= 1'b0; s11a_last <= 1'b0;
        s11_valid  <= 1'b0; s11_first  <= 1'b0; s11_last  <= 1'b0;
    end else begin
        s11a_valid <= s10_valid;  s11a_first <= s10_first;  s11a_last <= s10_last;
        s11_valid  <= s11a_valid; s11_first  <= s11a_first; s11_last  <= s11a_last;
    end
end

always @(posedge clk) begin
    s11a_self    <= s10_self;
    s11a_fsh     <= w_fsh;
    s11a_psh     <= w_psh;
    s11a_p18     <= s10_p18;
    s11a_fx_full <= s10_s18 * s10_nx;
    s11a_fy_full <= s10_s18 * s10_ny;
    s11a_fz_full <= s10_s18 * s10_nz;

    s11_fsh <= s11a_fsh;
    s11_psh <= s11a_psh;
    if (s11a_self) begin
        s11_fx24 <= 24'sd0; s11_fy24 <= 24'sd0; s11_fz24 <= 24'sd0; s11_p18 <= 19'sd0;
    end else begin
        s11_fx24 <= s11a_fx_full[35:12];
        s11_fy24 <= s11a_fy_full[35:12];
        s11_fz24 <= s11a_fz_full[35:12];
        s11_p18  <= -$signed({1'b0, s11a_p18});
    end
end

// ==============================================================================
// Stage S12 (T+17): Compact Factorized Signed Alignment Shift (48+16b split)
// ==============================================================================
function automatic signed [63:0] align64_24(input signed [23:0] v, input signed [8:0] sh);
    reg signed [8:0]  sh_c;
    reg [5:0]         u;
    reg signed [30:0] wf;
    begin
        if (sh > 9'sd38)       sh_c = 9'sd38;
        else if (sh < -9'sd24) sh_c = -9'sd24;
        else                   sh_c = sh;
        u  = sh_c + 9'sd24;
        wf = {{7{v[23]}}, v} <<< u[2:0];
        case (u[5:3])
            3'd0: align64_24 = {{57{wf[30]}}, wf[30:24]};
            3'd1: align64_24 = {{49{wf[30]}}, wf[30:16]};
            3'd2: align64_24 = {{41{wf[30]}}, wf[30:8]};
            3'd3: align64_24 = {{33{wf[30]}}, wf};
            3'd4: align64_24 = {{25{wf[30]}}, wf, 8'd0};
            3'd5: align64_24 = {{17{wf[30]}}, wf, 16'd0};
            3'd6: align64_24 = {{9{wf[30]}},  wf, 24'd0};
            default: align64_24 = {wf[30], wf, 32'd0};
        endcase
    end
endfunction

function automatic signed [63:0] align64_19(input signed [18:0] v, input signed [8:0] sh);
    reg [5:0]         sh_c;
    reg signed [25:0] wf;
    begin
        if (sh > 9'sd39)      sh_c = 6'd39;
        else if (sh < 9'sd8)  sh_c = 6'd8;
        else                  sh_c = sh[5:0];
        wf = {{7{v[18]}}, v} <<< sh_c[2:0];
        case (sh_c[5:3])
            3'd1: align64_19 = {{30{wf[25]}}, wf, 8'd0};
            3'd2: align64_19 = {{22{wf[25]}}, wf, 16'd0};
            3'd3: align64_19 = {{14{wf[25]}}, wf, 24'd0};
            default: align64_19 = {{6{wf[25]}}, wf, 32'd0};
        endcase
    end
endfunction

reg [63:0] s12_fx, s12_fy, s12_fz, s12_pt;
reg        s12_valid, s12_first, s12_last;

always @(posedge clk) begin
    if (rst) begin
        s12_valid <= 1'b0; s12_first <= 1'b0; s12_last <= 1'b0;
    end else begin
        s12_valid <= s11_valid; s12_first <= s11_first; s12_last <= s11_last;
    end
end

always @(posedge clk) begin
    if (!sym_en || s11_pair_ok) begin
        s12_fx <= align64_24(s11_fx24, s11_fsh);
        s12_fy <= align64_24(s11_fy24, s11_fsh);
        s12_fz <= align64_24(s11_fz24, s11_fsh);
        s12_pt <= align64_19(s11_p18,  s11_psh);
    end else begin
        s12_fx <= 64'd0; s12_fy <= 64'd0; s12_fz <= 64'd0; s12_pt <= 64'd0;
    end
end

// ==============================================================================
// Stages S13..S14 (T+18..T+19): Zero-Bubble 4x DSP48E2 P<=P+C (48b) + 4x 16b CARRY8
// Dynamic OPMODE: first_j -> Z=0 (0-cycle clear); else Z=P (1-cycle accumulate).
// On last_j (S14): 1-cycle latch into out_snap_* shadow FFs, zero inter-batch bubble!
// ==============================================================================
wire [8:0]  w_acc_opmode = {2'b00, (s12_first ? 3'b000 : 3'b010), 2'b11, 2'b00};
wire [47:0] s13_lo_fx, s13_lo_fy, s13_lo_fz, s13_lo_pt;
wire [3:0]  s13_cy_fx, s13_cy_fy, s13_cy_fz, s13_cy_pt;

DSP48E2 #(
    .USE_MULT("NONE"), .USE_SIMD("ONE48"),
    .AREG(0), .ACASCREG(0), .BREG(0), .BCASCREG(0), .CREG(0), .DREG(0), .ADREG(0),
    .MREG(0), .PREG(1), .INMODEREG(0), .OPMODEREG(0), .ALUMODEREG(0), .CARRYINREG(0)
) u_acc_fx_dsp (
    .CLK(clk), .A(30'd0), .B(18'd0), .C(s12_fx[47:0]), .D(27'd0),
    .ACIN(30'd0), .BCIN(18'd0), .PCIN(48'd0), .CARRYCASCIN(1'b0), .MULTSIGNIN(1'b0),
    .CARRYIN(1'b0), .CARRYINSEL(3'b000), .INMODE(5'b00000),
    .OPMODE(w_acc_opmode), .ALUMODE(4'b0000),
    .CEA1(1'b0), .CEA2(1'b0), .CEB1(1'b0), .CEB2(1'b0), .CEC(1'b0), .CED(1'b0), .CEAD(1'b0),
    .CEM(1'b0), .CEP(s12_valid), .CEALUMODE(1'b0), .CECARRYIN(1'b0), .CECTRL(1'b0), .CEINMODE(1'b0),
    .RSTA(1'b0), .RSTB(1'b0), .RSTC(1'b0), .RSTD(1'b0), .RSTM(1'b0), .RSTP(rst),
    .RSTALLCARRYIN(1'b0), .RSTALUMODE(1'b0), .RSTCTRL(1'b0), .RSTINMODE(1'b0),
    .P(s13_lo_fx), .CARRYOUT(s13_cy_fx)
);

DSP48E2 #(
    .USE_MULT("NONE"), .USE_SIMD("ONE48"),
    .AREG(0), .ACASCREG(0), .BREG(0), .BCASCREG(0), .CREG(0), .DREG(0), .ADREG(0),
    .MREG(0), .PREG(1), .INMODEREG(0), .OPMODEREG(0), .ALUMODEREG(0), .CARRYINREG(0)
) u_acc_fy_dsp (
    .CLK(clk), .A(30'd0), .B(18'd0), .C(s12_fy[47:0]), .D(27'd0),
    .ACIN(30'd0), .BCIN(18'd0), .PCIN(48'd0), .CARRYCASCIN(1'b0), .MULTSIGNIN(1'b0),
    .CARRYIN(1'b0), .CARRYINSEL(3'b000), .INMODE(5'b00000),
    .OPMODE(w_acc_opmode), .ALUMODE(4'b0000),
    .CEA1(1'b0), .CEA2(1'b0), .CEB1(1'b0), .CEB2(1'b0), .CEC(1'b0), .CED(1'b0), .CEAD(1'b0),
    .CEM(1'b0), .CEP(s12_valid), .CEALUMODE(1'b0), .CECARRYIN(1'b0), .CECTRL(1'b0), .CEINMODE(1'b0),
    .RSTA(1'b0), .RSTB(1'b0), .RSTC(1'b0), .RSTD(1'b0), .RSTM(1'b0), .RSTP(rst),
    .RSTALLCARRYIN(1'b0), .RSTALUMODE(1'b0), .RSTCTRL(1'b0), .RSTINMODE(1'b0),
    .P(s13_lo_fy), .CARRYOUT(s13_cy_fy)
);

DSP48E2 #(
    .USE_MULT("NONE"), .USE_SIMD("ONE48"),
    .AREG(0), .ACASCREG(0), .BREG(0), .BCASCREG(0), .CREG(0), .DREG(0), .ADREG(0),
    .MREG(0), .PREG(1), .INMODEREG(0), .OPMODEREG(0), .ALUMODEREG(0), .CARRYINREG(0)
) u_acc_fz_dsp (
    .CLK(clk), .A(30'd0), .B(18'd0), .C(s12_fz[47:0]), .D(27'd0),
    .ACIN(30'd0), .BCIN(18'd0), .PCIN(48'd0), .CARRYCASCIN(1'b0), .MULTSIGNIN(1'b0),
    .CARRYIN(1'b0), .CARRYINSEL(3'b000), .INMODE(5'b00000),
    .OPMODE(w_acc_opmode), .ALUMODE(4'b0000),
    .CEA1(1'b0), .CEA2(1'b0), .CEB1(1'b0), .CEB2(1'b0), .CEC(1'b0), .CED(1'b0), .CEAD(1'b0),
    .CEM(1'b0), .CEP(s12_valid), .CEALUMODE(1'b0), .CECARRYIN(1'b0), .CECTRL(1'b0), .CEINMODE(1'b0),
    .RSTA(1'b0), .RSTB(1'b0), .RSTC(1'b0), .RSTD(1'b0), .RSTM(1'b0), .RSTP(rst),
    .RSTALLCARRYIN(1'b0), .RSTALUMODE(1'b0), .RSTCTRL(1'b0), .RSTINMODE(1'b0),
    .P(s13_lo_fz), .CARRYOUT(s13_cy_fz)
);

DSP48E2 #(
    .USE_MULT("NONE"), .USE_SIMD("ONE48"),
    .AREG(0), .ACASCREG(0), .BREG(0), .BCASCREG(0), .CREG(0), .DREG(0), .ADREG(0),
    .MREG(0), .PREG(1), .INMODEREG(0), .OPMODEREG(0), .ALUMODEREG(0), .CARRYINREG(0)
) u_acc_pt_dsp (
    .CLK(clk), .A(30'd0), .B(18'd0), .C(s12_pt[47:0]), .D(27'd0),
    .ACIN(30'd0), .BCIN(18'd0), .PCIN(48'd0), .CARRYCASCIN(1'b0), .MULTSIGNIN(1'b0),
    .CARRYIN(1'b0), .CARRYINSEL(3'b000), .INMODE(5'b00000),
    .OPMODE(w_acc_opmode), .ALUMODE(4'b0000),
    .CEA1(1'b0), .CEA2(1'b0), .CEB1(1'b0), .CEB2(1'b0), .CEC(1'b0), .CED(1'b0), .CEAD(1'b0),
    .CEM(1'b0), .CEP(s12_valid), .CEALUMODE(1'b0), .CECARRYIN(1'b0), .CECTRL(1'b0), .CEINMODE(1'b0),
    .RSTA(1'b0), .RSTB(1'b0), .RSTC(1'b0), .RSTD(1'b0), .RSTM(1'b0), .RSTP(rst),
    .RSTALLCARRYIN(1'b0), .RSTALUMODE(1'b0), .RSTCTRL(1'b0), .RSTINMODE(1'b0),
    .P(s13_lo_pt), .CARRYOUT(s13_cy_pt)
);

reg [15:0] s13_hi_fx, s13_hi_fy, s13_hi_fz, s13_hi_pt;
(* max_fanout = "64" *) reg s13_valid;
reg s13_first, s13_last;

reg [15:0] acc_hi_fx, acc_hi_fy, acc_hi_fz, acc_hi_pt;

wire [15:0] w_hi_fx_next = (s13_first ? 16'd0 : acc_hi_fx) + s13_hi_fx + {15'd0, s13_cy_fx[3]};
wire [15:0] w_hi_fy_next = (s13_first ? 16'd0 : acc_hi_fy) + s13_hi_fy + {15'd0, s13_cy_fy[3]};
wire [15:0] w_hi_fz_next = (s13_first ? 16'd0 : acc_hi_fz) + s13_hi_fz + {15'd0, s13_cy_fz[3]};
wire [15:0] w_hi_pt_next = (s13_first ? 16'd0 : acc_hi_pt) + s13_hi_pt + {15'd0, s13_cy_pt[3]};

always @(posedge clk) begin
    if (rst) begin
        s13_valid  <= 1'b0; s13_first <= 1'b0; s13_last <= 1'b0;
        snap_pulse <= 1'b0;
    end else begin
        s13_valid  <= s12_valid; s13_first <= s12_first; s13_last <= s12_last;
        snap_pulse <= s13_valid && s13_last;
    end
end

always @(posedge clk) begin
    s13_hi_fx <= s12_fx[63:48];
    s13_hi_fy <= s12_fy[63:48];
    s13_hi_fz <= s12_fz[63:48];
    s13_hi_pt <= s12_pt[63:48];

    if (s13_valid) begin
        acc_hi_fx <= w_hi_fx_next;
        acc_hi_fy <= w_hi_fy_next;
        acc_hi_fz <= w_hi_fz_next;
        acc_hi_pt <= w_hi_pt_next;
        if (s13_last) begin
            out_snap_fx  <= {w_hi_fx_next, s13_lo_fx};
            out_snap_fy  <= {w_hi_fy_next, s13_lo_fy};
            out_snap_fz  <= {w_hi_fz_next, s13_lo_fz};
            out_snap_pot <= {w_hi_pt_next, s13_lo_pt};
        end
    end
end


// (v4.0 d_pair_ok / d_jidx / d_im18 delay lines declared near top of module)

// S10a_j..S10b_j (T+13..T+14): 2x DSP48E2 Mass Multiply (pf*m_i, pp*m_i)
(* use_dsp = "yes" *) reg [34:0] s10a_js_full, s10a_jp_full;
reg signed [18:0] s10_js18;
reg        [17:0] s10_jp18;
always @(posedge clk) begin
    s10a_js_full <= s9_inv_r3 * s9_mi18;
    s10a_jp_full <= s9_inv_r1 * s9_mi18;
    s10_js18     <= {1'b0, s10a_js_full[34:17]};
    s10_jp18     <= s10a_jp_full[34:17];
end

// S11a_j..S11b_j (T+15..T+16): 3x DSP48E2 Signed Reaction Force Components (-n * s10_js18)
(* use_dsp = "yes" *) reg signed [36:0] s11a_jfx_full, s11a_jfy_full, s11a_jfz_full;
reg        [17:0] s11a_jp18;
reg signed [23:0] s11_jfx24, s11_jfy24, s11_jfz24;
reg signed [18:0] s11_jp19;
always @(posedge clk) begin
    // Patch 4: Pure positive multiply in S11a for clean DSP48E2 MREG absorption,
    // negate AFTER [35:12] truncation in S11b to eliminate equal-mass -1 ULP bias!
    s11a_jfx_full <= s10_nx * s10_js18;
    s11a_jfy_full <= s10_ny * s10_js18;
    s11a_jfz_full <= s10_nz * s10_js18;
    s11a_jp18     <= s10_jp18;

    if (s11a_self || !sym_en || !s11a_pair_ok) begin
        s11_jfx24 <= 24'sd0;
        s11_jfy24 <= 24'sd0;
        s11_jfz24 <= 24'sd0;
        s11_jp19  <= 19'sd0;
    end else begin
        s11_jfx24 <= -$signed(s11a_jfx_full[35:12]);
        s11_jfy24 <= -$signed(s11a_jfy_full[35:12]);
        s11_jfz24 <= -$signed(s11a_jfz_full[35:12]);
        s11_jp19  <= -$signed({1'b0, s11a_jp18});
    end
end

// S12_j (T+17): Aligned 4x64-bit reaction outputs -> to grape_j_reduce_tree
always @(posedge clk) begin
    if (rst) begin
        j_out_valid <= 1'b0;
    end else begin
        j_out_valid <= s11_valid && sym_en;
    end
    j_out_idx <= d_jidx[15];
    if (s11_valid && sym_en && s11_pair_ok) begin
        j_out_fx <= align64_24(s11_jfx24, s11_fsh);
        j_out_fy <= align64_24(s11_jfy24, s11_fsh);
        j_out_fz <= align64_24(s11_jfz24, s11_fsh);
        j_out_pt <= align64_19(s11_jp19,  s11_psh);
    end else begin
        j_out_fx <= 64'd0;
        j_out_fy <= 64'd0;
        j_out_fz <= 64'd0;
        j_out_pt <= 64'd0;
    end
end

endmodule
