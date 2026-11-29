// ==============================================================================
// rtl/grape_pipe_array.v - XCKU5PMini-GRAPE-v4.0 (Patch 4: DSP48E2 Reduction Tree)
//
// Parameterized clustered array of NUM_PIPES (64/72, multiple of 8)
// v4.0 19-DSP48E2 Newton's 3rd Law dual-output pipelines:
//   - Level-1 (8->1, 6-cycle DSP48E2 ONE48) 4x64-bit j-reduction placed directly
//     inside gen_cl[c], offloading 224 64-bit adders to idle DSP48E2 primitives
//     and keeping all 2,048b/cluster per-pipe reaction wires strictly local!
//   - Level-2 inter-cluster DSP48E2 reduction in grape_j_reduce_tree (6 cycles for 64p).
//   - Total j-tree latency for 64p (8 clusters): 12 cycles; saves ~12,096 LUTs & ~1,512 CARRY8!
//   - 32x UltraRAM (32K x 256b) j_acc buffer with URAM288 internal OREG + 3-tap fwd.
// ==============================================================================
`timescale 1ns / 1ps

module grape_pipe_array #(
    parameter NUM_PIPES = 64,
    parameter PIPE_AW   = 7,
    parameter JBUF_AW   = 15
) (
    input  wire                clk,
    input  wire                rstn,

    // Shadow target i-particle preload interface
    input  wire                i_shad_we,
    input  wire [PIPE_AW-1:0]  i_shad_pipe,
    input  wire [31:0]         i_shad_x,
    input  wire [31:0]         i_shad_y,
    input  wire [31:0]         i_shad_z,
    input  wire [17:0]         i_shad_m18,
    input  wire [JBUF_AW-1:0]  i_shad_idx,
    input  wire                i_shad_en,
    input  wire                i_bank_swap,

    // Symmetric Newton's 3rd Law controls
    input  wire                sym_en,
    input  wire                sym_diag_en,

    // Pipelined shadow i-output readout interface (2-cycle registered latency)
    input  wire [PIPE_AW-1:0]  rd_pipe,
    output reg  [63:0]         rd_fx,
    output reg  [63:0]         rd_fy,
    output reg  [63:0]         rd_fz,
    output reg  [63:0]         rd_pot,
    output wire                snap_done_pulse,

    // j_acc 32xURAM clear & DMA readout interface
    input  wire                jacc_clr_we,
    input  wire [JBUF_AW-1:0]  jacc_clr_addr,
    input  wire                jacc_rd_en,
    input  wire [JBUF_AW-1:0]  jacc_rd_addr,
    output wire [255:0]        jacc_rd_data,

    // Global parameters
    input  wire [31:0]         eps_fix,
    input  wire [63:0]         eps2_fix,
    input  wire [5:0]          scale_shift,

    // Continuous broadcast j-particle stream
    input  wire                j_valid,
    input  wire                j_first,
    input  wire                j_last,
    input  wire [31:0]         j_x,
    input  wire [31:0]         j_y,
    input  wire [31:0]         j_z,
    input  wire [17:0]         j_m18,
    input  wire [JBUF_AW-1:0]  j_idx
);

    localparam NUM_CLUSTERS = (NUM_PIPES + 7) / 8;

    // ------------------------------------------------------------------
    // Cluster-replicated active-HIGH synchronous reset tree (UG949)
    // ------------------------------------------------------------------
    (* dont_touch = "true" *) reg [NUM_CLUSTERS-1:0] cl_rst_p1;
    (* max_fanout = 64 *) reg [NUM_CLUSTERS-1:0] cl_rst_p2;
    (* dont_touch = "true" *) reg                    root_rst;

    always @(posedge clk) begin
        root_rst  <= ~rstn;
        cl_rst_p1 <= {NUM_CLUSTERS{~rstn}};
        cl_rst_p2 <= cl_rst_p1;
    end

    // ------------------------------------------------------------------
    // Level-1 root broadcast registers (NO reset on data registers!)
    // ------------------------------------------------------------------
    (* dont_touch = "true" *) reg               b1_valid, b1_first, b1_last, b1_swap;
    (* dont_touch = "true" *) reg               b1_sym_en, b1_sym_diag;
    (* dont_touch = "true" *) reg [31:0]        b1_jx, b1_jy, b1_jz;
    (* dont_touch = "true" *) reg [17:0]        b1_jm;
    (* dont_touch = "true" *) reg [JBUF_AW-1:0] b1_jidx;
    (* dont_touch = "true" *) reg [31:0]        b1_eps_fix;
    (* dont_touch = "true" *) reg [63:0]        b1_eps2_fix;
    (* dont_touch = "true" *) reg [5:0]         b1_scale_shift;

    always @(posedge clk) begin
        if (root_rst) begin
            b1_valid <= 1'b0; b1_first <= 1'b0; b1_last <= 1'b0; b1_swap <= 1'b0;
        end else begin
            b1_valid <= j_valid; b1_first <= j_first; b1_last <= j_last; b1_swap <= i_bank_swap;
        end
    end

    always @(posedge clk) begin
        b1_sym_en      <= sym_en;
        b1_sym_diag    <= sym_diag_en;
        b1_jx          <= j_x;
        b1_jy          <= j_y;
        b1_jz          <= j_z;
        b1_jm          <= j_m18;
        b1_jidx        <= j_idx;
        b1_eps_fix     <= eps_fix;
        b1_eps2_fix    <= eps2_fix;
        b1_scale_shift <= scale_shift;
    end

    // Cluster-level registered readout outputs (Cycle 1)
    reg [63:0] cl_rd_fx  [0:NUM_CLUSTERS-1];
    reg [63:0] cl_rd_fy  [0:NUM_CLUSTERS-1];
    reg [63:0] cl_rd_fz  [0:NUM_CLUSTERS-1];
    reg [63:0] cl_rd_pot [0:NUM_CLUSTERS-1];
    wire [NUM_CLUSTERS-1:0] cl_snap_pulse;

    // Pre-reduced cluster-level reaction sums (8x fewer wires than per-pipe!)
    wire [NUM_CLUSTERS*64-1:0] cl_red_fx;
    wire [NUM_CLUSTERS*64-1:0] cl_red_fy;
    wire [NUM_CLUSTERS*64-1:0] cl_red_fz;
    wire [NUM_CLUSTERS*64-1:0] cl_red_pt;
    wire [NUM_CLUSTERS-1:0]    cl_red_valid;
    wire [JBUF_AW-1:0]         cl_red_idx [0:NUM_CLUSTERS-1];

    assign snap_done_pulse = cl_snap_pulse[0];

    reg [PIPE_AW-4:0] rd_cl_sel_d1;

    genvar c, k, r;
    generate
        for (c = 0; c < NUM_CLUSTERS; c = c + 1) begin : gen_cl
            (* dont_touch = "true" *) reg               cl_valid, cl_first, cl_last, cl_swap;
            (* dont_touch = "true" *) reg               cl_sym_en, cl_sym_diag;
            (* dont_touch = "true" *) reg [31:0]        cl_jx, cl_jy, cl_jz;
            (* dont_touch = "true" *) reg [17:0]        cl_jm;
            (* dont_touch = "true" *) reg [JBUF_AW-1:0] cl_jidx;
            (* dont_touch = "true" *) reg [31:0]        cl_eps_fix;
            (* dont_touch = "true" *) reg [63:0]        cl_eps2_fix;
            (* dont_touch = "true" *) reg [5:0]         cl_scale_shift;

            // Registered cluster-local shadow write broadcast
            reg               cl_shad_we;
            reg [2:0]         cl_shad_sub;
            reg [31:0]        cl_shad_x, cl_shad_y, cl_shad_z;
            reg [17:0]        cl_shad_m18;
            reg [JBUF_AW-1:0] cl_shad_idx;
            reg               cl_shad_en;

            always @(posedge clk) begin
                if (cl_rst_p2[c]) begin
                    cl_valid   <= 1'b0; cl_first <= 1'b0; cl_last <= 1'b0; cl_swap <= 1'b0;
                    cl_shad_we <= 1'b0;
                end else begin
                    cl_valid   <= b1_valid; cl_first <= b1_first; cl_last <= b1_last; cl_swap <= b1_swap;
                    cl_shad_we <= i_shad_we && (i_shad_pipe[PIPE_AW-1:3] == c[PIPE_AW-4:0]);
                end
            end

            always @(posedge clk) begin
                cl_sym_en      <= b1_sym_en;
                cl_sym_diag    <= b1_sym_diag;
                cl_jx          <= b1_jx;
                cl_jy          <= b1_jy;
                cl_jz          <= b1_jz;
                cl_jm          <= b1_jm;
                cl_jidx        <= b1_jidx;
                cl_eps_fix     <= b1_eps_fix;
                cl_eps2_fix    <= b1_eps2_fix;
                cl_scale_shift <= b1_scale_shift;
                cl_shad_sub    <= i_shad_pipe[2:0];
                cl_shad_x      <= i_shad_x;
                cl_shad_y      <= i_shad_y;
                cl_shad_z      <= i_shad_z;
                cl_shad_m18    <= i_shad_m18;
                cl_shad_idx    <= i_shad_idx;
                cl_shad_en     <= i_shad_en;
            end

            wire [63:0] lp_fx  [0:7];
            wire [63:0] lp_fy  [0:7];
            wire [63:0] lp_fz  [0:7];
            wire [63:0] lp_pot [0:7];
            wire [7:0]  lp_snap;

            // Cluster-local per-pipe j-reaction outputs
            wire [63:0] lp_j_fx [0:7];
            wire [63:0] lp_j_fy [0:7];
            wire [63:0] lp_j_fz [0:7];
            wire [63:0] lp_j_pt [0:7];
            wire [3:0]  pair_j_valid;
            wire [14:0] pair_j_idx [0:3];

            assign cl_snap_pulse[c] = lp_snap[0];

            for (k = 0; k < 4; k = k + 1) begin : gen_pair
                localparam [2:0] P0_SUB = 2 * k;
                localparam [2:0] P1_SUB = 2 * k + 1;
                wire w_we0 = cl_shad_we && (cl_shad_sub == P0_SUB);
                wire w_we1 = cl_shad_we && (cl_shad_sub == P1_SUB);

                grape_pipe_pair u_pair (
                    .clk            (clk),
                    .rst            (cl_rst_p2[c]),
                    .p0_shad_we     (w_we0),
                    .p0_snap_fx     (lp_fx[P0_SUB]),
                    .p0_snap_fy     (lp_fy[P0_SUB]),
                    .p0_snap_fz     (lp_fz[P0_SUB]),
                    .p0_snap_pot    (lp_pot[P0_SUB]),
                    .p0_snap_pulse  (lp_snap[P0_SUB]),
                    .p0_j_out_fx    (lp_j_fx[P0_SUB]),
                    .p0_j_out_fy    (lp_j_fy[P0_SUB]),
                    .p0_j_out_fz    (lp_j_fz[P0_SUB]),
                    .p0_j_out_pt    (lp_j_pt[P0_SUB]),
                    .p0_j_out_valid (pair_j_valid[k]),
                    .p0_j_out_idx   (pair_j_idx[k]),
                    .p1_shad_we     (w_we1),
                    .p1_snap_fx     (lp_fx[P1_SUB]),
                    .p1_snap_fy     (lp_fy[P1_SUB]),
                    .p1_snap_fz     (lp_fz[P1_SUB]),
                    .p1_snap_pot    (lp_pot[P1_SUB]),
                    .p1_snap_pulse  (lp_snap[P1_SUB]),
                    .p1_j_out_fx    (lp_j_fx[P1_SUB]),
                    .p1_j_out_fy    (lp_j_fy[P1_SUB]),
                    .p1_j_out_fz    (lp_j_fz[P1_SUB]),
                    .p1_j_out_pt    (lp_j_pt[P1_SUB]),
                    .i_shad_x       (cl_shad_x),
                    .i_shad_y       (cl_shad_y),
                    .i_shad_z       (cl_shad_z),
                    .i_shad_m18     (cl_shad_m18),
                    .i_shad_idx     (cl_shad_idx),
                    .i_shad_en      (cl_shad_en),
                    .i_bank_swap    (cl_swap),
                    .sym_en         (cl_sym_en),
                    .sym_diag_en    (cl_sym_diag),
                    .eps_fix        (cl_eps_fix),
                    .eps2_fix       (cl_eps2_fix),
                    .scale_shift    (cl_scale_shift),
                    .j_valid        (cl_valid),
                    .j_first        (cl_first),
                    .j_last         (cl_last),
                    .j_x            (cl_jx),
                    .j_y            (cl_jy),
                    .j_z            (cl_jz),
                    .j_m18          (cl_jm),
                    .j_idx          (cl_jidx)
                );
            end

            // ----------------------------------------------------------
            // Level-1 Cluster-Local 8->1 DSP48E2 Reduction (6 cycles)
            // 28 x DSP48E2/cluster saves 1,344 LUTs & 168 CARRY8/cluster!
            // ----------------------------------------------------------
            wire [63:0] s0_fx [0:3], s0_fy [0:3], s0_fz [0:3], s0_pt [0:3];
            wire [63:0] s1_fx [0:1], s1_fy [0:1], s1_fz [0:1], s1_pt [0:1];
            wire [63:0] s2_fx, s2_fy, s2_fz, s2_pt;

            for (r = 0; r < 4; r = r + 1) begin : gen_r0
                grape_add64_dsp u_fx (.clk(clk), .a(lp_j_fx[2*r]), .b(lp_j_fx[2*r+1]), .sum(s0_fx[r]));
                grape_add64_dsp u_fy (.clk(clk), .a(lp_j_fy[2*r]), .b(lp_j_fy[2*r+1]), .sum(s0_fy[r]));
                grape_add64_dsp u_fz (.clk(clk), .a(lp_j_fz[2*r]), .b(lp_j_fz[2*r+1]), .sum(s0_fz[r]));
                grape_add64_dsp u_pt (.clk(clk), .a(lp_j_pt[2*r]), .b(lp_j_pt[2*r+1]), .sum(s0_pt[r]));
            end

            for (r = 0; r < 2; r = r + 1) begin : gen_r1
                grape_add64_dsp u_fx (.clk(clk), .a(s0_fx[2*r]), .b(s0_fx[2*r+1]), .sum(s1_fx[r]));
                grape_add64_dsp u_fy (.clk(clk), .a(s0_fy[2*r]), .b(s0_fy[2*r+1]), .sum(s1_fy[r]));
                grape_add64_dsp u_fz (.clk(clk), .a(s0_fz[2*r]), .b(s0_fz[2*r+1]), .sum(s1_fz[r]));
                grape_add64_dsp u_pt (.clk(clk), .a(s0_pt[2*r]), .b(s0_pt[2*r+1]), .sum(s1_pt[r]));
            end

            grape_add64_dsp u_r2_fx (.clk(clk), .a(s1_fx[0]), .b(s1_fx[1]), .sum(s2_fx));
            grape_add64_dsp u_r2_fy (.clk(clk), .a(s1_fy[0]), .b(s1_fy[1]), .sum(s2_fy));
            grape_add64_dsp u_r2_fz (.clk(clk), .a(s1_fz[0]), .b(s1_fz[1]), .sum(s2_fz));
            grape_add64_dsp u_r2_pt (.clk(clk), .a(s1_pt[0]), .b(s1_pt[1]), .sum(s2_pt));

            // 6-cycle metadata delay line matching 3 x 2-cycle DSP adder stages
            reg [5:0]         rv_sh;
            reg [JBUF_AW-1:0] ridx_sh [0:5];
            integer m;
            always @(posedge clk) begin
                if (cl_rst_p2[c]) begin
                    rv_sh <= 6'd0;
                end else begin
                    rv_sh <= {rv_sh[4:0], pair_j_valid[0]};
                end
                ridx_sh[0] <= pair_j_idx[0];
                for (m = 1; m < 6; m = m + 1) ridx_sh[m] <= ridx_sh[m-1];
            end

            assign cl_red_fx[c*64 +: 64] = s2_fx;
            assign cl_red_fy[c*64 +: 64] = s2_fy;
            assign cl_red_fz[c*64 +: 64] = s2_fz;
            assign cl_red_pt[c*64 +: 64] = s2_pt;
            assign cl_red_valid[c]       = rv_sh[5];
            assign cl_red_idx[c]         = ridx_sh[5];

            // Cycle 1 readout: Local 8:1 cluster mux
            always @(posedge clk) begin
                cl_rd_fx[c]  <= lp_fx[rd_pipe[2:0]];
                cl_rd_fy[c]  <= lp_fy[rd_pipe[2:0]];
                cl_rd_fz[c]  <= lp_fz[rd_pipe[2:0]];
                cl_rd_pot[c] <= lp_pot[rd_pipe[2:0]];
            end
        end
    endgenerate

    // Cycle 2 readout: Root cluster mux
    always @(posedge clk) begin
        rd_cl_sel_d1 <= rd_pipe[PIPE_AW-1:3];
        if (rd_cl_sel_d1 < NUM_CLUSTERS) begin
            rd_fx  <= cl_rd_fx[rd_cl_sel_d1];
            rd_fy  <= cl_rd_fy[rd_cl_sel_d1];
            rd_fz  <= cl_rd_fz[rd_cl_sel_d1];
            rd_pot <= cl_rd_pot[rd_cl_sel_d1];
        end else begin
            rd_fx  <= 64'd0;
            rd_fy  <= 64'd0;
            rd_fz  <= 64'd0;
            rd_pot <= 64'd0;
        end
    end

    // ------------------------------------------------------------------
    // v4.0 Level-2 Inter-Cluster 4x64-bit DSP48E2 Reduction Tree
    // ------------------------------------------------------------------
    wire               tree_j_valid;
    wire [JBUF_AW-1:0] tree_j_idx;
    wire [63:0]        tree_j_fx, tree_j_fy, tree_j_fz, tree_j_pt;

    grape_j_reduce_tree #(
        .NUM_CLUSTERS (NUM_CLUSTERS),
        .JBUF_AW      (JBUF_AW)
    ) u_j_tree (
        .clk         (clk),
        .rst         (root_rst),
        .cl_j_fx     (cl_red_fx),
        .cl_j_fy     (cl_red_fy),
        .cl_j_fz     (cl_red_fz),
        .cl_j_pt     (cl_red_pt),
        .in_j_valid  (cl_red_valid[0]),
        .in_j_idx    (cl_red_idx[0]),
        .out_j_valid (tree_j_valid),
        .out_j_idx   (tree_j_idx),
        .out_j_fx    (tree_j_fx),
        .out_j_fy    (tree_j_fy),
        .out_j_fz    (tree_j_fz),
        .out_j_pt    (tree_j_pt)
    );

    // ------------------------------------------------------------------
    // v4.0 32x UltraRAM (32K x 256-bit) j-Particle Reaction Accumulator
    // ------------------------------------------------------------------
    grape_j_acc_uram #(
        .DEPTH (1 << JBUF_AW),
        .AW    (JBUF_AW)
    ) u_j_acc_uram (
        .clk       (clk),
        .rst       (root_rst),
        .clr_we    (jacc_clr_we),
        .clr_addr  (jacc_clr_addr),
        .upd_valid (tree_j_valid),
        .upd_addr  (tree_j_idx),
        .upd_fx    (tree_j_fx),
        .upd_fy    (tree_j_fy),
        .upd_fz    (tree_j_fz),
        .upd_pt    (tree_j_pt),
        .rd_en     (jacc_rd_en),
        .rd_addr   (jacc_rd_addr),
        .rd_data   (jacc_rd_data)
    );

endmodule
