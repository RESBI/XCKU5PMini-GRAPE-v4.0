// ==============================================================================
// rtl/grape_j_reduce_tree.v - XCKU5PMini-GRAPE-v4.0 (Patch 4: DSP48E2 Inter-Cluster Tree)
//
// Level-2 Inter-Cluster Pipelined 4x64-bit Reduction Adder Tree using
// grape_add64_dsp (2 cycles/stage, 1 DSP48E2 + 16b CARRY8 per 64-bit node):
//   - For NUM_CLUSTERS <= 8 (64p = 8 clusters): 3 levels = 6 cycles (28 DSP48E2)
//   - For NUM_CLUSTERS >  8 (72p/80p):          4 levels = 8 cycles (60 DSP48E2)
// ==============================================================================
`timescale 1ns / 1ps

module grape_j_reduce_tree #(
    parameter integer NUM_CLUSTERS = 8,
    parameter integer JBUF_AW      = 15
)(
    input  wire                        clk,
    input  wire                        rst,

    // Per-cluster pre-reduced 4x64-bit sums from gen_cl[0..NUM_CLUSTERS-1]
    input  wire [NUM_CLUSTERS*64-1:0]  cl_j_fx,
    input  wire [NUM_CLUSTERS*64-1:0]  cl_j_fy,
    input  wire [NUM_CLUSTERS*64-1:0]  cl_j_fz,
    input  wire [NUM_CLUSTERS*64-1:0]  cl_j_pt,
    input  wire                        in_j_valid,
    input  wire [JBUF_AW-1:0]          in_j_idx,

    // Single reduced 4x64-bit increment for broadcast particle j
    output reg                         out_j_valid,
    output reg  [JBUF_AW-1:0]          out_j_idx,
    output wire [63:0]                 out_j_fx,
    output wire [63:0]                 out_j_fy,
    output wire [63:0]                 out_j_fz,
    output wire [63:0]                 out_j_pt
);

    generate
        if (NUM_CLUSTERS <= 8) begin : gen_8cl
            // 3 DSP-adder levels = 6 cycles latency: 8 -> 4 -> 2 -> 1
            wire [63:0] pad_fx [0:7], pad_fy [0:7], pad_fz [0:7], pad_pt [0:7];
            wire [63:0] g0_fx  [0:3], g0_fy  [0:3], g0_fz  [0:3], g0_pt  [0:3];
            wire [63:0] g1_fx  [0:1], g1_fy  [0:1], g1_fz  [0:1], g1_pt  [0:1];

            genvar c, i;
            for (c = 0; c < 8; c = c + 1) begin : gen_pad8
                if (c < NUM_CLUSTERS) begin : gen_act
                    assign pad_fx[c] = cl_j_fx[c*64 +: 64];
                    assign pad_fy[c] = cl_j_fy[c*64 +: 64];
                    assign pad_fz[c] = cl_j_fz[c*64 +: 64];
                    assign pad_pt[c] = cl_j_pt[c*64 +: 64];
                end else begin : gen_zero
                    assign pad_fx[c] = 64'd0;
                    assign pad_fy[c] = 64'd0;
                    assign pad_fz[c] = 64'd0;
                    assign pad_pt[c] = 64'd0;
                end
            end

            // Level 0: 8 -> 4 (2 cycles)
            for (i = 0; i < 4; i = i + 1) begin : gen_l0
                grape_add64_dsp u_fx (.clk(clk), .a(pad_fx[2*i]), .b(pad_fx[2*i+1]), .sum(g0_fx[i]));
                grape_add64_dsp u_fy (.clk(clk), .a(pad_fy[2*i]), .b(pad_fy[2*i+1]), .sum(g0_fy[i]));
                grape_add64_dsp u_fz (.clk(clk), .a(pad_fz[2*i]), .b(pad_fz[2*i+1]), .sum(g0_fz[i]));
                grape_add64_dsp u_pt (.clk(clk), .a(pad_pt[2*i]), .b(pad_pt[2*i+1]), .sum(g0_pt[i]));
            end

            // Level 1: 4 -> 2 (2 cycles)
            for (i = 0; i < 2; i = i + 1) begin : gen_l1
                grape_add64_dsp u_fx (.clk(clk), .a(g0_fx[2*i]), .b(g0_fx[2*i+1]), .sum(g1_fx[i]));
                grape_add64_dsp u_fy (.clk(clk), .a(g0_fy[2*i]), .b(g0_fy[2*i+1]), .sum(g1_fy[i]));
                grape_add64_dsp u_fz (.clk(clk), .a(g0_fz[2*i]), .b(g0_fz[2*i+1]), .sum(g1_fz[i]));
                grape_add64_dsp u_pt (.clk(clk), .a(g0_pt[2*i]), .b(g0_pt[2*i+1]), .sum(g1_pt[i]));
            end

            // Level 2: 2 -> 1 (2 cycles)
            grape_add64_dsp u_out_fx (.clk(clk), .a(g1_fx[0]), .b(g1_fx[1]), .sum(out_j_fx));
            grape_add64_dsp u_out_fy (.clk(clk), .a(g1_fy[0]), .b(g1_fy[1]), .sum(out_j_fy));
            grape_add64_dsp u_out_fz (.clk(clk), .a(g1_fz[0]), .b(g1_fz[1]), .sum(out_j_fz));
            grape_add64_dsp u_out_pt (.clk(clk), .a(g1_pt[0]), .b(g1_pt[1]), .sum(out_j_pt));

            // 6-cycle metadata delay line
            reg [4:0]         v_sh;
            reg [JBUF_AW-1:0] idx_sh [0:4];
            integer m;
            always @(posedge clk) begin
                if (rst) begin
                    v_sh        <= 5'd0;
                    out_j_valid <= 1'b0;
                end else begin
                    v_sh        <= {v_sh[3:0], in_j_valid};
                    out_j_valid <= v_sh[4];
                end
                idx_sh[0] <= in_j_idx;
                for (m = 1; m < 5; m = m + 1) idx_sh[m] <= idx_sh[m-1];
                out_j_idx <= idx_sh[4];
            end
        end else begin : gen_16cl
            // 4 DSP-adder levels = 8 cycles latency: 16 -> 8 -> 4 -> 2 -> 1
            wire [63:0] pad_fx [0:15], pad_fy [0:15], pad_fz [0:15], pad_pt [0:15];
            wire [63:0] g0_fx  [0:7],  g0_fy  [0:7],  g0_fz  [0:7],  g0_pt  [0:7];
            wire [63:0] g1_fx  [0:3],  g1_fy  [0:3],  g1_fz  [0:3],  g1_pt  [0:3];
            wire [63:0] g2_fx  [0:1],  g2_fy  [0:1],  g2_fz  [0:1],  g2_pt  [0:1];

            genvar c, i;
            for (c = 0; c < 16; c = c + 1) begin : gen_pad16
                if (c < NUM_CLUSTERS) begin : gen_act
                    assign pad_fx[c] = cl_j_fx[c*64 +: 64];
                    assign pad_fy[c] = cl_j_fy[c*64 +: 64];
                    assign pad_fz[c] = cl_j_fz[c*64 +: 64];
                    assign pad_pt[c] = cl_j_pt[c*64 +: 64];
                end else begin : gen_zero
                    assign pad_fx[c] = 64'd0;
                    assign pad_fy[c] = 64'd0;
                    assign pad_fz[c] = 64'd0;
                    assign pad_pt[c] = 64'd0;
                end
            end

            for (i = 0; i < 8; i = i + 1) begin : gen_l0
                grape_add64_dsp u_fx (.clk(clk), .a(pad_fx[2*i]), .b(pad_fx[2*i+1]), .sum(g0_fx[i]));
                grape_add64_dsp u_fy (.clk(clk), .a(pad_fy[2*i]), .b(pad_fy[2*i+1]), .sum(g0_fy[i]));
                grape_add64_dsp u_fz (.clk(clk), .a(pad_fz[2*i]), .b(pad_fz[2*i+1]), .sum(g0_fz[i]));
                grape_add64_dsp u_pt (.clk(clk), .a(pad_pt[2*i]), .b(pad_pt[2*i+1]), .sum(g0_pt[i]));
            end

            for (i = 0; i < 4; i = i + 1) begin : gen_l1
                grape_add64_dsp u_fx (.clk(clk), .a(g0_fx[2*i]), .b(g0_fx[2*i+1]), .sum(g1_fx[i]));
                grape_add64_dsp u_fy (.clk(clk), .a(g0_fy[2*i]), .b(g0_fy[2*i+1]), .sum(g1_fy[i]));
                grape_add64_dsp u_fz (.clk(clk), .a(g0_fz[2*i]), .b(g0_fz[2*i+1]), .sum(g1_fz[i]));
                grape_add64_dsp u_pt (.clk(clk), .a(g0_pt[2*i]), .b(g0_pt[2*i+1]), .sum(g1_pt[i]));
            end

            for (i = 0; i < 2; i = i + 1) begin : gen_l2
                grape_add64_dsp u_fx (.clk(clk), .a(g1_fx[2*i]), .b(g1_fx[2*i+1]), .sum(g2_fx[i]));
                grape_add64_dsp u_fy (.clk(clk), .a(g1_fy[2*i]), .b(g1_fy[2*i+1]), .sum(g2_fy[i]));
                grape_add64_dsp u_fz (.clk(clk), .a(g1_fz[2*i]), .b(g1_fz[2*i+1]), .sum(g2_fz[i]));
                grape_add64_dsp u_pt (.clk(clk), .a(g1_pt[2*i]), .b(g1_pt[2*i+1]), .sum(g2_pt[i]));
            end

            grape_add64_dsp u_out_fx (.clk(clk), .a(g2_fx[0]), .b(g2_fx[1]), .sum(out_j_fx));
            grape_add64_dsp u_out_fy (.clk(clk), .a(g2_fy[0]), .b(g2_fy[1]), .sum(out_j_fy));
            grape_add64_dsp u_out_fz (.clk(clk), .a(g2_fz[0]), .b(g2_fz[1]), .sum(out_j_fz));
            grape_add64_dsp u_out_pt (.clk(clk), .a(g2_pt[0]), .b(g2_pt[1]), .sum(out_j_pt));

            // 8-cycle metadata delay line
            reg [6:0]         v_sh;
            reg [JBUF_AW-1:0] idx_sh [0:6];
            integer m;
            always @(posedge clk) begin
                if (rst) begin
                    v_sh        <= 7'd0;
                    out_j_valid <= 1'b0;
                end else begin
                    v_sh        <= {v_sh[5:0], in_j_valid};
                    out_j_valid <= v_sh[6];
                end
                idx_sh[0] <= in_j_idx;
                for (m = 1; m < 7; m = m + 1) idx_sh[m] <= idx_sh[m-1];
                out_j_idx <= idx_sh[6];
            end
        end
    endgenerate

endmodule
