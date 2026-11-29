// ==============================================================================
// rtl/grape_config.vh - XCKU5PMini-GRAPE-v4.0 (Patch 3: 64p Default + OREG)
//
// Target part: xcku5p-ffvb676-1-e (216,960 LUTs, 1,824 DSP48E2, 480 BRAM, 64 URAM)
// Architecture (v4.0):
//   - Upper-Triangle (j > i) Symmetric Dual-Accumulation: 2 directed pairs/eval!
//   - 19 x DSP48E2 per pipe (3 R^2 + 2 Cheb + 4 Mass(i,j) + 6 Force(i,j) + 4 i-Acc)
//   - 1 x RAMB18E2 per pipe (2:1 True Dual-Port shared Chebyshev ROMs)
//   - Cluster-Local (8->1 inside gen_cl) + Inter-Cluster 4x64b j-Reduction Tree
//     (6 cycles for 64p / 8 clusters; 7 cycles for 72p / 9 clusters)
//   - Unified 32K Tile on UltraRAM: 16 URAM j_coord (512 KB) + 32 URAM j_acc (1 MB)
//     with URAM288 internal OREG pipeline stage & 2-tap RAW forwarding
//   - 100% backward-compatible with v3.0 full-matrix mode when BAR0 0x54 == 0
//
// Profiles (override via Vivado verilog_define or scripts/create_project.tcl):
//   GRAPE_PROFILE_V4_SAFE : 64p @ 300 MHz -> 38.40 Gpps eff peak (~75% LUT, 67% DSP) [Default]
//   GRAPE_PROFILE_V4_FAST : 64p @ 333 MHz -> 42.67 Gpps eff peak (~75% LUT, 67% DSP)
//   GRAPE_PROFILE_V4_OPT  : 72p @ 300 MHz -> 43.20 Gpps eff peak (~84% LUT, 75% DSP)
// ==============================================================================
`ifndef GRAPE_CONFIG_VH
`define GRAPE_CONFIG_VH

`define GRAPE_VERSION_HEX       32'h0004_0000
`define GRAPE_VMP_WAYS          1
`define GRAPE_VMP_LOG2          1
`define GRAPE_JBUF_DEPTH        32768
`define GRAPE_JBUF_AW           15

`ifdef GRAPE_PROFILE_V4_OPT
    `define GRAPE_NUM_PIPES     72
    `define GRAPE_FREQ_MHZ      300
    `define GRAPE_PROFILE_ID    8'd40
`elsif GRAPE_PROFILE_V4_FAST
    `define GRAPE_NUM_PIPES     64
    `define GRAPE_FREQ_MHZ      333
    `define GRAPE_PROFILE_ID    8'd42
`else
    // Default V4_SAFE: 64 pipes (8 clusters x 8) @ 300 MHz = 38.40 Gpps effective peak
    `define GRAPE_NUM_PIPES     64
    `define GRAPE_FREQ_MHZ      300
    `define GRAPE_PROFILE_ID    8'd41
`endif

`define GRAPE_BATCH_I           (`GRAPE_NUM_PIPES * `GRAPE_VMP_WAYS)

`endif
