// ==============================================================================
// rtl/grape_top.v - XCKU5PMini-GRAPE-v3.0 (Zero-Bubble Continuous-Stream)
//
// Top-level compute subsystem for XCKU5P Mini PCIe Collisionless GRAPE v3.0.
// 100% pin-for-pin and BAR0 CSR compatible with bd/grape_bd.tcl, GrapeHost.cs,
// and GrapeSim.cs (VERSION = 0x0003_0000, VMP_WAYS = 1, NUM_PIPES = 104/112/120).
//
// Key v3.0 Controller Upgrades:
//   - Zero-bubble continuous j-stream (1 new j-particle/cycle, 3-cycle URAM prefetch)
//   - Concurrent background LOAD_I(k+1) into i_shadow FFs while batch k computes
//   - Concurrent background WRITE_OUT(k-1) from out_snap_* FFs at 2 cycles/particle
//     (1 beat/cycle pipelined readout, zero 4-cycle per-particle stall!)
//   - Self-timed snapshot trigger (arr_snap_done from pipe[0]), zero inter-batch drain
//   - Fixes v2.0 LINT-01 duplicate NBA on r_eps2_fix inside reset
// ==============================================================================
`timescale 1ns / 1ps
`include "grape_config.vh"

module grape_top #(
    parameter NUM_PIPES  = `GRAPE_NUM_PIPES,
    parameter VMP_WAYS   = `GRAPE_VMP_WAYS,
    parameter VMP_LOG2   = `GRAPE_VMP_LOG2,
    parameter FREQ_MHZ   = `GRAPE_FREQ_MHZ,
    parameter PROFILE_ID = `GRAPE_PROFILE_ID,
    parameter JBUF_DEPTH = `GRAPE_JBUF_DEPTH,
    parameter JBUF_AW    = `GRAPE_JBUF_AW
) (
    input  wire         clk,            // Compute clock (300 / 333 MHz)
    input  wire         rstn,           // Sync reset in compute domain
    input  wire         irq_clk,        // XDMA axi_aclk (125 MHz)
    input  wire         irq_rstn,       // XDMA axi_aresetn

    // Status & LED
    input  wire         pcie_lnk_up,
    input  wire         ddr_calib_done,
    output wire         led,

    // XDMA User IRQ (125 MHz domain)
    output reg  [0:0]   usr_irq_req,
    input  wire [0:0]   usr_irq_ack,

    // AXI4-Lite Slave (BAR0 CSR registers, 12-bit address)
    input  wire [11:0]  s_axi_awaddr,
    input  wire         s_axi_awvalid,
    output wire         s_axi_awready,
    input  wire [31:0]  s_axi_wdata,
    input  wire [3:0]   s_axi_wstrb,
    input  wire         s_axi_wvalid,
    output wire         s_axi_wready,
    output reg  [1:0]   s_axi_bresp,
    output reg          s_axi_bvalid,
    input  wire         s_axi_bready,
    input  wire [11:0]  s_axi_araddr,
    input  wire         s_axi_arvalid,
    output wire         s_axi_arready,
    output reg  [31:0]  s_axi_rdata,
    output reg  [1:0]   s_axi_rresp,
    output reg          s_axi_rvalid,
    input  wire         s_axi_rready,

    // AXI4 128-bit Master (DDR4 particle read + force/pot write)
    output wire [31:0]  m_axi_araddr,
    output wire [7:0]   m_axi_arlen,
    output wire [2:0]   m_axi_arsize,
    output wire [1:0]   m_axi_arburst,
    output wire [3:0]   m_axi_arcache,
    output wire [2:0]   m_axi_arprot,
    output wire         m_axi_arvalid,
    input  wire         m_axi_arready,
    input  wire [127:0] m_axi_rdata,
    input  wire [1:0]   m_axi_rresp,
    input  wire         m_axi_rlast,
    input  wire         m_axi_rvalid,
    output wire         m_axi_rready,

    output wire [31:0]  m_axi_awaddr,
    output wire [7:0]   m_axi_awlen,
    output wire [2:0]   m_axi_awsize,
    output wire [1:0]   m_axi_awburst,
    output wire [3:0]   m_axi_awcache,
    output wire [2:0]   m_axi_awprot,
    output wire         m_axi_awvalid,
    input  wire         m_axi_awready,
    output wire [127:0] m_axi_wdata,
    output wire [15:0]  m_axi_wstrb,
    output wire         m_axi_wlast,
    output wire         m_axi_wvalid,
    input  wire         m_axi_wready,
    input  wire [1:0]   m_axi_bresp,
    input  wire         m_axi_bvalid,
    output wire         m_axi_bready
);

    localparam BATCH_I = NUM_PIPES;
    localparam PIPE_AW = 7;

    // ------------------------------------------------------------------
    // 2-FF Scalar CDC Synchronizers (match constrs/grape.xdc false paths)
    // ------------------------------------------------------------------
    (* ASYNC_REG = "TRUE" *) reg calib_s0, calib_s1;
    (* ASYNC_REG = "TRUE" *) reg lnk_s0,   lnk_s1;
    (* ASYNC_REG = "TRUE" *) reg irq_ack_s0, irq_ack_s1;

    always @(posedge clk) begin
        if (!rstn) begin
            calib_s0   <= 1'b0; calib_s1   <= 1'b0;
            lnk_s0     <= 1'b0; lnk_s1     <= 1'b0;
            irq_ack_s0 <= 1'b0; irq_ack_s1 <= 1'b0;
        end else begin
            calib_s0   <= ddr_calib_done; calib_s1   <= calib_s0;
            lnk_s0     <= pcie_lnk_up;    lnk_s1     <= lnk_s0;
            irq_ack_s0 <= usr_irq_ack[0]; irq_ack_s1 <= irq_ack_s0;
        end
    end

    // ------------------------------------------------------------------
    // CSR Registers (BAR0, 100% compatible with GrapeHost.cs / GrapeSim.cs)
    // ------------------------------------------------------------------
    localparam [31:0] REG_ID_VAL  = 32'h47525035; // "GRP5"
    localparam [31:0] REG_VER_VAL = `GRAPE_VERSION_HEX; // v3.0 (0x00030000)

    reg [31:0] r_scratch;
    reg        r_led_xor;
    reg        r_irq_en;
    reg        r_irq_req;
    reg [31:0] r_irq_count;
    reg [31:0] r_uptime_ms;
    reg [19:0] r_ms_cnt;

    reg [31:0] r_n_i;
    reg [31:0] r_n_j;
    reg [31:0] r_ddr_i_base;
    reg [31:0] r_ddr_j_base;
    reg [31:0] r_ddr_out_base;
    reg [31:0] r_eps_fix;
    (* use_dsp = "yes" *) reg [63:0] r_eps2_p1;
    reg [63:0] r_eps2_fix;
    reg        r_done_d1;
    reg [5:0]  r_scale_shift;
    reg        r_sym_en;
    reg        r_sym_diag;
    reg [31:0] r_ddr_jout_base;

    reg        r_busy;
    reg        r_done;
    reg [7:0]  r_err_code;
    reg [63:0] r_cycles;

    assign led = (lnk_s1 & calib_s1) ^ r_led_xor;

    (* ASYNC_REG = "TRUE" *) reg irq_req_125_s0, irq_req_125_s1;
    always @(posedge irq_clk) begin
        if (!irq_rstn) begin
            irq_req_125_s0 <= 1'b0;
            irq_req_125_s1 <= 1'b0;
            usr_irq_req    <= 1'b0;
        end else begin
            irq_req_125_s0 <= r_irq_req;
            irq_req_125_s1 <= irq_req_125_s0;
            usr_irq_req    <= irq_req_125_s1;
        end
    end

    localparam [19:0] CYCLES_PER_MS = FREQ_MHZ * 1000 - 1;
    always @(posedge clk) begin
        if (!rstn) begin
            r_ms_cnt    <= 20'd0;
            r_uptime_ms <= 32'd0;
        end else if (r_ms_cnt == CYCLES_PER_MS) begin
            r_ms_cnt    <= 20'd0;
            r_uptime_ms <= r_uptime_ms + 32'd1;
        end else begin
            r_ms_cnt <= r_ms_cnt + 20'd1;
        end
    end

    // ------------------------------------------------------------------
    // AXI4-Lite Slave (separate-beat AW / W capture)
    // ------------------------------------------------------------------
    reg        aw_captured, w_captured;
    reg [11:0] aw_addr_lat;
    reg [31:0] w_data_lat;

    assign s_axi_awready = !aw_captured && !s_axi_bvalid;
    assign s_axi_wready  = !w_captured  && !s_axi_bvalid;
    assign s_axi_arready = !s_axi_rvalid;

    reg cmd_start_pulse;
    reg cmd_abort_pulse;
    reg cmd_irq_trig;

    reg r_param_bad_s1, r_param_bad;
    always @(posedge clk) begin
        if (!rstn) begin
            r_param_bad_s1 <= 1'b1;
            r_param_bad    <= 1'b1;
        end else begin
            r_param_bad_s1 <= (r_n_i == 32'd0) || (r_n_j == 32'd0) ||
                              (r_n_j > JBUF_DEPTH) ||
                              (r_ddr_i_base[3:0] != 4'd0) ||
                              (r_ddr_j_base[3:0] != 4'd0) ||
                              (r_ddr_out_base[4:0] != 5'd0) ||
                              (r_ddr_i_base[31:30] != 2'd0) ||
                              (r_ddr_j_base[31:30] != 2'd0) ||
                              (r_ddr_out_base[31:30] != 2'd0) ||
                              (r_sym_en && ((r_ddr_jout_base[4:0] != 5'd0) ||
                                            (r_ddr_jout_base[31:30] != 2'd0))) ||
                              (r_sym_diag && ((r_n_i > JBUF_DEPTH) || (r_n_i != r_n_j)));
            r_param_bad    <= r_param_bad_s1;
        end
    end

    // ------------------------------------------------------------------
    // On-chip UltraRAM j-particle cache (65536 x 128-bit = 1 MB, 32 URAM288)
    // 3-stage pipelined read for 300-333 MHz closure (OREG_B + cascade)
    // ------------------------------------------------------------------
    (* ram_style = "ultra", cascade_height = 4 *) reg [127:0] jbuf_mem [0:JBUF_DEPTH-1];
    reg [JBUF_AW-1:0] jbuf_wr_addr;
    reg               jbuf_wr_en;
    reg [127:0]       jbuf_wr_data;
    reg [JBUF_AW-1:0] jbuf_rd_addr;
    reg [127:0]       jbuf_rd_s1, jbuf_rd_s2, jbuf_rd_data;

    always @(posedge clk) begin
        if (jbuf_wr_en)
            jbuf_mem[jbuf_wr_addr] <= jbuf_wr_data;
        jbuf_rd_s1   <= jbuf_mem[jbuf_rd_addr];
        jbuf_rd_s2   <= jbuf_rd_s1;
        jbuf_rd_data <= jbuf_rd_s2;
    end

    // ------------------------------------------------------------------
    // AXI4 128-bit 64-Beat (1 KB, 4 KB-safe) Full-Duplex DMA Engine
    // ------------------------------------------------------------------
    reg         dma_rd_start;
    reg [31:0]  dma_rd_addr;
    reg [23:0]  dma_rd_beats;
    wire        dma_rd_busy, dma_rd_done, dma_rd_err;
    wire        dma_rd_valid;
    reg         dma_rd_ready;
    wire [127:0] dma_rd_data;

    reg         dma_wr_start;
    reg [31:0]  dma_wr_addr;
    reg [23:0]  dma_wr_beats;
    wire        dma_wr_busy, dma_wr_done, dma_wr_err;
    wire [23:0] dma_wr_committed;
    wire [15:0] dma_wr_checksum;
    reg         dma_wr_valid;
    wire        dma_wr_ready;
    reg [127:0] dma_wr_data;
    reg         fsm_abort;

    grape_axi_dma #(
        .MAX_BURST_BEATS (9'd64)
    ) u_dma (
        .clk                (clk),
        .rstn               (rstn),
        .rd_start           (dma_rd_start),
        .rd_base_addr       (dma_rd_addr),
        .rd_total_beats     (dma_rd_beats),
        .abort_req          (fsm_abort),
        .rd_busy            (dma_rd_busy),
        .rd_done            (dma_rd_done),
        .rd_err             (dma_rd_err),
        .rd_data_valid      (dma_rd_valid),
        .rd_data_ready      (dma_rd_ready),
        .rd_data            (dma_rd_data),
        .wr_start           (dma_wr_start),
        .wr_base_addr       (dma_wr_addr),
        .wr_total_beats     (dma_wr_beats),
        .wr_busy            (dma_wr_busy),
        .wr_done            (dma_wr_done),
        .wr_err             (dma_wr_err),
        .wr_beats_committed (dma_wr_committed),
        .wr_checksum        (dma_wr_checksum),
        .wr_data_valid      (dma_wr_valid),
        .wr_data_ready      (dma_wr_ready),
        .wr_data            (dma_wr_data),
        .m_axi_araddr       (m_axi_araddr),
        .m_axi_arlen        (m_axi_arlen),
        .m_axi_arsize       (m_axi_arsize),
        .m_axi_arburst      (m_axi_arburst),
        .m_axi_arcache      (m_axi_arcache),
        .m_axi_arprot       (m_axi_arprot),
        .m_axi_arvalid      (m_axi_arvalid),
        .m_axi_arready      (m_axi_arready),
        .m_axi_rdata        (m_axi_rdata),
        .m_axi_rresp        (m_axi_rresp),
        .m_axi_rlast        (m_axi_rlast),
        .m_axi_rvalid       (m_axi_rvalid),
        .m_axi_rready       (m_axi_rready),
        .m_axi_awaddr       (m_axi_awaddr),
        .m_axi_awlen        (m_axi_awlen),
        .m_axi_awsize       (m_axi_awsize),
        .m_axi_awburst      (m_axi_awburst),
        .m_axi_awcache      (m_axi_awcache),
        .m_axi_awprot       (m_axi_awprot),
        .m_axi_awvalid      (m_axi_awvalid),
        .m_axi_awready      (m_axi_awready),
        .m_axi_wdata        (m_axi_wdata),
        .m_axi_wstrb        (m_axi_wstrb),
        .m_axi_wlast        (m_axi_wlast),
        .m_axi_wvalid       (m_axi_wvalid),
        .m_axi_wready       (m_axi_wready),
        .m_axi_bresp        (m_axi_bresp),
        .m_axi_bvalid       (m_axi_bvalid),
        .m_axi_bready       (m_axi_bready)
    );

    // ------------------------------------------------------------------
    // v3.0 Zero-Bubble Clustered Pipeline Array (NUM_PIPES x 1-VMP)
    // ------------------------------------------------------------------
    reg                arr_i_shad_we;
    reg [PIPE_AW-1:0]  arr_i_shad_pipe;
    reg [31:0]         arr_i_shad_x, arr_i_shad_y, arr_i_shad_z;
    reg [17:0]         arr_i_shad_m18;
    reg [JBUF_AW-1:0]  arr_i_shad_idx;
    reg                arr_i_shad_en;
    reg                arr_i_bank_swap;
    wire [PIPE_AW-1:0] arr_rd_pipe;
    wire [63:0]        arr_rd_fx, arr_rd_fy, arr_rd_fz, arr_rd_pot;
    wire               arr_snap_done;
    reg                arr_j_valid, arr_j_first, arr_j_last;
    reg [31:0]         arr_jx, arr_jy, arr_jz;
    reg [17:0]         arr_jm;
    reg [JBUF_AW-1:0]  arr_j_idx;
    reg                jacc_rd_en;
    wire [JBUF_AW-1:0] jacc_rd_addr;
    wire [255:0]       jacc_rd_data;

    grape_pipe_array #(
        .NUM_PIPES (NUM_PIPES),
        .PIPE_AW   (PIPE_AW),
        .JBUF_AW   (JBUF_AW)
    ) u_array (
        .clk             (clk),
        .rstn            (rstn),
        .i_shad_we       (arr_i_shad_we),
        .i_shad_pipe     (arr_i_shad_pipe),
        .i_shad_x        (arr_i_shad_x),
        .i_shad_y        (arr_i_shad_y),
        .i_shad_z        (arr_i_shad_z),
        .i_shad_m18      (arr_i_shad_m18),
        .i_shad_idx      (arr_i_shad_idx),
        .i_shad_en       (arr_i_shad_en),
        .i_bank_swap     (arr_i_bank_swap),
        .sym_en          (r_sym_en),
        .sym_diag_en     (r_sym_diag),
        .rd_pipe         (arr_rd_pipe),
        .rd_fx           (arr_rd_fx),
        .rd_fy           (arr_rd_fy),
        .rd_fz           (arr_rd_fz),
        .rd_pot          (arr_rd_pot),
        .snap_done_pulse (arr_snap_done),
        .jacc_clr_we     (jbuf_wr_en && r_sym_en),
        .jacc_clr_addr   (jbuf_wr_addr),
        .jacc_rd_en      (jacc_rd_en),
        .jacc_rd_addr    (jacc_rd_addr),
        .jacc_rd_data    (jacc_rd_data),
        .eps_fix         (r_eps_fix),
        .eps2_fix        (r_eps2_fix),
        .scale_shift     (r_scale_shift),
        .j_valid         (arr_j_valid),
        .j_first         (arr_j_first),
        .j_last          (arr_j_last),
        .j_x             (arr_jx),
        .j_y             (arr_jy),
        .j_z             (arr_jz),
        .j_m18           (arr_jm),
        .j_idx           (arr_j_idx)
    );

    // ------------------------------------------------------------------
    // AXI-Lite CSR Read/Write Logic (LINT-01 duplicate r_eps2_fix fixed)
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rstn) begin
            aw_captured     <= 1'b0;
            w_captured      <= 1'b0;
            aw_addr_lat     <= 12'd0;
            w_data_lat      <= 32'd0;
            s_axi_bvalid    <= 1'b0;
            s_axi_bresp     <= 2'b00;
            s_axi_rvalid    <= 1'b0;
            s_axi_rdata     <= 32'd0;
            s_axi_rresp     <= 2'b00;
            r_scratch       <= 32'd0;
            r_led_xor       <= 1'b0;
            r_irq_en        <= 1'b0;
            r_irq_req       <= 1'b0;
            r_irq_count     <= 32'd0;
            r_n_i           <= 32'd0;
            r_n_j           <= 32'd0;
            r_ddr_i_base    <= 32'd0;
            r_ddr_j_base    <= 32'd0;
            r_ddr_out_base  <= 32'd0;
            r_eps_fix       <= 32'd0;
            r_eps2_fix      <= 64'd0;
            r_scale_shift   <= 6'd0;
            r_sym_en        <= 1'b0;
            r_sym_diag      <= 1'b0;
            r_ddr_jout_base <= 32'd0;
            r_eps2_p1       <= 64'd0;
            r_done_d1       <= 1'b0;
            cmd_start_pulse <= 1'b0;
            cmd_abort_pulse <= 1'b0;
            cmd_irq_trig    <= 1'b0;
        end else begin
            cmd_start_pulse <= 1'b0;
            cmd_abort_pulse <= 1'b0;
            cmd_irq_trig    <= 1'b0;
            r_eps2_p1       <= r_eps_fix * r_eps_fix;
            r_eps2_fix      <= r_eps2_p1;
            r_done_d1       <= r_done;

            if (s_axi_bvalid && s_axi_bready)
                s_axi_bvalid <= 1'b0;

            if (s_axi_awvalid && s_axi_awready) begin
                aw_captured <= 1'b1;
                aw_addr_lat <= s_axi_awaddr;
            end
            if (s_axi_wvalid && s_axi_wready) begin
                w_captured <= 1'b1;
                w_data_lat <= s_axi_wdata;
            end

            if ((aw_captured || (s_axi_awvalid && s_axi_awready)) &&
                (w_captured  || (s_axi_wvalid  && s_axi_wready))  &&
                !s_axi_bvalid) begin
                aw_captured  <= 1'b0;
                w_captured   <= 1'b0;
                s_axi_bvalid <= 1'b1;
                s_axi_bresp  <= 2'b00;
                case (aw_captured ? aw_addr_lat[7:2] : s_axi_awaddr[7:2])
                    6'h02: r_scratch      <= (w_captured ? w_data_lat : s_axi_wdata);
                    6'h04: r_led_xor      <= (w_captured ? w_data_lat[0] : s_axi_wdata[0]);
                    6'h05: begin
                        cmd_irq_trig <= (w_captured ? w_data_lat[0] : s_axi_wdata[0]);
                        r_irq_en     <= (w_captured ? w_data_lat[1] : s_axi_wdata[1]);
                    end
                    6'h08: begin
                        cmd_start_pulse <= (w_captured ? w_data_lat[0] : s_axi_wdata[0]);
                        cmd_abort_pulse <= (w_captured ? w_data_lat[1] : s_axi_wdata[1]);
                    end
                    6'h09: r_n_i          <= (w_captured ? w_data_lat : s_axi_wdata);
                    6'h0A: r_n_j          <= (w_captured ? w_data_lat : s_axi_wdata);
                    6'h0B: r_ddr_i_base   <= (w_captured ? w_data_lat : s_axi_wdata);
                    6'h0C: r_ddr_j_base   <= (w_captured ? w_data_lat : s_axi_wdata);
                    6'h0D: r_ddr_out_base <= (w_captured ? w_data_lat : s_axi_wdata);
                    6'h0E: r_eps_fix      <= (w_captured ? w_data_lat : s_axi_wdata);
                    6'h0F: r_scale_shift  <= (w_captured ? w_data_lat[5:0] : s_axi_wdata[5:0]);
                    6'h15: begin
                        r_sym_en   <= (w_captured ? w_data_lat[0] : s_axi_wdata[0]);
                        r_sym_diag <= (w_captured ? w_data_lat[1] : s_axi_wdata[1]);
                    end
                    6'h16: r_ddr_jout_base <= (w_captured ? w_data_lat : s_axi_wdata);
                    default: ;
                endcase
            end

            if (cmd_irq_trig || (r_irq_en && r_done && !r_done_d1))
                r_irq_req <= 1'b1;
            if (r_irq_req && irq_ack_s1) begin
                r_irq_req   <= 1'b0;
                r_irq_count <= r_irq_count + 32'd1;
            end

            if (s_axi_rvalid && s_axi_rready)
                s_axi_rvalid <= 1'b0;
            if (s_axi_arvalid && s_axi_arready) begin
                s_axi_rvalid <= 1'b1;
                s_axi_rresp  <= 2'b00;
                case (s_axi_araddr[7:2])
                    6'h00: s_axi_rdata <= REG_ID_VAL;
                    6'h01: s_axi_rdata <= REG_VER_VAL;
                    6'h02: s_axi_rdata <= r_scratch;
                    6'h03: s_axi_rdata <= {16'd0, r_err_code, 2'd0,
                                           (dma_rd_err | dma_wr_err), dma_wr_busy,
                                           calib_s1, lnk_s1, r_busy, r_done};
                    6'h04: s_axi_rdata <= {31'd0, r_led_xor};
                    6'h05: s_axi_rdata <= {30'd0, r_irq_en, r_irq_req};
                    6'h06: s_axi_rdata <= r_uptime_ms;
                    6'h07: s_axi_rdata <= r_irq_count;
                    6'h09: s_axi_rdata <= r_n_i;
                    6'h0A: s_axi_rdata <= r_n_j;
                    6'h0B: s_axi_rdata <= r_ddr_i_base;
                    6'h0C: s_axi_rdata <= r_ddr_j_base;
                    6'h0D: s_axi_rdata <= r_ddr_out_base;
                    6'h0E: s_axi_rdata <= r_eps_fix;
                    6'h0F: s_axi_rdata <= {26'd0, r_scale_shift};
                    6'h10: s_axi_rdata <= {8'd0, dma_wr_committed};
                    6'h11: s_axi_rdata <= {16'd0, dma_wr_checksum};
                    6'h12: s_axi_rdata <= r_cycles[31:0];
                    6'h13: s_axi_rdata <= r_cycles[63:32];
                    6'h14: s_axi_rdata <= {PROFILE_ID[7:0], FREQ_MHZ[7:0],
                                           VMP_WAYS[7:0], NUM_PIPES[7:0]};
                    6'h15: s_axi_rdata <= {30'd0, r_sym_diag, r_sym_en};
                    6'h16: s_axi_rdata <= r_ddr_jout_base;
                    default: s_axi_rdata <= 32'd0;
                endcase
            end
        end
    end

    // ------------------------------------------------------------------
    // v3.0 Zero-Bubble Continuous-Stream Controller + Background DMA Engines
    // ------------------------------------------------------------------
    localparam ST_IDLE       = 4'd0,
               ST_LOAD_J     = 4'd1,
               ST_LOAD_I0    = 4'd2,
               ST_PRIME_J    = 4'd3,
               ST_STREAM_RUN = 4'd4,
               ST_WAIT_NEXT  = 4'd5,
               ST_FINAL_WB   = 4'd6,
               ST_ABORT_WT   = 4'd7,
               ST_DRAIN_JACC = 4'd8,
               ST_WB_JACC    = 4'd9,
               ST_PAD_I0     = 4'd10;

    reg [3:0]  st;
    reg [JBUF_AW-1:0] cur_j_start;
    reg [4:0]  jacc_drain_cnt;
    reg        preload_pad_busy;
    reg [15:0] jwb_idx;
    reg        jwb_half;
    reg        jwb_more;
    reg [1:0]  jwb_prime;
    reg [127:0] jwb_hi_hold;
    wire jwb_beat0_fire = (st == ST_WB_JACC) && (jwb_prime == 2'd0) && !jwb_half &&
                          (!dma_wr_valid || dma_wr_ready) && jwb_more;
    assign jacc_rd_addr = (jwb_beat0_fire || jwb_half)
                          ? (jwb_idx[JBUF_AW-1:0] + {{(JBUF_AW-1){1'b0}}, 1'b1})
                          : jwb_idx[JBUF_AW-1:0];
    reg [31:0] i_offset;         // start index of currently computing batch
    reg [15:0] cur_batch_n;      // particle count of currently computing batch
    reg [31:0] next_i_offset;    // start index of preloaded shadow batch
    reg [15:0] next_batch_n_reg;
    // Patch 4 Timing Fix-01: Pre-registered lookahead for batch k+2 (breaks 8-level -0.301 ns path!)
    reg [31:0] next2_i_offset;
    reg [31:0] next2_dma_addr;
    reg [15:0] next2_batch_n;
    reg        next2_has; // particle count of preloaded shadow batch
    reg        has_next_batch;
    reg        preload_busy;
    reg        preload_done;
    reg [15:0] load_idx;

    reg [JBUF_AW-1:0] j_issue_idx;
    reg [JBUF_AW-1:0] j_pref_idx;
    reg [2:0]         prime_cnt;

    // Background shadow writeback sub-FSM (2 cycles/particle, 100% overlapped!)
    reg        snap_in_flight;
    reg [127:0] wb_hi_hold;
    reg         wb_queued;
    reg [31:0]  wb_q_offset;
    reg [15:0]  wb_q_cnt;
    reg         wb_q_final;

    // Combinational 2-cycle-ahead array readout address (exact 2 cyc/particle, 100% stall-safe)
    wire wb_beat0_fire = wb_active && (out_prime == 2'd0) && !out_half &&
                         (!dma_wr_valid || dma_wr_ready) && (out_idx < wb_out_cnt);
    assign arr_rd_pipe = (wb_beat0_fire || out_half)
                         ? (out_idx[PIPE_AW-1:0] + {{(PIPE_AW-1){1'b0}}, 1'b1})
                         : out_idx[PIPE_AW-1:0];
    reg        wb_active;
    reg [31:0] wb_out_offset;
    reg [15:0] wb_out_cnt;
    reg [31:0] snap_pend_offset;
    reg [15:0] snap_pend_cnt;
    reg [15:0] out_idx;
    reg        out_half;
    reg [1:0]  out_prime;        // 2-cycle initial prime for 2-stage array mux
    reg        final_batch_sent;
    reg        final_snap_seen;

    wire [31:0] rem_i_after_cur = r_n_i - (i_offset + {16'd0, cur_batch_n});
    wire [15:0] calc_next_n     = (rem_i_after_cur > BATCH_I) ? BATCH_I[15:0] : rem_i_after_cur[15:0];
    wire [15:0] batch0_n        = (r_n_i > BATCH_I) ? BATCH_I[15:0] : r_n_i[15:0];

    // 3-cycle URAM read-ahead helper: wrap j_pref_idx to 0 for seamless next batch
    wire [JBUF_AW-1:0] j_pref_next = ({{(32-JBUF_AW){1'b0}}, j_pref_idx} + 32'd1 >= r_n_j)
                                     ? {JBUF_AW{1'b0}} : (j_pref_idx + {{(JBUF_AW-1){1'b0}}, 1'b1});

    always @(posedge clk) begin
        if (!rstn) begin
            st               <= ST_IDLE;
            r_busy           <= 1'b0;
            r_done           <= 1'b0;
            r_err_code       <= 8'd0;
            r_cycles         <= 64'd0;
            fsm_abort        <= 1'b0;
            dma_rd_start     <= 1'b0;
            dma_rd_addr      <= 32'd0;
            dma_rd_beats     <= 24'd0;
            dma_rd_ready     <= 1'b0;
            dma_wr_start     <= 1'b0;
            dma_wr_addr      <= 32'd0;
            dma_wr_beats     <= 24'd0;
            dma_wr_valid     <= 1'b0;
            dma_wr_data      <= 128'd0;
            jbuf_wr_en       <= 1'b0;
            jbuf_wr_addr     <= {JBUF_AW{1'b0}};
            jbuf_wr_data     <= 128'd0;
            jbuf_rd_addr     <= {JBUF_AW{1'b0}};
            arr_i_shad_we    <= 1'b0;
            arr_i_shad_pipe  <= {PIPE_AW{1'b0}};
            arr_i_shad_x     <= 32'd0; arr_i_shad_y <= 32'd0; arr_i_shad_z <= 32'd0;
            arr_i_shad_m18   <= 18'd0; arr_i_shad_idx <= {JBUF_AW{1'b0}}; arr_i_shad_en <= 1'b0;
            arr_j_idx        <= {JBUF_AW{1'b0}}; cur_j_start <= {JBUF_AW{1'b0}};
            jacc_rd_en       <= 1'b0; jacc_drain_cnt <= 5'd0; preload_pad_busy <= 1'b0;
            jwb_idx          <= 16'd0; jwb_half <= 1'b0; jwb_more <= 1'b0; jwb_prime <= 2'd0; jwb_hi_hold <= 128'd0;
            arr_i_bank_swap  <= 1'b0;
            arr_j_valid      <= 1'b0;
            arr_j_first      <= 1'b0;
            arr_j_last       <= 1'b0;
            arr_jx <= 32'd0; arr_jy <= 32'd0; arr_jz <= 32'd0; arr_jm <= 18'd0;
            i_offset         <= 32'd0;
            cur_batch_n      <= 16'd0;
            next_i_offset    <= 32'd0;
            next_batch_n_reg <= 16'd0;
            has_next_batch   <= 1'b0;
            preload_busy     <= 1'b0;
            preload_done     <= 1'b0;
            load_idx         <= 16'd0;
            j_issue_idx      <= {JBUF_AW{1'b0}};
            j_pref_idx       <= {JBUF_AW{1'b0}};
            prime_cnt        <= 3'd0;
            snap_in_flight   <= 1'b0;
            wb_hi_hold       <= 128'd0;
            wb_queued        <= 1'b0;
            wb_q_offset      <= 32'd0;
            wb_q_cnt         <= 16'd0;
            wb_q_final       <= 1'b0;
            wb_active        <= 1'b0;
            wb_out_offset    <= 32'd0;
            wb_out_cnt       <= 16'd0;
            snap_pend_offset <= 32'd0;
            snap_pend_cnt    <= 16'd0;
            out_idx          <= 16'd0;
            out_half         <= 1'b0;
            out_prime        <= 2'd0;
            final_batch_sent <= 1'b0;
            final_snap_seen  <= 1'b0;
            next2_i_offset   <= 32'd0;
            next2_dma_addr   <= 32'd0;
            next2_batch_n    <= 16'd0;
            next2_has        <= 1'b0;
        end else begin
            // Default 1-cycle pulses
            dma_rd_start    <= 1'b0;
            dma_wr_start    <= 1'b0;
            jbuf_wr_en      <= 1'b0;
            arr_i_shad_we   <= 1'b0;
            arr_i_bank_swap <= 1'b0;
            arr_j_valid     <= 1'b0;
            arr_j_first     <= 1'b0;
            arr_j_last      <= 1'b0;
            fsm_abort       <= 1'b0;

            if (r_busy)
                r_cycles <= r_cycles + 64'd1;

            // Patch 4: 1-stage pre-computation of batch k+2 metadata (breaks 8-level Top-1 path!)
            next2_i_offset <= next_i_offset + {16'd0, next_batch_n_reg};
            next2_dma_addr <= r_ddr_i_base + ((next_i_offset + {16'd0, next_batch_n_reg}) << 4);
            if ((next_i_offset + {16'd0, next_batch_n_reg}) < r_n_i) begin
                next2_has     <= 1'b1;
                next2_batch_n <= ((r_n_i - (next_i_offset + {16'd0, next_batch_n_reg})) > BATCH_I)
                                 ? BATCH_I[15:0]
                                 : (r_n_i - (next_i_offset + {16'd0, next_batch_n_reg}));
            end else begin
                next2_has     <= 1'b0;
                next2_batch_n <= 16'd0;
            end

            // ----------------------------------------------------------
            // Background Preload Engine (LOAD_I(k+1) -> i_shadow FFs)
            // ----------------------------------------------------------
            if (preload_busy) begin
                dma_rd_ready <= 1'b1;
                if (dma_rd_valid) begin
                    arr_i_shad_we   <= 1'b1;
                    arr_i_shad_pipe <= load_idx[PIPE_AW-1:0];
                    arr_i_shad_x    <= dma_rd_data[31:0];
                    arr_i_shad_y    <= dma_rd_data[63:32];
                    arr_i_shad_z    <= dma_rd_data[95:64];
                    arr_i_shad_m18  <= dma_rd_data[113:96];
                    arr_i_shad_idx  <= next_i_offset[JBUF_AW-1:0] + load_idx[JBUF_AW-1:0];
                    arr_i_shad_en   <= 1'b1;
                    load_idx        <= load_idx + 16'd1;
                end
                if (dma_rd_done) begin
                    preload_busy <= 1'b0;
                    dma_rd_ready <= 1'b0;
                    if (next_batch_n_reg < BATCH_I[15:0]) begin
                        preload_pad_busy <= 1'b1;
                    end else begin
                        preload_done <= 1'b1;
                    end
                end
            end else if (preload_pad_busy) begin
                if (load_idx < BATCH_I[15:0]) begin
                    arr_i_shad_we   <= 1'b1;
                    arr_i_shad_pipe <= load_idx[PIPE_AW-1:0];
                    arr_i_shad_en   <= 1'b0;
                    load_idx        <= load_idx + 16'd1;
                end else begin
                    preload_pad_busy <= 1'b0;
                    preload_done     <= 1'b1;
                end
            end

            // ----------------------------------------------------------
            // Background Pipelined Writeback Engine (out_snap_* -> DDR4)
            // 2 cycles/particle (1 beat/cycle) after 2-cycle initial prime!
            // ----------------------------------------------------------
            if (arr_snap_done && r_busy) begin
                snap_in_flight <= 1'b0;
                if (!wb_active && !dma_wr_busy) begin
                    wb_active     <= 1'b1;
                    wb_out_offset <= snap_pend_offset;
                    wb_out_cnt    <= snap_pend_cnt;
                    out_idx       <= 16'd0;
                    out_half      <= 1'b0;
                    out_prime     <= 2'd2;
                    dma_wr_addr   <= r_ddr_out_base + {snap_pend_offset[26:0], 5'd0};
                    dma_wr_beats  <= {7'd0, snap_pend_cnt, 1'b0};
                    dma_wr_start  <= 1'b1;
                    if (final_batch_sent)
                        final_snap_seen <= 1'b1;
                end else begin
                    wb_queued   <= 1'b1;
                    wb_q_offset <= snap_pend_offset;
                    wb_q_cnt    <= snap_pend_cnt;
                    wb_q_final  <= final_batch_sent;
                end
            end else if (wb_queued && !wb_active && !dma_wr_busy && r_busy) begin
                wb_queued     <= 1'b0;
                wb_active     <= 1'b1;
                wb_out_offset <= wb_q_offset;
                wb_out_cnt    <= wb_q_cnt;
                out_idx       <= 16'd0;
                out_half      <= 1'b0;
                out_prime     <= 2'd2;
                dma_wr_addr   <= r_ddr_out_base + {wb_q_offset[26:0], 5'd0};
                dma_wr_beats  <= {7'd0, wb_q_cnt, 1'b0};
                dma_wr_start  <= 1'b1;
                if (wb_q_final)
                    final_snap_seen <= 1'b1;
            end

            if (wb_active) begin
                if (dma_wr_valid && dma_wr_ready)
                    dma_wr_valid <= 1'b0;

                if (out_prime != 2'd0) begin
                    out_prime <= out_prime - 2'd1;
                end else if (!dma_wr_valid || dma_wr_ready) begin
                    if (out_idx < wb_out_cnt) begin
                        dma_wr_valid <= 1'b1;
                        if (!out_half) begin
                            // Launch beat 0 ({fy, fx}) and advance rd_pipe for next particle!
                            // 2-cycle array latency hides behind beat 1 + beat 0!
                            dma_wr_data <= {arr_rd_fy, arr_rd_fx};
                            wb_hi_hold  <= {arr_rd_pot, arr_rd_fz};
                            out_half    <= 1'b1;
                        end else begin
                            dma_wr_data <= wb_hi_hold;
                            out_half    <= 1'b0;
                            out_idx     <= out_idx + 16'd1;
                        end
                    end
                end

                if (dma_wr_done) begin
                    wb_active    <= 1'b0;
                    dma_wr_valid <= 1'b0;
                end
            end

            // ----------------------------------------------------------
            // Main Zero-Bubble Compute FSM
            // ----------------------------------------------------------
            if (cmd_abort_pulse && r_busy) begin
                fsm_abort    <= 1'b1;
                preload_busy <= 1'b0;
                wb_active    <= 1'b0;
                wb_queued    <= 1'b0;
                r_err_code   <= 8'd5;
                st           <= ST_ABORT_WT;
            end else case (st)
                ST_IDLE: begin
                    dma_rd_ready     <= 1'b0;
                    dma_wr_valid     <= 1'b0;
                    preload_busy     <= 1'b0;
                    preload_done     <= 1'b0;
                    wb_active        <= 1'b0;
                    final_batch_sent <= 1'b0;
                    final_snap_seen  <= 1'b0;
                    snap_in_flight   <= 1'b0;
                    wb_queued        <= 1'b0;
                    if (cmd_start_pulse) begin
                        r_done <= 1'b0;
                        if (!calib_s1) begin
                            r_err_code <= 8'd4;
                        end else if (r_param_bad) begin
                            r_err_code <= 8'd1;
                        end else begin
                            r_busy       <= 1'b1;
                            r_err_code   <= 8'd0;
                            r_cycles     <= 64'd0;
                            i_offset      <= 32'd0;
                            next_i_offset <= 32'd0;
                            load_idx      <= 16'd0;
                            dma_rd_addr  <= r_ddr_j_base;
                            dma_rd_beats <= r_n_j[23:0];
                            dma_rd_start <= 1'b1;
                            dma_rd_ready <= 1'b1;
                            st           <= ST_LOAD_J;
                        end
                    end
                end

                ST_LOAD_J: begin
                    dma_rd_ready <= 1'b1;
                    if (dma_rd_valid) begin
                        jbuf_wr_en   <= 1'b1;
                        jbuf_wr_addr <= load_idx[JBUF_AW-1:0];
                        jbuf_wr_data <= dma_rd_data;
                        load_idx     <= load_idx + 16'd1;
                    end
                    if (dma_rd_done) begin
                        if (dma_rd_err) begin
                            r_err_code <= 8'd2;
                            r_busy     <= 1'b0;
                            r_done     <= 1'b1;
                            st         <= ST_IDLE;
                        end else begin
                            cur_batch_n  <= batch0_n;
                            load_idx     <= 16'd0;
                            dma_rd_addr  <= r_ddr_i_base;
                            dma_rd_beats <= {8'd0, batch0_n};
                            dma_rd_start <= 1'b1;
                            st           <= ST_LOAD_I0;
                        end
                    end
                end

                ST_LOAD_I0: begin
                    dma_rd_ready <= 1'b1;
                    if (dma_rd_valid) begin
                        arr_i_shad_we   <= 1'b1;
                        arr_i_shad_pipe <= load_idx[PIPE_AW-1:0];
                        arr_i_shad_x    <= dma_rd_data[31:0];
                        arr_i_shad_y    <= dma_rd_data[63:32];
                        arr_i_shad_z    <= dma_rd_data[95:64];
                        arr_i_shad_m18  <= dma_rd_data[113:96];
                        arr_i_shad_idx  <= load_idx[JBUF_AW-1:0];
                        arr_i_shad_en   <= 1'b1;
                        load_idx        <= load_idx + 16'd1;
                    end
                    if (dma_rd_done) begin
                        dma_rd_ready    <= 1'b0;
                        // Patch 4 P0 Bug-01: Batch 0 always starts at j = 0 (never stale next_i_offset!)
                        cur_j_start     <= {JBUF_AW{1'b0}};
                        jbuf_rd_addr    <= {JBUF_AW{1'b0}};
                        j_pref_idx      <= {JBUF_AW{1'b0}};
                        j_issue_idx     <= {JBUF_AW{1'b0}};
                        prime_cnt       <= 3'd0;
                        snap_pend_offset<= 32'd0;
                        snap_pend_cnt   <= cur_batch_n;
                        // Patch 4 P0 Bug-02: Pad unused pipes [cur_batch_n..BATCH_I-1] with shad_en=0
                        if (cur_batch_n < BATCH_I[15:0]) begin
                            has_next_batch <= 1'b0;
                            preload_done   <= 1'b1;
                            st             <= ST_PAD_I0;
                        end else begin
                            arr_i_bank_swap <= 1'b1;
                            if (r_n_i > {16'd0, cur_batch_n}) begin
                                has_next_batch   <= 1'b1;
                                next_i_offset    <= {16'd0, cur_batch_n};
                                next_batch_n_reg <= calc_next_n;
                                load_idx         <= 16'd0;
                                preload_busy     <= 1'b1;
                                preload_done     <= 1'b0;
                                dma_rd_addr      <= r_ddr_i_base + {12'd0, cur_batch_n, 4'd0};
                                dma_rd_beats     <= {8'd0, calc_next_n};
                                dma_rd_start     <= 1'b1;
                            end else begin
                                has_next_batch   <= 1'b0;
                                preload_done     <= 1'b1;
                            end
                            st <= ST_PRIME_J;
                        end
                    end
                end

                ST_PAD_I0: begin
                    if (load_idx < BATCH_I[15:0]) begin
                        arr_i_shad_we   <= 1'b1;
                        arr_i_shad_pipe <= load_idx[PIPE_AW-1:0];
                        arr_i_shad_en   <= 1'b0;
                        load_idx        <= load_idx + 16'd1;
                    end else begin
                        arr_i_bank_swap <= 1'b1;
                        st              <= ST_PRIME_J;
                    end
                end

                ST_PRIME_J: begin
                    // Advance URAM read address each cycle during 3-cycle prime
                    j_pref_idx   <= j_pref_next;
                    jbuf_rd_addr <= j_pref_next;
                    if (prime_cnt == 3'd2) begin
                        st <= ST_STREAM_RUN;
                    end else begin
                        prime_cnt <= prime_cnt + 3'd1;
                    end
                end

                ST_STREAM_RUN: begin
                    // Issue 1 j-particle EVERY cycle with ZERO inter-batch bubble!
                    arr_j_valid <= 1'b1;
                    arr_j_first <= (j_issue_idx == cur_j_start);
                    arr_j_idx   <= j_issue_idx;
                    arr_j_last  <= ({{(32-JBUF_AW){1'b0}}, j_issue_idx} + 32'd1 >= r_n_j);
                    arr_jx      <= jbuf_rd_data[31:0];
                    arr_jy      <= jbuf_rd_data[63:32];
                    arr_jz      <= jbuf_rd_data[95:64];
                    arr_jm      <= jbuf_rd_data[113:96];

                    j_pref_idx   <= j_pref_next;
                    jbuf_rd_addr <= j_pref_next;

                    if ({{(32-JBUF_AW){1'b0}}, j_issue_idx} + 32'd1 >= r_n_j) begin
                        // Record metadata for this batch's upcoming snap_done_pulse
                        snap_pend_offset <= i_offset;
                        snap_pend_cnt    <= cur_batch_n;
                        snap_in_flight   <= 1'b1;
                        j_issue_idx      <= {JBUF_AW{1'b0}};

                        if (!has_next_batch) begin
                            final_batch_sent <= 1'b1;
                            st               <= ST_FINAL_WB;
                        end else if (!r_sym_diag && preload_done && !wb_active && !wb_queued && !snap_in_flight && (r_n_j > 32'd24)) begin
                            // ZERO-BUBBLE HANDOFF: swap i_shadow -> act_i ON THIS EXACT CYCLE!
                            arr_i_bank_swap <= 1'b1;
                            i_offset        <= next_i_offset;
                            cur_batch_n     <= next_batch_n_reg;
                            // Kick off preload for batch k+2 if more particles remain
                            if (next2_has) begin
                                has_next_batch   <= 1'b1;
                                next_i_offset    <= next2_i_offset;
                                next_batch_n_reg <= next2_batch_n;
                                load_idx         <= 16'd0;
                                preload_busy     <= 1'b1;
                                preload_done     <= 1'b0;
                                dma_rd_addr      <= next2_dma_addr;
                                dma_rd_beats     <= {8'd0, next2_batch_n};
                                dma_rd_start     <= 1'b1;
                            end else begin
                                has_next_batch <= 1'b0;
                                preload_done   <= 1'b1;
                            end
                            // Stay in ST_STREAM_RUN with 0-cycle gap!
                        end else begin
                            // Ultra-small N_J fallback: briefly pause until DMA catches up
                            st <= ST_WAIT_NEXT;
                        end
                    end else begin
                        j_issue_idx <= j_issue_idx + {{(JBUF_AW-1){1'b0}}, 1'b1};
                    end
                end

                ST_WAIT_NEXT: begin
                    if (preload_done && !wb_active && !wb_queued && !snap_in_flight) begin
                        arr_i_bank_swap <= 1'b1;
                        i_offset        <= next_i_offset;
                        cur_batch_n     <= next_batch_n_reg;
                        cur_j_start     <= r_sym_diag ? next_i_offset[JBUF_AW-1:0] : {JBUF_AW{1'b0}};
                        jbuf_rd_addr    <= r_sym_diag ? next_i_offset[JBUF_AW-1:0] : {JBUF_AW{1'b0}};
                        j_pref_idx      <= r_sym_diag ? next_i_offset[JBUF_AW-1:0] : {JBUF_AW{1'b0}};
                        j_issue_idx     <= r_sym_diag ? next_i_offset[JBUF_AW-1:0] : {JBUF_AW{1'b0}};
                        prime_cnt       <= 3'd0;
                        if (next2_has) begin
                            has_next_batch   <= 1'b1;
                            next_i_offset    <= next2_i_offset;
                            next_batch_n_reg <= next2_batch_n;
                            load_idx         <= 16'd0;
                            preload_busy     <= 1'b1;
                            preload_done     <= 1'b0;
                            dma_rd_addr      <= next2_dma_addr;
                            dma_rd_beats     <= {8'd0, next2_batch_n};
                            dma_rd_start     <= 1'b1;
                        end else begin
                            has_next_batch <= 1'b0;
                            preload_done   <= 1'b1;
                        end
                        st <= ST_PRIME_J;
                    end
                end

                ST_FINAL_WB: begin
                    if (final_snap_seen && !wb_active && !wb_queued && !dma_wr_busy) begin
                        if (r_sym_en && !dma_rd_err && !dma_wr_err) begin
                            jacc_drain_cnt <= 5'd25; // Wait 12-cycle DSP tree (14c for 72p) + 3c URAM RMW + margin
                            st             <= ST_DRAIN_JACC;
                        end else begin
                            if (dma_rd_err || dma_wr_err)
                                r_err_code <= 8'd2;
                            r_busy <= 1'b0;
                            r_done <= 1'b1;
                            st     <= ST_IDLE;
                        end
                    end
                end

                ST_DRAIN_JACC: begin
                    if (jacc_drain_cnt != 5'd0) begin
                        jacc_drain_cnt <= jacc_drain_cnt - 5'd1;
                    end else begin
                        jacc_rd_en   <= 1'b1;
                        jwb_idx      <= 16'd0;
                        jwb_half     <= 1'b0;
                        jwb_more     <= (r_n_j != 32'd0);
                        jwb_prime    <= 2'd3;
                        dma_wr_addr  <= r_ddr_jout_base;
                        dma_wr_beats <= {r_n_j[22:0], 1'b0}; // 2 x 128b beats per j-particle
                        dma_wr_start <= 1'b1;
                        st           <= ST_WB_JACC;
                    end
                end

                ST_WB_JACC: begin
                    if (dma_wr_valid && dma_wr_ready)
                        dma_wr_valid <= 1'b0;

                    if (jwb_prime != 2'd0) begin
                        jwb_prime <= jwb_prime - 2'd1;
                    end else if (!dma_wr_valid || dma_wr_ready) begin
                        if (jwb_more) begin
                            dma_wr_valid <= 1'b1;
                            if (!jwb_half) begin
                                dma_wr_data <= jacc_rd_data[127:0];
                                jwb_hi_hold <= jacc_rd_data[255:128];
                                jwb_half    <= 1'b1;
                            end else begin
                                dma_wr_data <= jwb_hi_hold;
                                jwb_half    <= 1'b0;
                                jwb_idx     <= jwb_idx + 16'd1;
                                jwb_more    <= ({16'd0, jwb_idx + 16'd1} < r_n_j);
                                // Patch 5: 1-cycle alignment pause for 3-cycle URAM s0->s1->s2 read
                                jwb_prime   <= 2'd1;
                            end
                        end
                    end

                    if (dma_wr_done) begin
                        jacc_rd_en   <= 1'b0;
                        dma_wr_valid <= 1'b0;
                        if (dma_rd_err || dma_wr_err)
                            r_err_code <= 8'd2;
                        r_busy <= 1'b0;
                        r_done <= 1'b1;
                        st     <= ST_IDLE;
                    end
                end

                ST_ABORT_WT: begin
                    dma_rd_ready <= 1'b1;
                    dma_wr_valid <= 1'b0;
                    if (!dma_rd_busy && !dma_wr_busy) begin
                        r_busy <= 1'b0;
                        r_done <= 1'b1;
                        st     <= ST_IDLE;
                    end
                end

                default: st <= ST_IDLE;
            endcase
        end
    end

endmodule
