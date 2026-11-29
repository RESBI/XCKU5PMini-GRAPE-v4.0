// ==============================================================================
// rtl/grape_add64_dsp.v - XCKU5PMini-GRAPE-v4.0 (Patch 4: Idle DSP48E2 64b Adder)
//
// 2-cycle pipelined 64-bit adder using 1 x DSP48E2 (USE_MULT="NONE", ONE48)
// for bits [47:0] + 16-bit CARRY8 for bits [63:48].
//   - Saves 48 CLB LUTs + 6 CARRY8 per 64-bit node (252 nodes -> -12,096 LUTs,
//     -1,512 CARRY8 across 64p reduction tree, reducing KU5P LUT from 77.1% to ~71.5%).
//   - Strictly sets ACASCREG=0, BCASCREG=0 when AREG=0, BREG=0 (0 DRC AVAL-153).
//   - Behavioral simulation fallback under `ifdef SIMULATION for iverilog RTL TB.
// ==============================================================================
`timescale 1ns / 1ps

module grape_add64_dsp (
    input  wire        clk,
    input  wire [63:0] a,
    input  wire [63:0] b,
    output reg  [63:0] sum
);

    wire [47:0] dsp_p;
    wire [3:0]  dsp_carryout;

`ifdef SIMULATION
    reg [48:0] sim_lo;
    always @(posedge clk) begin
        sim_lo <= {1'b0, a[47:0]} + {1'b0, b[47:0]};
    end
    assign dsp_p           = sim_lo[47:0];
    assign dsp_carryout[3] = sim_lo[48];
    assign dsp_carryout[2:0] = 3'b000;
`else
    // UG579 DSP48E2 ONE48 2-input 48-bit adder: P <= C + A:B, CARRYOUT[3] = unsigned carry
    DSP48E2 #(
        .USE_MULT        ("NONE"),
        .USE_SIMD        ("ONE48"),
        .AMULTSEL        ("A"),
        .BMULTSEL        ("B"),
        .PREADDINSEL     ("A"),
        .USE_WIDEXOR     ("FALSE"),
        .AREG            (0),
        .BREG            (0),
        .ACASCREG        (0),
        .BCASCREG        (0),
        .CREG            (0),
        .DREG            (0),
        .ADREG           (0),
        .MREG            (0),
        .INMODEREG       (0),
        .OPMODEREG       (0),
        .ALUMODEREG      (0),
        .CARRYINREG      (0),
        .CARRYINSELREG   (0),
        .PREG            (1)
    ) u_dsp_add48 (
        .CLK             (clk),
        .A               (a[47:18]),
        .B               (a[17:0]),
        .C               (b[47:0]),
        .D               (27'd0),
        .OPMODE          (9'b00_011_00_11), // W=0, Z=C, Y=0, X=A:B -> P = C + A:B
        .ALUMODE         (4'b0000),         // Z + X + Y + CIN
        .INMODE          (5'b00000),
        .CARRYIN         (1'b0),
        .CARRYINSEL      (3'b000),
        .CEA1            (1'b0), .CEA2 (1'b0),
        .CEB1            (1'b0), .CEB2 (1'b0),
        .CEC             (1'b0), .CED  (1'b0),
        .CEAD            (1'b0), .CEM  (1'b0),
        .CEINMODE        (1'b0), .CECTRL(1'b0),
        .CEALUMODE       (1'b0), .CECARRYIN(1'b0),
        .CEP             (1'b1),
        .RSTA            (1'b0), .RSTB (1'b0),
        .RSTC            (1'b0), .RSTD (1'b0),
        .RSTM            (1'b0), .RSTP (1'b0),
        .RSTALLCARRYIN   (1'b0), .RSTALUMODE(1'b0),
        .RSTCTRL         (1'b0), .RSTINMODE(1'b0),
        .ACIN            (30'd0), .BCIN (18'd0),
        .PCIN            (48'd0), .CARRYCASCIN(1'b0),
        .MULTSIGNIN      (1'b0),
        .P               (dsp_p),
        .CARRYOUT        (dsp_carryout)
    );
`endif

    // Cycle 1: Register upper 16 bits in plain FFs (0 LUTs)
    reg [15:0] a_hi_d1, b_hi_d1;
    always @(posedge clk) begin
        a_hi_d1 <= a[63:48];
        b_hi_d1 <= b[63:48];
    end

    // Cycle 2: 16-bit CARRY8 add (16 LUT2 + 2 CARRY8, CI = dsp_carryout[3])
    always @(posedge clk) begin
        sum[47:0]  <= dsp_p;
        sum[63:48] <= a_hi_d1 + b_hi_d1 + {15'd0, dsp_carryout[3]};
    end

endmodule
