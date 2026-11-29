`ifdef IVERILOG
// ==============================================================================
// sim/unisims_sim_models.v - Behavioral UG579 DSP48E2 model for iverilog RTL sim
// Supports all 3 modes used by XCKU5PMini-GRAPE-v4.0:
//   1. S9 Chebyshev: USE_MULT="MULTIPLY", CREG=1, MREG=1, PREG=1, P = C - A*B
//   2. S13 i-Acc:    USE_MULT="NONE",     CREG=0, MREG=0, PREG=1, P = (Z?P:0) + C
//   3. Tree Add64:   USE_MULT="NONE",     CREG=0, MREG=0, PREG=1, P = C + {A, B}
// Note: Used ONLY for open-source iverilog simulation (not added to Vivado synth).
// ==============================================================================
`timescale 1ns / 1ps

module DSP48E2 #(
    parameter USE_MULT      = "MULTIPLY",
    parameter USE_SIMD      = "ONE48",
    parameter AMULTSEL      = "A",
    parameter BMULTSEL      = "B",
    parameter PREADDINSEL   = "A",
    parameter USE_WIDEXOR   = "FALSE",
    parameter integer AREG          = 0,
    parameter integer ACASCREG      = 0,
    parameter integer BREG          = 0,
    parameter integer BCASCREG      = 0,
    parameter integer CREG          = 0,
    parameter integer DREG          = 0,
    parameter integer ADREG         = 0,
    parameter integer MREG          = 0,
    parameter integer PREG          = 1,
    parameter integer INMODEREG     = 0,
    parameter integer OPMODEREG     = 0,
    parameter integer ALUMODEREG    = 0,
    parameter integer CARRYINREG    = 0,
    parameter integer CARRYINSELREG = 0
)(
    input  wire        CLK,
    input  wire [29:0] A,
    input  wire [17:0] B,
    input  wire [47:0] C,
    input  wire [26:0] D,
    input  wire [29:0] ACIN,
    input  wire [17:0] BCIN,
    input  wire [47:0] PCIN,
    input  wire        CARRYCASCIN,
    input  wire        MULTSIGNIN,
    input  wire        CARRYIN,
    input  wire [2:0]  CARRYINSEL,
    input  wire [4:0]  INMODE,
    input  wire [8:0]  OPMODE,
    input  wire [3:0]  ALUMODE,
    input  wire        CEA1, CEA2, CEB1, CEB2, CEC, CED, CEAD,
    input  wire        CEM, CEP, CEALUMODE, CECARRYIN, CECTRL, CEINMODE,
    input  wire        RSTA, RSTB, RSTC, RSTD, RSTM, RSTP,
    input  wire        RSTALLCARRYIN, RSTALUMODE, RSTCTRL, RSTINMODE,
    output reg  [47:0] P,
    output reg  [3:0]  CARRYOUT
);
    reg [47:0] c_reg;
    reg signed [47:0] m_reg;

    initial begin
        c_reg    = 48'd0;
        m_reg    = 48'sd0;
        P        = 48'd0;
        CARRYOUT = 4'd0;
    end

    wire signed [26:0] a_mult = A[26:0];
    wire signed [17:0] b_mult = B;
    wire signed [47:0] m_comb = a_mult * b_mult;

    always @(posedge CLK) begin
        if (RSTC)      c_reg <= 48'd0;
        else if (CEC)  c_reg <= C;

        if (RSTM)      m_reg <= 48'sd0;
        else if (CEM)  m_reg <= m_comb;
    end

    wire [47:0] c_mux = (CREG == 1) ? c_reg : C;
    wire [47:0] m_mux = (MREG == 1) ? m_reg : m_comb;

    // UG579 X/Y/Z muxes for the modes used in GRAPE-v4.0
    reg [47:0] x_val, y_val, z_val;
    always @(*) begin
        case (OPMODE[1:0])
            2'b00: x_val = 48'd0;
            2'b01: x_val = m_mux;
            2'b10: x_val = P;
            2'b11: x_val = {A, B};
        endcase
        case (OPMODE[3:2])
            2'b00: y_val = 48'd0;
            2'b01: y_val = 48'd0; // M already placed on x_val in combined M mode
            2'b10: y_val = 48'hFFFF_FFFF_FFFF;
            2'b11: y_val = c_mux;
        endcase
        case (OPMODE[6:4])
            3'b000: z_val = 48'd0;
            3'b001: z_val = PCIN;
            3'b010: z_val = P;
            3'b011: z_val = c_mux;
            default: z_val = 48'd0;
        endcase
    end

    wire [48:0] alu_add = {1'b0, z_val} + {1'b0, x_val} + {1'b0, y_val} + {48'd0, CARRYIN};
    wire [48:0] alu_sub = {1'b0, z_val} - ({1'b0, x_val} + {1'b0, y_val} + {48'd0, CARRYIN});
    wire [48:0] alu_res = (ALUMODE == 4'b0011) ? alu_sub : alu_add;

    always @(posedge CLK) begin
        if (RSTP) begin
            P        <= 48'd0;
            CARRYOUT <= 4'd0;
        end else if (CEP) begin
            P        <= alu_res[47:0];
            CARRYOUT <= {alu_res[48], 3'b000};
        end
    end
endmodule

`endif
