// =============================================================================
// Behavioral Simulation Models for Gowin GW2A-18C Primitives
// Used ONLY by simulation testbenches (Icarus Verilog / Verilator).
// Synthesis uses Gowin native libraries / Yosys Gowin cell definitions.
// =============================================================================
`timescale 1ns / 1ps

module ELVDS_OBUF (
    input  wire I,
    output wire O,
    output wire OB
);
    assign O  = I;
    assign OB = ~I;
endmodule

module OSER10 #(
    parameter GSREN = "false",
    parameter LSREN = "true"
) (
    output reg  Q,
    input  wire D0,
    input  wire D1,
    input  wire D2,
    input  wire D3,
    input  wire D4,
    input  wire D5,
    input  wire D6,
    input  wire D7,
    input  wire D8,
    input  wire D9,
    input  wire FCLK,
    input  wire PCLK,
    input  wire RESET
);
    // Gowin OSER10 serializes 10 bits per PCLK at DDR FCLK (5x PCLK), LSB first.
    // D0..D9 are latched on PCLK rising edge and shifted out on FCLK rising/falling edges.
    reg [9:0] p_latch;
    reg [9:0] shift_reg;
    reg       pclk_d;
    reg [2:0] bit_pair;

    initial begin
        Q         = 1'b0;
        p_latch   = 10'd0;
        shift_reg = 10'd0;
        pclk_d    = 1'b0;
        bit_pair  = 3'd0;
    end

    always @(posedge PCLK or posedge RESET) begin
        if (RESET) begin
            p_latch <= 10'd0;
        end else begin
            p_latch <= {D9, D8, D7, D6, D5, D4, D3, D2, D1, D0};
        end
    end

    // Emit even bits (D0, D2, D4, D6, D8) on posedge FCLK
    always @(posedge FCLK or posedge RESET) begin
        if (RESET) begin
            Q         <= 1'b0;
            shift_reg <= 10'd0;
            bit_pair  <= 3'd0;
            pclk_d    <= 1'b0;
        end else begin
            pclk_d <= PCLK;
            if (PCLK && !pclk_d) begin
                // Start of new 10-bit word synchronized to PCLK rising edge
                shift_reg <= {D9, D8, D7, D6, D5, D4, D3, D2, D1, D0};
                Q         <= D0;
                bit_pair  <= 3'd0;
            end else begin
                case (bit_pair)
                    3'd0: begin Q <= shift_reg[2]; bit_pair <= 3'd1; end
                    3'd1: begin Q <= shift_reg[4]; bit_pair <= 3'd2; end
                    3'd2: begin Q <= shift_reg[6]; bit_pair <= 3'd3; end
                    3'd3: begin Q <= shift_reg[8]; bit_pair <= 3'd4; end
                    default: begin
                        shift_reg <= p_latch;
                        Q         <= p_latch[0];
                        bit_pair  <= 3'd0;
                    end
                endcase
            end
        end
    end

    // Emit odd bits (D1, D3, D5, D7, D9) on negedge FCLK
    always @(negedge FCLK or posedge RESET) begin
        if (RESET) begin
            Q <= 1'b0;
        end else begin
            case (bit_pair)
                3'd0: Q <= shift_reg[1];
                3'd1: Q <= shift_reg[3];
                3'd2: Q <= shift_reg[5];
                3'd3: Q <= shift_reg[7];
                3'd4: Q <= shift_reg[9];
                default: Q <= shift_reg[1];
            endcase
        end
    end
endmodule

module CLKDIV #(
    parameter DIV_MODE = "5",
    parameter GSREN    = "false"
) (
    input  wire HCLKIN,
    input  wire RESETN,
    input  wire CALIB,
    output reg  CLKOUT
);
    localparam integer DIV_VAL = (DIV_MODE == "2") ? 2 :
                                 (DIV_MODE == "4") ? 4 :
                                 (DIV_MODE == "5") ? 5 : 8;
    reg [3:0] cnt;

    initial begin
        cnt    = 4'd0;
        CLKOUT = 1'b0;
    end

    always @(posedge HCLKIN or negedge RESETN) begin
        if (!RESETN) begin
            cnt    <= 4'd0;
            CLKOUT <= 1'b0;
        end else begin
            if (cnt == (DIV_VAL - 1)) begin
                cnt <= 4'd0;
            end else begin
                cnt <= cnt + 4'd1;
            end
            CLKOUT <= (cnt < (DIV_VAL / 2)) ? 1'b1 : 1'b0;
        end
    end
endmodule

module rPLL #(
    parameter FCLKIN           = "27.0",
    parameter DYN_IDIV_SEL     = "false",
    parameter IDIV_SEL         = 0,
    parameter DYN_FBDIV_SEL    = "false",
    parameter FBDIV_SEL        = 4,
    parameter DYN_ODIV_SEL     = "false",
    parameter ODIV_SEL         = 4,
    parameter PSDA_SEL         = "0000",
    parameter DYN_DA_EN        = "false",
    parameter DUTYDA_SEL       = "1000",
    parameter CLKOUT_FT_DIR    = 1'b1,
    parameter CLKOUTP_FT_DIR   = 1'b1,
    parameter CLKOUT_DLY_STEP  = 0,
    parameter CLKOUTP_DLY_STEP = 0,
    parameter CLKFB_SEL        = "internal",
    parameter CLKOUT_BYPASS    = "false",
    parameter CLKOUTP_BYPASS   = "false",
    parameter CLKOUTD_BYPASS   = "false",
    parameter DYN_SDIV_SEL     = 2,
    parameter CLKOUTD_SRC      = "CLKOUT",
    parameter CLKOUTD3_SRC     = "CLKOUT",
    parameter DEVICE           = "GW2A-18C"
) (
    output reg  CLKOUT,
    output reg  LOCK,
    output wire CLKOUTP,
    output wire CLKOUTD,
    output wire CLKOUTD3,
    input  wire RESET,
    input  wire RESET_P,
    input  wire CLKIN,
    input  wire CLKFB,
    input  wire [5:0] FBDSEL,
    input  wire [5:0] IDSEL,
    input  wire [5:0] ODSEL,
    input  wire [3:0] PSDA,
    input  wire [3:0] DUTYDA,
    input  wire [3:0] FDLY
);
    // Behavioral 5x frequency multiplier for 27 MHz -> 135 MHz (half period = 3.704 ns)
    localparam integer MULT = (FBDIV_SEL + 1) / (IDIV_SEL + 1);
    localparam real OUT_HALF_NS = 1000.0 / (2.0 * 27.0 * MULT);

    assign CLKOUTP  = CLKOUT;
    assign CLKOUTD  = CLKOUT;
    assign CLKOUTD3 = CLKOUT;

    reg [3:0] lock_cnt;

    initial begin
        CLKOUT   = 1'b0;
        LOCK     = 1'b0;
        lock_cnt = 4'd0;
    end

    always @(posedge CLKIN or posedge RESET) begin
        if (RESET) begin
            lock_cnt <= 4'd0;
            LOCK     <= 1'b0;
        end else if (lock_cnt < 4'd8) begin
            lock_cnt <= lock_cnt + 4'd1;
        end else begin
            LOCK <= 1'b1;
        end
    end

    always begin
        #(OUT_HALF_NS) CLKOUT = ~CLKOUT;
    end
endmodule
