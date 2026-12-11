// =============================================================================
// Pipelined Fixed-Point CORDIC atan2 Vectoring Core (12 Stages, Zero Division)
//
// Computes angle = atan2(y_in, x_in) scaled to signed 16-bit:
//   -32768 = -pi rad,  0 = 0 rad,  +32767 = +pi rad
//
// Properties:
//   - Inherently immune to AM envelope fading (scale-invariant vectoring)
//   - Zero-input (0, 0) safely outputs 0 with no division blow-up
//   - Zero hardware multipliers (pure shift-add pipeline, 13 cycles latency)
// =============================================================================
`timescale 1ns / 1ps

module cordic_atan2 #(
    parameter integer IN_WIDTH = 24
) (
    input  wire                        clk,
    input  wire                        rst_n,
    input  wire                        in_valid,
    input  wire signed [IN_WIDTH-1:0]  x_in,
    input  wire signed [IN_WIDTH-1:0]  y_in,

    output reg                         out_valid,
    output reg  signed [15:0]          angle_out
);
    localparam integer STAGES = 12;
    // 2 extra guard bits absorb 1.64676x CORDIC vectoring gain without overflow
    localparam integer W = IN_WIDTH + 2;

    // Exact atan(2^-k) scaled by 32768 / pi (where 16384 = pi/2, 32768 = pi)
    function signed [16:0] atan_lut;
        input integer k;
        begin
            case (k)
                0:  atan_lut = 17'sd8192; // 45.000 deg
                1:  atan_lut = 17'sd4836; // 26.565 deg
                2:  atan_lut = 17'sd2555; // 14.036 deg
                3:  atan_lut = 17'sd1297; //  7.125 deg
                4:  atan_lut = 17'sd651;  //  3.576 deg
                5:  atan_lut = 17'sd326;  //  1.790 deg
                6:  atan_lut = 17'sd163;  //  0.895 deg
                7:  atan_lut = 17'sd81;   //  0.448 deg
                8:  atan_lut = 17'sd41;   //  0.224 deg
                9:  atan_lut = 17'sd20;   //  0.112 deg
                10: atan_lut = 17'sd10;   //  0.056 deg
                11: atan_lut = 17'sd5;    //  0.028 deg
                default: atan_lut = 17'sd0;
            endcase
        end
    endfunction

    reg signed [W-1:0] x_pipe [0:STAGES];
    reg signed [W-1:0] y_pipe [0:STAGES];
    reg signed [16:0]  z_pipe [0:STAGES];
    reg [STAGES:0]     v_pipe;

    wire signed [W-1:0] x_ext = x_in;
    wire signed [W-1:0] y_ext = y_in;

    integer s;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v_pipe    <= {(STAGES+1){1'b0}};
            out_valid <= 1'b0;
            angle_out <= 16'sd0;
            for (s = 0; s <= STAGES; s = s + 1) begin
                x_pipe[s] <= {W{1'b0}};
                y_pipe[s] <= {W{1'b0}};
                z_pipe[s] <= 17'sd0;
            end
        end else begin
            // Stage 0: Quadrant pre-rotation into right half-plane (x >= 0)
            v_pipe[0] <= in_valid;
            if (in_valid) begin
                if (x_in == {IN_WIDTH{1'b0}} && y_in == {IN_WIDTH{1'b0}}) begin
                    x_pipe[0] <= {W{1'b0}};
                    y_pipe[0] <= {W{1'b0}};
                    z_pipe[0] <= 17'sd0;
                end else if (x_in < 0) begin
                    if (y_in >= 0) begin
                        // Quadrant II -> rotate by -pi/2
                        x_pipe[0] <=  y_ext;
                        y_pipe[0] <= -x_ext;
                        z_pipe[0] <=  17'sd16384;
                    end else begin
                        // Quadrant III -> rotate by +pi/2
                        x_pipe[0] <= -y_ext;
                        y_pipe[0] <=  x_ext;
                        z_pipe[0] <= -17'sd16384;
                    end
                end else begin
                    // Quadrants I & IV
                    x_pipe[0] <= x_ext;
                    y_pipe[0] <= y_ext;
                    z_pipe[0] <= 17'sd0;
                end
            end

            // Stages 1..STAGES: Vectoring iterations driving y -> 0
            for (s = 0; s < STAGES; s = s + 1) begin
                v_pipe[s + 1] <= v_pipe[s];
                if (v_pipe[s]) begin
                    if (y_pipe[s] < 0) begin
                        x_pipe[s + 1] <= x_pipe[s] - (y_pipe[s] >>> s);
                        y_pipe[s + 1] <= y_pipe[s] + (x_pipe[s] >>> s);
                        z_pipe[s + 1] <= z_pipe[s] - atan_lut(s);
                    end else begin
                        x_pipe[s + 1] <= x_pipe[s] + (y_pipe[s] >>> s);
                        y_pipe[s + 1] <= y_pipe[s] - (x_pipe[s] >>> s);
                        z_pipe[s + 1] <= z_pipe[s] + atan_lut(s);
                    end
                end
            end

            // Output stage: saturate 17-bit angle to signed 16-bit [-32768, 32767]
            out_valid <= v_pipe[STAGES];
            if (v_pipe[STAGES]) begin
                if (z_pipe[STAGES] > 17'sd32767)
                    angle_out <= 16'sd32767;
                else if (z_pipe[STAGES] < -17'sd32768)
                    angle_out <= -16'sd32768;
                else
                    angle_out <= z_pipe[STAGES][15:0];
            end
        end
    end

endmodule
