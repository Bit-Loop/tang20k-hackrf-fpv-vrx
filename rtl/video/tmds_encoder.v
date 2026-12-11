// =============================================================================
// DVI 1.0 / HDMI 1.4 8b/10b TMDS Encoder with Exact Running Disparity Balance
// =============================================================================
`timescale 1ns / 1ps

module tmds_encoder (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] data_in,
    input  wire [1:0] ctrl_in,
    input  wire       de_in,
    output reg  [9:0] tmds_out
);
    // Stage 1: Minimize bit transitions (XOR vs XNOR)
    wire [3:0] n1_d = {3'd0, data_in[0]} + {3'd0, data_in[1]} +
                      {3'd0, data_in[2]} + {3'd0, data_in[3]} +
                      {3'd0, data_in[4]} + {3'd0, data_in[5]} +
                      {3'd0, data_in[6]} + {3'd0, data_in[7]};

    wire use_xnor = (n1_d > 4'd4) || ((n1_d == 4'd4) && (data_in[0] == 1'b0));

    wire [8:0] q_m;
    assign q_m[0] = data_in[0];
    assign q_m[1] = use_xnor ? ~(q_m[0] ^ data_in[1]) : (q_m[0] ^ data_in[1]);
    assign q_m[2] = use_xnor ? ~(q_m[1] ^ data_in[2]) : (q_m[1] ^ data_in[2]);
    assign q_m[3] = use_xnor ? ~(q_m[2] ^ data_in[3]) : (q_m[2] ^ data_in[3]);
    assign q_m[4] = use_xnor ? ~(q_m[3] ^ data_in[4]) : (q_m[3] ^ data_in[4]);
    assign q_m[5] = use_xnor ? ~(q_m[4] ^ data_in[5]) : (q_m[4] ^ data_in[5]);
    assign q_m[6] = use_xnor ? ~(q_m[5] ^ data_in[6]) : (q_m[5] ^ data_in[6]);
    assign q_m[7] = use_xnor ? ~(q_m[6] ^ data_in[7]) : (q_m[6] ^ data_in[7]);
    assign q_m[8] = ~use_xnor;

    // Stage 2: Balance DC running disparity
    wire [3:0] n1_qm = {3'd0, q_m[0]} + {3'd0, q_m[1]} +
                       {3'd0, q_m[2]} + {3'd0, q_m[3]} +
                       {3'd0, q_m[4]} + {3'd0, q_m[5]} +
                       {3'd0, q_m[6]} + {3'd0, q_m[7]};
    wire [3:0] n0_qm = 4'd8 - n1_qm;

    // Signed disparity difference (n1_qm - n0_qm) in [-8, +8]
    wire signed [4:0] diff_qm = $signed({1'b0, n1_qm}) - $signed({1'b0, n0_qm});

    reg signed [4:0] cnt; // Running disparity balance counter

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt      <= 5'sd0;
            tmds_out <= 10'b1101010100;
        end else if (!de_in) begin
            cnt <= 5'sd0;
            case (ctrl_in)
                2'b00:   tmds_out <= 10'b1101010100;
                2'b01:   tmds_out <= 10'b0010101011;
                2'b10:   tmds_out <= 10'b0101010100;
                default: tmds_out <= 10'b1010101011;
            endcase
        end else begin
            if ((cnt == 5'sd0) || (n1_qm == n0_qm)) begin
                tmds_out[9]   <= ~q_m[8];
                tmds_out[8]   <= q_m[8];
                tmds_out[7:0] <= q_m[8] ? q_m[7:0] : ~q_m[7:0];
                if (q_m[8] == 1'b0)
                    cnt <= cnt - diff_qm;
                else
                    cnt <= cnt + diff_qm;
            end else if (((cnt > 5'sd0) && (n1_qm > n0_qm)) ||
                         ((cnt < 5'sd0) && (n0_qm > n1_qm))) begin
                tmds_out[9]   <= 1'b1;
                tmds_out[8]   <= q_m[8];
                tmds_out[7:0] <= ~q_m[7:0];
                cnt           <= cnt + (q_m[8] ? 5'sd2 : 5'sd0) - diff_qm;
            end else begin
                tmds_out[9]   <= 1'b0;
                tmds_out[8]   <= q_m[8];
                tmds_out[7:0] <= q_m[7:0];
                cnt           <= cnt - (q_m[8] ? 5'sd0 : 5'sd2) + diff_qm;
            end
        end
    end

endmodule
