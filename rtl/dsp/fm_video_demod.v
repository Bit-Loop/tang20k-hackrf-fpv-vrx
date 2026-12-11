// =============================================================================
// Wideband FM Composite Video DSP Channelizer & Demodulator
// Input : 20 MSPS signed 8-bit complex IQ (HackRF tuned -2.5 MHz = -Fs/8 below F_CH)
// Output: 10 MSPS signed 16-bit de-emphasized composite baseband video
//
// Pipeline Stages:
//   1. Zero-IF DC Spike Canceller: y[n] = x[n] - x[n-1] + (1 - 2^-10) * y[n-1]
//      (> 45 dB DC spike rejection, zero impact on +2.5 MHz IF signal)
//   2. -Fs/8 (-2.5 MHz) Complex Rotator: multiplier-free {0, +/-1, +/-181/256}
//   3. 15-Tap Half-Band RF Channel LPF (~8 MHz RF bandwidth) + 2:1 Decimator
//      to 10 MSPS (pure shift-add symmetric FIR, > 26 dB adjacent channel rej)
//   4. AM-Rejecting FM Discriminator: z[n] * conj(z[n-1]) -> 12-stage CORDIC atan2
//      (uses 4 Gowin MULT18X18, zero division blow-up on multipath dips)
//   5. 9-Tap Composite Baseband LPF (~4.2 MHz passband @ 10 MSPS, strips FM
//      audio subcarriers & Nyquist noise while preserving crisp OSD edges)
//   6. 1st-Order Digital De-Emphasis IIR (H_de(z) = 0.5 / (1 - 0.5*z^-1))
// =============================================================================
`timescale 1ns / 1ps

module fm_video_demod (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               in_valid,
    input  wire signed [7:0]  iq_i,
    input  wire signed [7:0]  iq_q,

    // Tap after Zero-IF DC Spike HPF (for direct DC rejection measurement)
    output reg                dc_out_valid,
    output reg  signed [11:0] dc_out_i,
    output reg  signed [11:0] dc_out_q,

    // 10 MSPS Demodulated & De-Emphasized Composite Video Output
    output reg                out_valid,
    output reg  signed [15:0] video_out,
    output reg                overflow_flag
);

    // =========================================================================
    // Stage 1: Zero-IF DC Spike Canceller (1st-order leaky HPF, alpha = 1-2^-10)
    // =========================================================================
    reg signed [7:0]  x_prev_i, x_prev_q;
    reg signed [23:0] hpf_acc_i, hpf_acc_q; // Q12.12 fixed point (range [-2048, 2047])

    wire signed [8:0]  iq_i_s9   = iq_i;
    wire signed [8:0]  iq_q_s9   = iq_q;
    wire signed [8:0]  xp_i_s9   = x_prev_i;
    wire signed [8:0]  xp_q_s9   = x_prev_q;
    wire signed [8:0]  dx_i_s9   = iq_i_s9 - xp_i_s9;
    wire signed [8:0]  dx_q_s9   = iq_q_s9 - xp_q_s9;

    wire signed [23:0] dx_i_s24  = dx_i_s9;
    wire signed [23:0] dx_q_s24  = dx_q_s9;
    // Rounded decay term eliminates -0.5 LSB truncation bias in HPF accumulator
    wire signed [23:0] decay_i   = (hpf_acc_i + 24'sd512) >>> 10;
    wire signed [23:0] decay_q   = (hpf_acc_q + 24'sd512) >>> 10;
    wire signed [23:0] hpf_nxt_i = hpf_acc_i - decay_i + (dx_i_s24 <<< 12);
    wire signed [23:0] hpf_nxt_q = hpf_acc_q - decay_q + (dx_q_s24 <<< 12);

    wire signed [23:0] hpf_rnd_i = (hpf_nxt_i + 24'sd2048) >>> 12;
    wire signed [23:0] hpf_rnd_q = (hpf_nxt_q + 24'sd2048) >>> 12;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x_prev_i     <= 8'sd0;
            x_prev_q     <= 8'sd0;
            hpf_acc_i    <= 24'sd0;
            hpf_acc_q    <= 24'sd0;
            dc_out_valid <= 1'b0;
            dc_out_i     <= 12'sd0;
            dc_out_q     <= 12'sd0;
        end else begin
            dc_out_valid <= in_valid;
            if (in_valid) begin
                x_prev_i  <= iq_i;
                x_prev_q  <= iq_q;
                hpf_acc_i <= hpf_nxt_i;
                hpf_acc_q <= hpf_nxt_q;
                dc_out_i  <= hpf_rnd_i[11:0];
                dc_out_q  <= hpf_rnd_q[11:0];
            end
        end
    end

    // =========================================================================
    // Stage 2: -Fs/8 (-2.5 MHz) Complex Rotator (shifts +2.5 MHz IF to 0 Hz)
    // Multiplier-free constant K = 181/256 (0.70703125 vs 0.70710678)
    // =========================================================================
    function signed [11:0] mul_k_181_256;
        input signed [12:0] val;
        reg signed [21:0] v;
        reg signed [21:0] prod;
        begin
            v    = val;
            // 181 = 128 + 32 + 16 + 4 + 1
            prod = (v <<< 7) + (v <<< 5) + (v <<< 4) + (v <<< 2) + v + 22'sd128;
            mul_k_181_256 = $signed(prod[19:8]);
        end
    endfunction

    reg [2:0]         rot_phase;
    reg               rot_valid;
    reg signed [11:0] rot_i, rot_q;

    wire signed [12:0] dci_s13 = dc_out_i;
    wire signed [12:0] dcq_s13 = dc_out_q;
    wire signed [12:0] sum_iq  = dci_s13 + dcq_s13;
    wire signed [12:0] dif_qi  = dcq_s13 - dci_s13;
    wire signed [12:0] dif_iq  = dci_s13 - dcq_s13;

    wire signed [11:0] k_sum_iq = mul_k_181_256(sum_iq);
    wire signed [11:0] k_dif_qi = mul_k_181_256(dif_qi);
    wire signed [11:0] k_dif_iq = mul_k_181_256(dif_iq);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rot_phase <= 3'd0;
            rot_valid <= 1'b0;
            rot_i     <= 12'sd0;
            rot_q     <= 12'sd0;
        end else begin
            rot_valid <= dc_out_valid;
            if (dc_out_valid) begin
                rot_phase <= rot_phase + 3'd1;
                // Multiply by e^{-j * pi/4 * n} = cos(pi*n/4) - j*sin(pi*n/4)
                case (rot_phase)
                    3'd0: begin rot_i <=  dc_out_i; rot_q <=  dc_out_q; end
                    3'd1: begin rot_i <=  k_sum_iq; rot_q <=  k_dif_qi; end
                    3'd2: begin rot_i <=  dc_out_q; rot_q <= -dc_out_i; end
                    3'd3: begin rot_i <=  k_dif_qi; rot_q <= -k_sum_iq; end
                    3'd4: begin rot_i <= -dc_out_i; rot_q <= -dc_out_q; end
                    3'd5: begin rot_i <= -k_sum_iq; rot_q <=  k_dif_iq; end
                    3'd6: begin rot_i <= -dc_out_q; rot_q <=  dc_out_i; end
                    3'd7: begin rot_i <=  k_dif_iq; rot_q <=  k_sum_iq; end
                    default: begin rot_i <= 12'sd0; rot_q <= 12'sd0; end
                endcase
            end
        end
    end

    // =========================================================================
    // Stage 3: 15-Tap Half-Band RF Channel LPF (~8 MHz BW) + 2:1 Decimation
    // Taps: [-3, 0, 10, 0, -25, 0, 82, 128, 82, 0, -25, 0, 10, 0, -3] / 256
    // =========================================================================
    reg signed [11:0] rf_di [0:14];
    reg signed [11:0] rf_dq [0:14];
    reg               decim_tog;

    // Pipeline stage 3A: symmetric pair pre-sums
    reg               rf_p1_valid;
    reg signed [12:0] ri_s1, ri_s3, ri_s5, ri_s7;
    reg signed [11:0] ri_c;
    reg signed [12:0] rq_s1, rq_s3, rq_s5, rq_s7;
    reg signed [11:0] rq_c;

    // Pipeline stage 3B: shift-add MAC & scale by /256 -> 10 MSPS ch_i, ch_q
    reg               ch_valid;
    reg signed [13:0] ch_i, ch_q;
    reg signed [13:0] ch_i_prev, ch_q_prev;

    function signed [23:0] hb_mac;
        input signed [11:0] c;
        input signed [12:0] s1, s3, s5, s7;
        reg signed [23:0] vc, v1, v3, v5, v7;
        reg signed [23:0] t1, t3, t5, t7;
        begin
            vc = c; v1 = s1; v3 = s3; v5 = s5; v7 = s7;
            t1 = (v1 <<< 6) + (v1 <<< 4) + (v1 <<< 1);   // * 82
            t3 = (v3 <<< 4) + (v3 <<< 3) + v3;           // * 25
            t5 = (v5 <<< 3) + (v5 <<< 1);                // * 10
            t7 = (v7 <<< 1) + v7;                        // * 3
            hb_mac = (vc <<< 7) + t1 - t3 + t5 - t7 + 24'sd128;
        end
    endfunction

    wire signed [23:0] hb_acc_i = hb_mac(ri_c, ri_s1, ri_s3, ri_s5, ri_s7);
    wire signed [23:0] hb_acc_q = hb_mac(rq_c, rq_s1, rq_s3, rq_s5, rq_s7);

    wire signed [12:0] rf_di0  = rf_di[0];  wire signed [12:0] rf_di14 = rf_di[14];
    wire signed [12:0] rf_di2  = rf_di[2];  wire signed [12:0] rf_di12 = rf_di[12];
    wire signed [12:0] rf_di4  = rf_di[4];  wire signed [12:0] rf_di10 = rf_di[10];
    wire signed [12:0] rf_di6  = rf_di[6];  wire signed [12:0] rf_di8  = rf_di[8];

    wire signed [12:0] rf_dq0  = rf_dq[0];  wire signed [12:0] rf_dq14 = rf_dq[14];
    wire signed [12:0] rf_dq2  = rf_dq[2];  wire signed [12:0] rf_dq12 = rf_dq[12];
    wire signed [12:0] rf_dq4  = rf_dq[4];  wire signed [12:0] rf_dq10 = rf_dq[10];
    wire signed [12:0] rf_dq6  = rf_dq[6];  wire signed [12:0] rf_dq8  = rf_dq[8];

    integer t;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (t = 0; t < 15; t = t + 1) begin
                rf_di[t] <= 12'sd0;
                rf_dq[t] <= 12'sd0;
            end
            decim_tog   <= 1'b0;
            rf_p1_valid <= 1'b0;
            ri_s1 <= 13'sd0; ri_s3 <= 13'sd0; ri_s5 <= 13'sd0; ri_s7 <= 13'sd0; ri_c <= 12'sd0;
            rq_s1 <= 13'sd0; rq_s3 <= 13'sd0; rq_s5 <= 13'sd0; rq_s7 <= 13'sd0; rq_c <= 12'sd0;
            ch_valid    <= 1'b0;
            ch_i        <= 14'sd0;
            ch_q        <= 14'sd0;
            ch_i_prev   <= 14'sd0;
            ch_q_prev   <= 14'sd0;
        end else begin
            rf_p1_valid <= 1'b0;
            if (rot_valid) begin
                rf_di[0] <= rot_i;
                rf_dq[0] <= rot_q;
                for (t = 1; t < 15; t = t + 1) begin
                    rf_di[t] <= rf_di[t - 1];
                    rf_dq[t] <= rf_dq[t - 1];
                end

                decim_tog <= ~decim_tog;
                if (decim_tog) begin
                    // 2:1 decimation: emit 10 MSPS output on every second sample
                    rf_p1_valid <= 1'b1;
                    ri_c  <= rf_di[7];
                    ri_s1 <= rf_di6 + rf_di8;
                    ri_s3 <= rf_di4 + rf_di10;
                    ri_s5 <= rf_di2 + rf_di12;
                    ri_s7 <= rf_di0 + rf_di14;

                    rq_c  <= rf_dq[7];
                    rq_s1 <= rf_dq6 + rf_dq8;
                    rq_s3 <= rf_dq4 + rf_dq10;
                    rq_s5 <= rf_dq2 + rf_dq12;
                    rq_s7 <= rf_dq0 + rf_dq14;
                end
            end

            ch_valid <= rf_p1_valid;
            if (rf_p1_valid) begin
                ch_i_prev <= ch_i;
                ch_q_prev <= ch_q;
                ch_i      <= $signed(hb_acc_i[21:8]);
                ch_q      <= $signed(hb_acc_q[21:8]);
            end
        end
    end

    // =========================================================================
    // Stage 4: Conjugate Product z[n] * conj(z[n-1]) -> Pipelined CORDIC atan2
    // =========================================================================
    // 4 hardware MULT18X18 slices, registered into 28-bit then trimmed safely to 24-bit
    reg               mul_valid;
    reg signed [27:0] p_ii, p_qq, p_qi, p_iq;
    reg               conj_valid;
    reg signed [23:0] conj_re, conj_im;

    wire signed [28:0] p_ii_s29 = p_ii;
    wire signed [28:0] p_qq_s29 = p_qq;
    wire signed [28:0] p_qi_s29 = p_qi;
    wire signed [28:0] p_iq_s29 = p_iq;
    wire signed [28:0] sum_re   = p_ii_s29 + p_qq_s29;
    wire signed [28:0] dif_im   = p_qi_s29 - p_iq_s29;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mul_valid  <= 1'b0;
            p_ii       <= 28'sd0;
            p_qq       <= 28'sd0;
            p_qi       <= 28'sd0;
            p_iq       <= 28'sd0;
            conj_valid <= 1'b0;
            conj_re    <= 24'sd0;
            conj_im    <= 24'sd0;
        end else begin
            mul_valid <= ch_valid;
            if (ch_valid) begin
                p_ii <= ch_i * ch_i_prev;
                p_qq <= ch_q * ch_q_prev;
                p_qi <= ch_q * ch_i_prev;
                p_iq <= ch_i * ch_q_prev;
            end

            conj_valid <= mul_valid;
            if (mul_valid) begin
                // Max magnitude for [-128,127] IQ is < 600,000 << 2^23 (8,388,607)
                conj_re <= sum_re[23:0];
                conj_im <= dif_im[23:0];
            end
        end
    end

    wire               cordic_valid;
    wire signed [15:0] cordic_angle;

    cordic_atan2 #(
        .IN_WIDTH(24)
    ) u_cordic_atan2 (
        .clk       (clk),
        .rst_n     (rst_n),
        .in_valid  (conj_valid),
        .x_in      (conj_re),
        .y_in      (conj_im),
        .out_valid (cordic_valid),
        .angle_out (cordic_angle)
    );

    // =========================================================================
    // Stage 5: 9-Tap Composite Baseband LPF (~4.2 MHz @ 10 MSPS)
    // Taps: [-2, 6, -13, 18, 110, 18, -13, 6, -2] / 128
    // =========================================================================
    reg signed [15:0] bb_d [0:8];
    reg               bb_p1_valid;
    reg signed [16:0] bb_s1, bb_s2, bb_s3, bb_s4;
    reg signed [15:0] bb_c;

    reg               bb_lpf_valid;
    reg signed [16:0] bb_lpf_out;

    wire signed [16:0] bb_d0 = bb_d[0]; wire signed [16:0] bb_d8 = bb_d[8];
    wire signed [16:0] bb_d1 = bb_d[1]; wire signed [16:0] bb_d7 = bb_d[7];
    wire signed [16:0] bb_d2 = bb_d[2]; wire signed [16:0] bb_d6 = bb_d[6];
    wire signed [16:0] bb_d3 = bb_d[3]; wire signed [16:0] bb_d5 = bb_d[5];

    wire signed [25:0] bvc = bb_c;
    wire signed [25:0] bv1 = bb_s1;
    wire signed [25:0] bv2 = bb_s2;
    wire signed [25:0] bv3 = bb_s3;
    wire signed [25:0] bv4 = bb_s4;

    // 110 = 128 - 16 - 2; 18 = 16 + 2; 13 = 8 + 4 + 1; 6 = 4 + 2; 2 = 2
    wire signed [25:0] bb_mac =
          ((bvc <<< 7) - (bvc <<< 4) - (bvc <<< 1))
        + ((bv1 <<< 4) + (bv1 <<< 1))
        - ((bv2 <<< 3) + (bv2 <<< 2) + bv2)
        + ((bv3 <<< 2) + (bv3 <<< 1))
        - (bv4 <<< 1)
        + 26'sd64;

    integer b;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (b = 0; b < 9; b = b + 1)
                bb_d[b] <= 16'sd0;
            bb_p1_valid  <= 1'b0;
            bb_c         <= 16'sd0;
            bb_s1        <= 17'sd0;
            bb_s2        <= 17'sd0;
            bb_s3        <= 17'sd0;
            bb_s4        <= 17'sd0;
            bb_lpf_valid <= 1'b0;
            bb_lpf_out   <= 17'sd0;
        end else begin
            bb_p1_valid <= cordic_valid;
            if (cordic_valid) begin
                bb_d[0] <= cordic_angle;
                for (b = 1; b < 9; b = b + 1)
                    bb_d[b] <= bb_d[b - 1];

                bb_c  <= bb_d[4];
                bb_s1 <= bb_d3 + bb_d5;
                bb_s2 <= bb_d2 + bb_d6;
                bb_s3 <= bb_d1 + bb_d7;
                bb_s4 <= bb_d0 + bb_d8;
            end

            bb_lpf_valid <= bb_p1_valid;
            if (bb_p1_valid) begin
                bb_lpf_out <= $signed(bb_mac[23:7]);
            end
        end
    end

    // =========================================================================
    // Stage 6: 1st-Order Digital De-Emphasis IIR (H_de(z) = 0.5 / (1 - 0.5*z^-1))
    // =========================================================================
    reg signed [21:0] de_acc; // Q18.4 internal accumulator
    wire signed [21:0] bb_lpf_s22 = bb_lpf_out;
    wire signed [21:0] de_nxt     = (de_acc >>> 1) + (bb_lpf_s22 <<< 3);
    wire signed [21:0] de_rnd     = (de_nxt + 22'sd8) >>> 4;

    // Internal overflow detection across every critical wide-range stage
    wire ovf_hpf  = in_valid && ((hpf_rnd_i > 24'sd2047) || (hpf_rnd_i < -24'sd2048) ||
                                 (hpf_rnd_q > 24'sd2047) || (hpf_rnd_q < -24'sd2048));
    wire ovf_conj = mul_valid && ((sum_re > 29'sd8388607) || (sum_re < -29'sd8388608) ||
                                  (dif_im > 29'sd8388607) || (dif_im < -29'sd8388608));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            de_acc        <= 22'sd0;
            out_valid     <= 1'b0;
            video_out     <= 16'sd0;
            overflow_flag <= 1'b0;
        end else begin
            if (ovf_hpf || ovf_conj)
                overflow_flag <= 1'b1;

            out_valid <= bb_lpf_valid;
            if (bb_lpf_valid) begin
                de_acc <= de_nxt;
                if (de_rnd > 22'sd32767)
                    video_out <= 16'sd32767;
                else if (de_rnd < -22'sd32768)
                    video_out <= -16'sd32768;
                else
                    video_out <= de_rnd[15:0];
            end
        end
    end

endmodule
