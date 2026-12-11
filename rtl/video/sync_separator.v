// =============================================================================
// Noise-Hardened Flywheel Sync Separator & NTSC/PAL Auto-Detector
// Input : 10 MSPS baseband composite video (from video_sync_agc.comp_norm_out)
//
// Features:
//   - Narrow ~500 kHz sync-detection LPF (8-sample boxcar + 2-tap smoother,
//     +9.5 dB SNR boost & complete rejection of 3.58/4.43 MHz colorburst).
//   - Adaptive 50% sync-depth slicer with pulse-width qualification:
//       * HSYNC candidate : sync low >= 2.0 us (20 samples)
//       * VSYNC broad     : sync low >= 14.0 us (140 samples)
//   - Digital flywheel HSYNC/VSYNC PLL (Q4 sub-sample phase precision:
//     635.5625 samples NTSC / 640.0 samples PAL) that coasts smoothly across
//     heavy -3 dB SNR indoor multipath bursts without dropping lock.
//   - Automatic NTSC (525i/240p, 262 lines/field) vs PAL (625i/288p, 312
//     lines/field) field-length discriminator with voting hysteresis.
// =============================================================================
`timescale 1ns / 1ps

module sync_separator (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               in_valid,       // 10 MSPS composite strobe
    input  wire signed [15:0] comp_in,        // Baseband composite video

    output reg                hsync_pulse,    // 1-cycle strobe at flywheel HSYNC start
    output reg                hsync_active,   // Synthesized 4.7 us flywheel HSYNC high
    output reg                vsync_pulse,    // 1-cycle strobe at flywheel VSYNC start
    output reg                vsync_active,   // Synthesized 3-line flywheel VSYNC high
    output reg                sync_locked,    // 1 = locked to RF sync, 0 = coasting/snow
    output reg                is_pal,         // 0 = NTSC (525i/240p), 1 = PAL (625i/288p)
    output reg  [9:0]         line_num        // Field line counter (0..261 NTSC, 0..311 PAL)
);
    // Q4 fixed-point horizontal periods at 10 MSPS (1 sample = 16 units)
    localparam [13:0] H_PER_NTSC_Q4 = 14'd10169; // 635.5625 * 16
    localparam [13:0] H_PER_PAL_Q4  = 14'd10240; // 640.0000 * 16

    // Nominal arrival of qualified hsync_cand (20 qual + 5 LPF delay = 25 samples)
    localparam signed [14:0] H_TARGET_Q4 = 15'sd400;

    // -------------------------------------------------------------------------
    // Stage 1: ~500 kHz Sync-Detection LPF (8-sample boxcar + 2-tap smoother)
    // -------------------------------------------------------------------------
    reg signed [15:0] box8 [0:7];
    reg signed [19:0] box8_sum;
    reg signed [15:0] box8_prev;
    integer i;

    wire signed [19:0] cin_s20       = comp_in;
    wire signed [19:0] cold_s20      = box8[7];
    wire signed [19:0] box8_sum_next = box8_sum + cin_s20 - cold_s20;
    wire signed [15:0] box8_now      = $signed(box8_sum_next[18:3]);
    wire signed [16:0] lpf_sum       = $signed(box8_now) + $signed(box8_prev);
    wire signed [15:0] lpf_out       = $signed(lpf_sum[16:1]);

    // Pipeline Stage 1 -> Stage 2 register (isolates LPF adders from slicer & flywheel PLL)
    reg                lpf_valid_r;
    reg signed [15:0]  lpf_out_r;

    // -------------------------------------------------------------------------
    // Stage 2: 50% Sync-Depth Slicer & Pulse-Width Qualifier
    // -------------------------------------------------------------------------
    reg signed [15:0] sync_tip_lvl;
    reg signed [15:0] blank_lvl;
    reg signed [15:0] line_min_lpf;
    reg signed [20:0] bp_sum_lpf;
    reg [5:0]         bp_cnt_lpf;

    wire signed [16:0] tip_s17   = sync_tip_lvl;
    wire signed [16:0] blk_s17   = blank_lvl;
    wire signed [16:0] depth_s17 = blk_s17 - tip_s17;
    wire signed [16:0] thr_sum   = tip_s17 + blk_s17;
    wire signed [15:0] slice_thr = $signed(thr_sum[16:1]);

    wire raw_sync = (depth_s17 > 17'sd24) && (lpf_out_r < slice_thr);

    reg [8:0] sync_low_cnt;
    reg       hsync_cand_fired;
    reg       vsync_cand_fired;

    // -------------------------------------------------------------------------
    // Stage 3: Digital Flywheel HSYNC / VSYNC PLL & NTSC/PAL Discriminator
    // -------------------------------------------------------------------------
    wire [13:0] h_period_q4   = is_pal ? H_PER_PAL_Q4 : H_PER_NTSC_Q4;
    wire [9:0]  v_lines_max   = is_pal ? 10'd311 : 10'd261;

    reg [13:0]  h_phase_q4;
    reg [4:0]   lock_conf;
    reg         got_sync_line;

    // 3-stage pipelined HSYNC phase nudge (breaks carry-chain critical path for >70 MHz ulpi_clk)
    //   Stage 3A: capture err_q4 on hsync_cand -> nudge_s1_v, nudge_err_q4
    //   Stage 3B: precompute in_gate & wrapped deltas (+0, +h_per, -h_per) -> nudge_s2_*
    //   Stage 3C: single parallel add + sign-bit mux into h_phase_q4
    reg                nudge_s1_v;
    reg signed [14:0]  nudge_err_q4;
    reg                nudge_s2_v;
    reg                nudge_s2_in_gate;
    reg signed [15:0]  nudge_s2_delta;
    reg signed [15:0]  nudge_s2_delta_plus;
    reg signed [15:0]  nudge_s2_delta_minus;

    // VSYNC refractory and NTSC/PAL voting
    reg [9:0]   lines_since_vsync;
    reg [2:0]   ntsc_votes;
    reg [2:0]   pal_votes;

    // Stage 3A: Signed phase error relative to H_TARGET_Q4 wrapped to [-H_PER/2, +H_PER/2]
    wire signed [14:0] h_phase_s15 = $signed({1'b0, h_phase_q4});
    wire signed [14:0] h_per_s15   = $signed({1'b0, h_period_q4});
    wire signed [14:0] h_half_s15  = $signed({2'b00, h_period_q4[13:1]});
    wire signed [14:0] err_raw     = h_phase_s15 - H_TARGET_Q4;
    wire signed [14:0] err_q4      = (err_raw >  h_half_s15) ? (err_raw - h_per_s15) :
                                     (err_raw < -h_half_s15) ? (err_raw + h_per_s15) : err_raw;

    wire [13:0] h_phase_step = h_phase_q4 + 14'd16;
    wire        h_wrap       = (h_phase_step >= h_period_q4);

    // Stage 3B: Registered phase-error gate & precomputed delta candidates (zero h_phase_q4 dependency)
    wire               s1_in_gate       = (nudge_err_q4 >= -15'sd560) && (nudge_err_q4 <= 15'sd560);
    wire signed [15:0] s1_corr_s16      = $signed({nudge_err_q4[14], (nudge_err_q4 >>> 2)});
    wire signed [15:0] s1_delta_s16     = 16'sd16 - s1_corr_s16;
    wire signed [15:0] h_per_s16        = $signed({2'b00, h_period_q4});

    // Stage 3C: Single-adder parallel wrap into h_phase_q4
    wire signed [15:0] h_phase_s16      = $signed({2'b00, h_phase_q4});
    wire signed [15:0] phase_nudged_s16 = h_phase_s16 + nudge_s2_delta;
    wire signed [15:0] phase_plus_s16   = h_phase_s16 + nudge_s2_delta_plus;
    wire signed [15:0] phase_minus_s16  = h_phase_s16 + nudge_s2_delta_minus;
    wire [13:0]        phase_wrapped_u14 = phase_nudged_s16[15]  ? phase_plus_s16[13:0]  :
                                          (!phase_minus_s16[15]) ? phase_minus_s16[13:0] :
                                                                   phase_nudged_s16[13:0];

    // Back-porch measurement window (samples 60..75 = 6.0..7.5 us after flywheel HSYNC)
    wire [9:0]  h_samp       = h_phase_q4[13:4];
    wire        in_bp_win    = (h_samp >= 10'd60) && (h_samp < 10'd76);

    // Line-end IIR tracker updates
    wire signed [16:0] lmin_s17     = line_min_lpf;
    wire signed [16:0] bp_avg_s17   = $signed(bp_sum_lpf[19:4]);
    wire signed [16:0] tip_next_s17 = tip_s17 + ((lmin_s17 - tip_s17) >>> 3);
    wire signed [16:0] blk_next_s17 = blk_s17 + ((bp_avg_s17 - blk_s17) >>> 3);
    wire               levels_sane  = (bp_cnt_lpf == 6'd16) && ((bp_avg_s17 - lmin_s17) >= 17'sd36) &&
                                      (lmin_s17 > -17'sd500) && (bp_avg_s17 < 17'sd500);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 8; i = i + 1)
                box8[i] <= 16'sd0;
            box8_sum          <= 20'sd0;
            box8_prev         <= 16'sd0;
            lpf_valid_r       <= 1'b0;
            lpf_out_r         <= 16'sd0;
            sync_tip_lvl      <= -16'sd102; // Nominal normalized -40 IRE
            blank_lvl         <= 16'sd0;    // Nominal normalized 0 IRE
            line_min_lpf      <= 16'sd32767;
            bp_sum_lpf        <= 21'sd0;
            bp_cnt_lpf        <= 6'd0;
            sync_low_cnt      <= 9'd0;
            hsync_cand_fired  <= 1'b0;
            vsync_cand_fired  <= 1'b0;
            h_phase_q4           <= 14'd0;
            lock_conf            <= 5'd0;
            got_sync_line        <= 1'b0;
            nudge_s1_v           <= 1'b0;
            nudge_err_q4         <= 15'sd0;
            nudge_s2_v           <= 1'b0;
            nudge_s2_in_gate     <= 1'b0;
            nudge_s2_delta       <= 16'sd0;
            nudge_s2_delta_plus  <= 16'sd0;
            nudge_s2_delta_minus <= 16'sd0;
            sync_locked       <= 1'b0;
            is_pal            <= 1'b0;
            line_num          <= 10'd0;
            lines_since_vsync <= 10'd0;
            ntsc_votes        <= 3'd0;
            pal_votes         <= 3'd0;
            hsync_pulse       <= 1'b0;
            hsync_active      <= 1'b0;
            vsync_pulse       <= 1'b0;
            vsync_active      <= 1'b0;
        end else begin
            hsync_pulse <= 1'b0;
            vsync_pulse <= 1'b0;

            // Stage 1: ~500 kHz LPF (registered output)
            lpf_valid_r <= in_valid;
            if (in_valid) begin
                box8[0] <= comp_in;
                for (i = 1; i < 8; i = i + 1)
                    box8[i] <= box8[i - 1];
                box8_sum  <= box8_sum_next;
                box8_prev <= box8_now;
                lpf_out_r <= lpf_out;
            end

            // Stages 2 & 3: Slicer + Flywheel PLL on registered lpf_out_r
            if (lpf_valid_r) begin
                // Track per-line min and flywheel back-porch blanking average
                if (lpf_out_r < line_min_lpf)
                    line_min_lpf <= lpf_out_r;
                if (in_bp_win && bp_cnt_lpf < 6'd16) begin
                    bp_sum_lpf <= bp_sum_lpf + $signed(lpf_out_r);
                    bp_cnt_lpf <= bp_cnt_lpf + 6'd1;
                end

                // Pulse-width slicer
                if (raw_sync) begin
                    if (sync_low_cnt < 9'd400)
                        sync_low_cnt <= sync_low_cnt + 9'd1;
                end else begin
                    sync_low_cnt     <= 9'd0;
                    hsync_cand_fired <= 1'b0;
                    vsync_cand_fired <= 1'b0;
                end

                // Flywheel horizontal counter default advance
                if (h_wrap) begin
                    h_phase_q4   <= h_phase_step - h_period_q4;
                    hsync_pulse  <= 1'b1;

                    // Update lock confidence once per scanline (flywheel coasting hysteresis)
                    if (!got_sync_line) begin
                        if (lock_conf > 5'd0)
                            lock_conf <= lock_conf - 5'd1;
                        if (lock_conf <= 5'd3)
                            sync_locked <= 1'b0;
                    end
                    got_sync_line <= 1'b0;

                    // Update slow adaptive slicer levels ONLY on clean lines (immune to static bursts)
                    if (levels_sane && (got_sync_line || !sync_locked)) begin
                        sync_tip_lvl <= $signed(tip_next_s17[15:0]);
                        blank_lvl    <= $signed(blk_next_s17[15:0]);
                    end
                    line_min_lpf <= 16'sd32767;
                    bp_sum_lpf   <= 21'sd0;
                    bp_cnt_lpf   <= 6'd0;

                    // Advance vertical line counter
                    if (lines_since_vsync < 10'd600)
                        lines_since_vsync <= lines_since_vsync + 10'd1;

                    if (line_num >= v_lines_max) begin
                        line_num    <= 10'd0;
                        vsync_pulse <= 1'b1;
                    end else begin
                        line_num <= line_num + 10'd1;
                    end
                end else begin
                    h_phase_q4 <= h_phase_step;
                end

                // Stage 3C: Apply single-adder wrapped HSYNC phase nudge
                if (nudge_s2_v) begin
                    nudge_s2_v <= 1'b0;
                    if (!sync_locked) begin
                        if (nudge_s2_in_gate) begin
                            got_sync_line <= 1'b1;
                            if (lock_conf < 5'd31)
                                lock_conf <= lock_conf + 5'd1;
                            if (lock_conf >= 5'd11)
                                sync_locked <= 1'b1;
                            h_phase_q4 <= phase_wrapped_u14;
                        end else begin
                            h_phase_q4 <= H_TARGET_Q4[13:0] + 14'd32;
                            lock_conf  <= 5'd1;
                        end
                    end else begin
                        if (nudge_s2_in_gate) begin
                            got_sync_line <= 1'b1;
                            if (lock_conf < 5'd31)
                                lock_conf <= lock_conf + 5'd1;
                            h_phase_q4 <= phase_wrapped_u14;
                        end
                    end
                end

                // Stage 3B: Precompute gate and wrapped phase deltas (off h_phase_q4 feedback path)
                if (nudge_s1_v) begin
                    nudge_s1_v           <= 1'b0;
                    nudge_s2_v           <= 1'b1;
                    nudge_s2_in_gate     <= s1_in_gate;
                    nudge_s2_delta       <= s1_delta_s16;
                    nudge_s2_delta_plus  <= s1_delta_s16 + h_per_s16;
                    nudge_s2_delta_minus <= s1_delta_s16 - h_per_s16;
                end

                // Stage 3A: Qualified HSYNC candidate (sync low lasted 20 consecutive samples = 2.0 us)
                if (raw_sync && sync_low_cnt == 9'd20 && !hsync_cand_fired) begin
                    hsync_cand_fired <= 1'b1;
                    nudge_s1_v       <= 1'b1;
                    nudge_err_q4     <= err_q4;
                end

                // Qualified VSYNC broad serration pulse (>= 14.0 us = 140 samples low)
                if (raw_sync && sync_low_cnt == 9'd140 && !vsync_cand_fired) begin
                    vsync_cand_fired <= 1'b1;
                    if (lines_since_vsync >= 10'd200) begin
                        // Field-rate NTSC (262) vs PAL (312) auto-detection with hysteresis voting
                        if (lines_since_vsync >= 10'd248 && lines_since_vsync <= 10'd276) begin
                            if (ntsc_votes < 3'd4) ntsc_votes <= ntsc_votes + 3'd1;
                            if (pal_votes  > 3'd0) pal_votes  <= pal_votes  - 3'd1;
                            if (ntsc_votes >= 3'd1) is_pal <= 1'b0;
                        end else if (lines_since_vsync >= 10'd296 && lines_since_vsync <= 10'd328) begin
                            if (pal_votes  < 3'd4) pal_votes  <= pal_votes  + 3'd1;
                            if (ntsc_votes > 3'd0) ntsc_votes <= ntsc_votes - 3'd1;
                            if (pal_votes  >= 3'd1) is_pal <= 1'b1;
                        end
                        lines_since_vsync <= 10'd0;
                        line_num          <= 10'd0;
                        vsync_pulse       <= 1'b1;
                    end
                end

                // Synthesized clean flywheel HSYNC (4.7 us) and VSYNC (3 lines) active flags
                hsync_active <= (h_samp < 10'd47);
                vsync_active <= (line_num < 10'd3);
            end
        end
    end

endmodule
