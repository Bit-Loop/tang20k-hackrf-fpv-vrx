// =============================================================================
// Stage B — Fine Baseband Composite Video AGC & DC Pedestal Clamp
// Runs on 10 MSPS demodulated composite baseband video.
//
// Operation:
//   1. Noise-immune 16-sample moving average tracks horizontal sync-tip minimum
//      (V_sync = -40 IRE) across every scanline without impulse-noise bias.
//   2. Detects HSYNC rising edge and gates a 16-sample back-porch pedestal
//      tracker (V_blank = 0 IRE) dead center of the 4.7 us back porch.
//   3. Computes exact Q2.14 scaling gain = round(102 * 16384 / (V_blank - V_sync))
//      via a compact 22-cycle iterative integer divider once per scanline so
//      40 IRE sync depth maps to 102 counts and 100 IRE peak white maps to 255.
//   4. Subtracts V_blank (removing residual AFC carrier offset) and scales via
//      a single Gowin 18x18 hardware multiplier, clamping active luma to [0..255].
// =============================================================================
`timescale 1ns / 1ps

module video_sync_agc #(
    parameter integer LINE_SAMPLES_NOM = 636  // 10 MSPS nominal scanline length (NTSC=636, PAL=640)
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               in_valid,
    input  wire signed [15:0] video_in,

    output reg                out_valid,
    output reg  [7:0]         luma_out,
    output reg  signed [15:0] comp_norm_out,
    output reg  signed [15:0] v_sync_est,
    output reg  signed [15:0] v_blank_est,
    output reg  [15:0]        gain_q8_out
);
    // 102 * 2^14 = 1,671,168 (maps sync_depth = 40 IRE -> 102 counts, 100 IRE -> 255 counts)
    localparam [21:0] GAIN_NUM_Q14 = 22'd1_671_168;

    // -------------------------------------------------------------------------
    // 16-Sample Moving Average Boxcar (for noise-hardened sync-tip tracking)
    // -------------------------------------------------------------------------
    reg signed [15:0] box_delay [0:15];
    reg signed [20:0] box_sum;
    integer i;

    wire signed [20:0] vin_s21      = video_in;
    wire signed [20:0] vold_s21     = box_delay[15];
    wire signed [20:0] box_sum_next = box_sum + vin_s21 - vold_s21;
    // Registered boxcar average (isolates 21-bit adder from line min/max & back-porch comparators)
    wire signed [15:0] v_box16      = $signed(box_sum[19:4]);

    // -------------------------------------------------------------------------
    // Per-Line Sync-Tip Min, Max, & Gated Back-Porch Blanking Tracker
    // -------------------------------------------------------------------------
    reg [9:0]         line_cnt;
    reg               seeded;
    reg               line_end_d1;
    reg signed [15:0] line_min;
    reg signed [15:0] line_max;
    reg signed [15:0] prev_min;
    reg signed [15:0] prev_max;
    reg signed [16:0] sync_lo_thr_r;
    reg signed [16:0] sync_hi_thr_r;

    localparam [1:0] BP_WAIT_SYNC = 2'd0;
    localparam [1:0] BP_IN_SYNC   = 2'd1;
    localparam [1:0] BP_DELAY     = 2'd2;
    localparam [1:0] BP_AVG       = 2'd3;

    reg [1:0]         bp_state;
    reg [5:0]         bp_timer;
    reg signed [20:0] bp_acc;
    reg signed [15:0] line_blank;
    reg               line_blank_valid;

    // Pure signed extension & thresholds (updated once per scanline via line_end_d1)
    wire signed [16:0] prev_min_s17 = prev_min;
    wire signed [16:0] prev_max_s17 = prev_max;
    wire signed [16:0] prev_span    = prev_max_s17 - prev_min_s17;
    wire signed [16:0] v_box16_s17  = v_box16;

    // -------------------------------------------------------------------------
    // 22-Cycle Iterative Restoring Divider: target_gain_q14 = 1,671,168 / depth
    // -------------------------------------------------------------------------
    reg        div_busy;
    reg [4:0]  div_step;
    reg [21:0] div_rem;
    reg [21:0] div_num;
    reg [15:0] div_den;
    reg [15:0] div_quot;
    reg [15:0] gain_q14;

    wire [21:0] div_rem_shift = {div_rem[20:0], div_num[21]};
    wire        div_ge        = (div_rem_shift >= {6'd0, div_den});
    wire [15:0] div_quot_fin  = div_ge ? {div_quot[14:0], 1'b1} : {div_quot[14:0], 1'b0};

    reg        div_start;
    reg [15:0] div_den_in;

    // -------------------------------------------------------------------------
    // Hardware 18x18 Multiplier Datapath (Active Video & Normalized Composite)
    // Stage 0: Register (video_in - v_blank_est) -> Stage 1: MULT18X18 -> Stage 2: Clamp
    // -------------------------------------------------------------------------
    wire signed [16:0] video_in_s17    = video_in;
    wire signed [16:0] v_blank_est_s17 = v_blank_est;
    reg  signed [17:0] mult_a_r;
    reg                mult_a_v;
    wire signed [17:0] mult_b          = $signed({2'b00, gain_q14});
    reg  signed [35:0] mult_p;
    reg                mult_v;

    wire signed [35:0] mult_rnd   = mult_p + 36'sd8192;
    wire signed [21:0] scaled_rnd = $signed(mult_rnd[35:14]);

    // Line-end IIR tracker updates (all strictly signed)
    wire signed [16:0] lmin_s17     = line_min;
    wire signed [16:0] lmax_s17     = line_max;
    wire signed [16:0] vsync_s17    = v_sync_est;
    wire signed [16:0] vblank_s17   = v_blank_est;
    wire signed [16:0] lblank_s17   = line_blank;

    wire signed [16:0] next_sync_w  = seeded ? (vsync_s17 + ((lmin_s17 - vsync_s17) >>> 1))
                                             : lmin_s17;
    wire signed [16:0] blank_cand   = line_blank_valid ? lblank_s17
                                                       : ((lmin_s17 + lmax_s17) >>> 1);
    wire signed [16:0] next_blank_w = seeded ? (line_blank_valid ? (vblank_s17 + ((blank_cand - vblank_s17) >>> 1))
                                                                 : vblank_s17)
                                             : blank_cand;

    // Computed on line_end_d1 directly from registered v_blank_est and v_sync_est
    wire signed [17:0] vblank_s18     = v_blank_est;
    wire signed [17:0] vsync_s18      = v_sync_est;
    wire signed [17:0] depth_raw      = vblank_s18 - vsync_s18;
    wire [15:0]        depth_clamped  = (depth_raw < 18'sd64)    ? 16'd64 :
                                        (depth_raw > 18'sd30000) ? 16'd30000 : depth_raw[15:0];

    wire signed [20:0] bp_acc_final   = bp_acc + vin_s21;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 16; i = i + 1)
                box_delay[i] <= 16'sd0;
            box_sum          <= 21'sd0;
            line_cnt         <= 10'd0;
            seeded           <= 1'b0;
            line_end_d1      <= 1'b0;
            line_min         <= 16'sd32767;
            line_max         <= -16'sd32768;
            prev_min         <= -16'sd4000;
            prev_max         <= 16'sd10000;
            sync_lo_thr_r    <= -17'sd2250;
            sync_hi_thr_r    <= -17'sd500;
            bp_state         <= BP_WAIT_SYNC;
            bp_timer         <= 6'd0;
            bp_acc           <= 21'sd0;
            line_blank       <= 16'sd0;
            line_blank_valid <= 1'b0;
            v_sync_est       <= -16'sd4000;
            v_blank_est      <= 16'sd0;
            gain_q14         <= 16'd418;
            gain_q8_out      <= 16'd7;
            div_busy         <= 1'b0;
            div_step         <= 5'd0;
            div_rem          <= 22'd0;
            div_num          <= 22'd0;
            div_den          <= 16'd4000;
            div_quot         <= 16'd0;
            div_start        <= 1'b0;
            div_den_in       <= 16'd4000;
            mult_a_r         <= 18'sd0;
            mult_a_v         <= 1'b0;
            mult_p           <= 36'sd0;
            mult_v           <= 1'b0;
            out_valid        <= 1'b0;
            luma_out         <= 8'd0;
            comp_norm_out    <= 16'sd0;
        end else begin
            div_start   <= 1'b0;
            line_end_d1 <= 1'b0;

            // Pipeline Stage 0: Register DC-clamped difference before MULT18X18
            mult_a_v <= in_valid;
            if (in_valid) begin
                mult_a_r <= video_in_s17 - v_blank_est_s17;
            end

            // Pipeline Stage 1: 18x18 Hardware Multiply (pure FF -> MULT18X18 -> FF)
            mult_v <= mult_a_v;
            if (mult_a_v) begin
                mult_p <= mult_a_r * mult_b;
            end

            // Pipeline Stage 2: Clamp Active Luma & Output Normalized Composite
            out_valid <= mult_v;
            if (mult_v) begin
                if (scaled_rnd < -22'sd32768)
                    comp_norm_out <= -16'sd32768;
                else if (scaled_rnd > 22'sd32767)
                    comp_norm_out <= 16'sd32767;
                else
                    comp_norm_out <= scaled_rnd[15:0];

                if (scaled_rnd <= 22'sd0)
                    luma_out <= 8'd0;
                else if (scaled_rnd >= 22'sd255)
                    luma_out <= 8'd255;
                else
                    luma_out <= scaled_rnd[7:0];
            end

            // Pipelined post-line-end threshold & divider launch (breaks 4-adder chain)
            if (line_end_d1) begin
                sync_lo_thr_r <= prev_min_s17 + (prev_span >>> 3);
                sync_hi_thr_r <= prev_min_s17 + (prev_span >>> 2);
                div_den_in    <= depth_clamped;
                div_start     <= 1'b1;
            end

            // 22-Cycle Iterative Restoring Divider (runs once per scanline)
            if (div_start) begin
                div_busy <= 1'b1;
                div_step <= 5'd0;
                div_rem  <= 22'd0;
                div_num  <= GAIN_NUM_Q14;
                div_den  <= div_den_in;
                div_quot <= 16'd0;
            end else if (div_busy) begin
                if (div_ge) begin
                    div_rem  <= div_rem_shift - {6'd0, div_den};
                    div_quot <= {div_quot[14:0], 1'b1};
                end else begin
                    div_rem  <= div_rem_shift;
                    div_quot <= {div_quot[14:0], 1'b0};
                end
                div_num <= {div_num[20:0], 1'b0};

                if (div_step == 5'd21) begin
                    div_busy    <= 1'b0;
                    gain_q14    <= (gain_q14 >> 1) + (div_quot_fin >> 1);
                    gain_q8_out <= ((gain_q14 >> 1) + (div_quot_fin >> 1)) >> 6;
                end else begin
                    div_step <= div_step + 5'd1;
                end
            end

            // 10 MSPS Sync-Tip & Gated Back-Porch Blanking Tracking
            if (in_valid) begin
                box_delay[0] <= video_in;
                for (i = 1; i < 16; i = i + 1)
                    box_delay[i] <= box_delay[i - 1];
                box_sum <= box_sum_next;

                // Track per-line min/max of 16-sample boxcar (skip initial 16-sample fill)
                if (line_cnt >= 10'd17 || seeded) begin
                    if (v_box16 < line_min) line_min <= v_box16;
                    if (v_box16 > line_max) line_max <= v_box16;
                end

                // Gated Back-Porch Tracker (uses registered thresholds)
                case (bp_state)
                    BP_WAIT_SYNC: begin
                        if (seeded && (v_box16_s17 <= sync_lo_thr_r)) begin
                            bp_timer <= 6'd1;
                            bp_state <= BP_IN_SYNC;
                        end
                    end
                    BP_IN_SYNC: begin
                        if (v_box16_s17 > sync_hi_thr_r) begin
                            if (bp_timer >= 6'd16) begin
                                bp_timer <= 6'd0;
                                bp_state <= BP_DELAY;
                            end else begin
                                bp_state <= BP_WAIT_SYNC;
                            end
                        end else if (bp_timer < 6'd63) begin
                            bp_timer <= bp_timer + 6'd1;
                        end
                    end
                    BP_DELAY: begin
                        if (bp_timer >= 6'd11) begin
                            bp_timer <= 6'd0;
                            bp_acc   <= 21'sd0;
                            bp_state <= BP_AVG;
                        end else begin
                            bp_timer <= bp_timer + 6'd1;
                        end
                    end
                    BP_AVG: begin
                        bp_acc <= bp_acc_final;
                        if (bp_timer == 6'd15) begin
                            line_blank       <= $signed(bp_acc_final[19:4]);
                            line_blank_valid <= 1'b1;
                            bp_state         <= BP_WAIT_SYNC;
                        end else begin
                            bp_timer <= bp_timer + 6'd1;
                        end
                    end
                    default: bp_state <= BP_WAIT_SYNC;
                endcase

                // End of scanline measurement window
                if (line_cnt >= (LINE_SAMPLES_NOM - 1)) begin
                    line_cnt         <= 10'd0;
                    prev_min         <= line_min;
                    prev_max         <= line_max;
                    v_sync_est       <= next_sync_w[15:0];
                    v_blank_est      <= next_blank_w[15:0];
                    seeded           <= 1'b1;
                    line_end_d1      <= 1'b1;
                    line_min         <= 16'sd32767;
                    line_max         <= -16'sd32768;
                    line_blank_valid <= 1'b0;
                end else begin
                    line_cnt <= line_cnt + 10'd1;
                end
            end
        end
    end

endmodule
