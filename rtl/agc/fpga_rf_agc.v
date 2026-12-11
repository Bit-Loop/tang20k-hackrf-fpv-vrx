// =============================================================================
// Stage A — Coarse RF/IF Hardware AGC Controller for HackRF One
// Drives MAX2837 LNA_GAIN {0,8,16,24,32,40 dB} and VGA_GAIN {0..62 dB, step 2}
// live over USB EP0 without interrupting RX streaming.
//
// Control Policy:
//   - Measurement window: 32,768 IQ samples (~1.64 ms @ 20 MSPS)
//   - Rolling 2,048-sample (~102 us) dual-axis ADC rail occupancy sub-window:
//       * Counts both_rail = (|I| >= 126) && (|Q| >= 126) every 2,048 samples
//         continuously across the entire measurement window (zero phase blindspot).
//       * Distinguishes mild +0.5..+7 dB clipping (both_rail < 47% -> gentle
//         -6/-8 dB moderate attack, ZERO false -48 dB video blackout!) from
//         heavy/extreme near-field overload:
//           - Heavy (>= 47% both-rail): -32 dB fast backoff
//           - Extreme (>= 80% both-rail): -48 dB rapid backoff
//         Clears even a +60 dB near-field step arriving at ANY window phase in < 4 ms.
//   - Strict Overload Staging Priority:
//       * Reduce VGA_GAIN down to 16 dB FIRST, then step LNA_GAIN down in 8 dB
//         increments; NEVER reduce VGA below 16 dB while LNA > 0 dB.
//   - Slow Decay (Weak Signal, Friis NF priority):
//       * clip_count == 0 and mag_avg < 32 for 3 consecutive windows (~5 ms):
//         ramp LNA up to 32 dB BEFORE raising VGA above 20 dB; reserve LNA=40 dB
//         and high VGA for deep fade.
//   - Deadband & Cooldown:
//       * Hold gain rock-steady when 32 <= mag_avg <= 88 and clip_count <= 256.
//       * Enforce >= 2 ms cooldown after every EP0 gain commit ack.
// =============================================================================
`timescale 1ns / 1ps

module fpga_rf_agc #(
    parameter integer WINDOW_SHIFT          = 15,      // 32,768 IQ samples (~1.64 ms @ 20 MSPS)
    parameter integer CLIP_THRESH           = 116,     // |I| >= 116 or |Q| >= 116
    parameter integer RAIL_THRESH           = 126,     // Dual-axis rail-pegged threshold
    parameter integer CLIP_COUNT_TRIG       = 256,     // > 256 clips (> 0.78%)
    parameter integer FAST_RAIL_HEAVY_TRIG  = 960,     // >= 47% both-rail in 2,048 sub-window (-32 dB)
    parameter integer FAST_RAIL_EXTREME_TRIG= 1640,    // >= 80% both-rail in 2,048 sub-window (-48 dB)
    parameter integer MAG_HIGH_THRESH       = 88,      // High envelope threshold
    parameter integer MAG_LOW_THRESH        = 32,      // Weak envelope threshold
    parameter integer DECAY_WINDOWS         = 3,       // 3 consecutive weak windows (~5 ms)
    parameter integer COOLDOWN_CYCLES       = 120_000, // 2.0 ms @ 60 MHz after EP0 commit
    parameter [5:0]   INIT_LNA_DB           = 6'd24,   // {0, 8, 16, 24, 32, 40}
    parameter [5:0]   INIT_VGA_DB           = 6'd20    // 0..62 step 2
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              iq_valid,
    input  wire signed [7:0] iq_i,
    input  wire signed [7:0] iq_q,

    // Handshake with USB Host EP0 Controller
    input  wire              gain_commit_ack,
    output reg               gain_update_req,
    output reg  [5:0]        lna_gain_db,
    output reg  [5:0]        vga_gain_db,

    // Live Digital RSSI & Clip Telemetry
    output reg  [7:0]        rssi_mag_avg,
    output reg  [15:0]       last_clip_count,
    output reg               overload_flag
);
    localparam integer WINDOW_SAMPLES = (1 << WINDOW_SHIFT);

    localparam [1:0] ST_MEASURE  = 2'd0;
    localparam [1:0] ST_EVAL     = 2'd1;
    localparam [1:0] ST_WAIT_ACK = 2'd2;
    localparam [1:0] ST_COOLDOWN = 2'd3;

    reg [1:0]  state;
    reg [WINDOW_SHIFT-1:0] sample_cnt;
    reg [15:0] clip_acc;
    reg [11:0] subwin_rail_acc;
    reg [WINDOW_SHIFT+8:0] mag_acc;
    reg [2:0]  weak_streak;
    reg [19:0] cooldown_cnt;

    // Stage 1 Pipeline Register: |I|, |Q|, clip flag, both-rail flag, and L1 envelope approximation
    wire [7:0] abs_i          = iq_i[7] ? (~iq_i + 8'd1) : iq_i;
    wire [7:0] abs_q          = iq_q[7] ? (~iq_q + 8'd1) : iq_q;
    wire       is_clip_c      = (abs_i >= CLIP_THRESH[7:0]) || (abs_q >= CLIP_THRESH[7:0]);
    wire       is_both_rail_c = (abs_i >= RAIL_THRESH[7:0]) && (abs_q >= RAIL_THRESH[7:0]);
    wire [7:0] max_iq         = (abs_i >= abs_q) ? abs_i : abs_q;
    wire [7:0] min_iq         = (abs_i >= abs_q) ? abs_q : abs_i;
    wire [8:0] env_mag_c      = {1'b0, max_iq} + {2'b00, min_iq[7:1]};

    reg        s1_valid;
    reg        s1_clip;
    reg        s1_both_rail;
    reg [8:0]  s1_env;

    // Stage 2 Accumulator Next Values (from registered s1_*)
    wire [15:0] clip_next    = clip_acc + {15'd0, s1_clip};
    wire [11:0] rail_next    = subwin_rail_acc + {11'd0, s1_both_rail};
    wire [WINDOW_SHIFT+8:0] mag_next = mag_acc + {{WINDOW_SHIFT{1'b0}}, s1_env};
    wire [8:0]  mag_avg_full = mag_next[WINDOW_SHIFT+8 : WINDOW_SHIFT];
    wire [7:0]  mag_avg_now  = mag_avg_full[8] ? 8'd255 : mag_avg_full[7:0];

    // Registered window snapshot for ST_EVAL
    // eval_rapid_tier: 0 = normal window, 1 = heavy (-32 dB), 2 = extreme (-48 dB)
    reg [1:0]  eval_rapid_tier;
    reg [7:0]  eval_mag_avg;
    reg [15:0] eval_clip_cnt;

    // =========================================================================
    // 3-Stage Pipelined Precomputation for Tiered Rapid Backoff (-32 dB & -48 dB)
    // Strictly obeys: VGA down to 16 dB FIRST -> LNA in 8 dB steps -> remaining VGA
    // (VGA NEVER drops below 16 dB while LNA > 0 dB!)
    // =========================================================================
    wire [5:0] vga_above16 = (vga_gain_db > 6'd16) ? (vga_gain_db - 6'd16) : 6'd0;

    // Tier 1 (-32 dB) pipeline
    reg [5:0] t32_s1_lna, t32_s1_vga, t32_s1_rem;
    reg [5:0] t32_s2_lna, t32_s2_vga, t32_s2_rem;
    reg [5:0] rapid32_lna, rapid32_vga;

    wire [5:0] t32_vcut1    = (vga_above16 >= 6'd32) ? 6'd32 : vga_above16;
    wire [6:0] t32_rem_c8   = (t32_s1_rem == 6'd0) ? 7'd0 : (({1'b0, t32_s1_rem} + 7'd7) & 7'h78);
    wire [5:0] t32_lna_cut  = (t32_rem_c8 > {1'b0, t32_s1_lna}) ? t32_s1_lna : t32_rem_c8[5:0];
    wire [5:0] t32_vcut2    = (t32_s2_lna == 6'd0) ?
                              ((t32_s2_rem > t32_s2_vga) ? t32_s2_vga : {t32_s2_rem[5:1], 1'b0}) : 6'd0;

    // Tier 2 (-48 dB) pipeline
    reg [5:0] t48_s1_lna, t48_s1_vga, t48_s1_rem;
    reg [5:0] t48_s2_lna, t48_s2_vga, t48_s2_rem;
    reg [5:0] rapid48_lna, rapid48_vga;

    wire [5:0] t48_vcut1    = (vga_above16 >= 6'd48) ? 6'd48 : vga_above16;
    wire [6:0] t48_rem_c8   = (t48_s1_rem == 6'd0) ? 7'd0 : (({1'b0, t48_s1_rem} + 7'd7) & 7'h78);
    wire [5:0] t48_lna_cut  = (t48_rem_c8 > {1'b0, t48_s1_lna}) ? t48_s1_lna : t48_rem_c8[5:0];
    wire [5:0] t48_vcut2    = (t48_s2_lna == 6'd0) ?
                              ((t48_s2_rem > t48_s2_vga) ? t48_s2_vga : {t48_s2_rem[5:1], 1'b0}) : 6'd0;

    // Next-gain computation for moderate overload (-6 dB VGA down to 16, then -8 dB LNA, then -6 dB VGA)
    reg [5:0] mod_lna;
    reg [5:0] mod_vga;
    always @(*) begin
        mod_lna = lna_gain_db;
        mod_vga = vga_gain_db;
        if (vga_gain_db > 6'd16) begin
            mod_vga = (vga_gain_db >= 6'd22) ? (vga_gain_db - 6'd6) : 6'd16;
        end else if (lna_gain_db >= 6'd8) begin
            mod_lna = lna_gain_db - 6'd8;
        end else if (vga_gain_db >= 6'd6) begin
            mod_vga = vga_gain_db - 6'd6;
        end else begin
            mod_vga = 6'd0;
        end
    end

    // Next-gain computation for slow decay (Friis NF LNA-first up to 32 dB before VGA > 20 dB)
    reg [5:0] inc_lna;
    reg [5:0] inc_vga;
    reg [5:0] vga_step;
    always @(*) begin
        inc_lna  = lna_gain_db;
        inc_vga  = vga_gain_db;
        vga_step = (eval_mag_avg < 8'd14) ? 6'd6 :
                   (eval_mag_avg < 8'd24) ? 6'd4 : 6'd2;

        if (lna_gain_db < 6'd32) begin
            // Friis NF priority: raise LNA to 32 dB first
            inc_lna = lna_gain_db + 6'd8;
        end else if (vga_gain_db < 6'd20) begin
            // Raise VGA to nominal 20 dB
            inc_vga = (vga_gain_db + vga_step > 6'd20) ? 6'd20 : (vga_gain_db + vga_step);
        end else if (lna_gain_db < 6'd40 && (eval_mag_avg < 8'd20 || vga_gain_db >= 6'd40)) begin
            // Reserve LNA = 40 dB for deep fade
            inc_lna = 6'd40;
        end else if (vga_gain_db < 6'd62) begin
            inc_vga = (vga_gain_db + vga_step > 6'd62) ? 6'd62 : (vga_gain_db + vga_step);
        end else if (lna_gain_db < 6'd40) begin
            inc_lna = 6'd40;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state           <= ST_MEASURE;
            sample_cnt      <= {WINDOW_SHIFT{1'b0}};
            clip_acc        <= 16'd0;
            subwin_rail_acc <= 12'd0;
            mag_acc         <= {(WINDOW_SHIFT+9){1'b0}};
            s1_valid        <= 1'b0;
            s1_clip         <= 1'b0;
            s1_both_rail    <= 1'b0;
            s1_env          <= 9'd0;
            eval_rapid_tier <= 2'd0;
            eval_mag_avg    <= 8'd0;
            eval_clip_cnt   <= 16'd0;
            t32_s1_lna      <= INIT_LNA_DB; t32_s1_vga <= INIT_VGA_DB; t32_s1_rem <= 6'd0;
            t32_s2_lna      <= INIT_LNA_DB; t32_s2_vga <= INIT_VGA_DB; t32_s2_rem <= 6'd0;
            rapid32_lna     <= 6'd0;        rapid32_vga <= 6'd0;
            t48_s1_lna      <= INIT_LNA_DB; t48_s1_vga <= INIT_VGA_DB; t48_s1_rem <= 6'd0;
            t48_s2_lna      <= INIT_LNA_DB; t48_s2_vga <= INIT_VGA_DB; t48_s2_rem <= 6'd0;
            rapid48_lna     <= 6'd0;        rapid48_vga <= 6'd0;
            weak_streak     <= 3'd0;
            cooldown_cnt    <= 20'd0;
            gain_update_req <= 1'b0;
            lna_gain_db     <= INIT_LNA_DB;
            vga_gain_db     <= INIT_VGA_DB;
            rssi_mag_avg    <= 8'd0;
            last_clip_count <= 16'd0;
            overload_flag   <= 1'b0;
        end else begin
            // Stage 1 pipeline register (always captures incoming IQ envelope & dual-rail flags)
            s1_valid <= iq_valid;
            if (iq_valid) begin
                s1_clip      <= is_clip_c;
                s1_both_rail <= is_both_rail_c;
                s1_env       <= env_mag_c;
            end

            // 3-stage pipelined precomputation of -32 dB & -48 dB rapid backoff targets
            t32_s1_lna  <= lna_gain_db;
            t32_s1_vga  <= vga_gain_db - t32_vcut1;
            t32_s1_rem  <= 6'd32 - t32_vcut1;
            t32_s2_lna  <= t32_s1_lna - t32_lna_cut;
            t32_s2_vga  <= t32_s1_vga;
            t32_s2_rem  <= (t32_lna_cut >= t32_s1_rem) ? 6'd0 : (t32_s1_rem - t32_lna_cut);
            rapid32_lna <= t32_s2_lna;
            rapid32_vga <= t32_s2_vga - t32_vcut2;

            t48_s1_lna  <= lna_gain_db;
            t48_s1_vga  <= vga_gain_db - t48_vcut1;
            t48_s1_rem  <= 6'd48 - t48_vcut1;
            t48_s2_lna  <= t48_s1_lna - t48_lna_cut;
            t48_s2_vga  <= t48_s1_vga;
            t48_s2_rem  <= (t48_lna_cut >= t48_s1_rem) ? 6'd0 : (t48_s1_rem - t48_lna_cut);
            rapid48_lna <= t48_s2_lna;
            rapid48_vga <= t48_s2_vga - t48_vcut2;

            case (state)
                ST_MEASURE: begin
                    gain_update_req <= 1'b0;
                    if (s1_valid) begin
                        // Continuous rolling 2,048-sample dual-axis rail saturation detector
                        // (runs every 102 us across the ENTIRE window -> zero phase blindspot!)
                        if (sample_cnt[10:0] == 11'd2047 && rail_next >= FAST_RAIL_EXTREME_TRIG[11:0]) begin
                            eval_rapid_tier <= 2'd2;
                            eval_mag_avg    <= 8'd192;
                            eval_clip_cnt   <= clip_next;
                            sample_cnt      <= {WINDOW_SHIFT{1'b0}};
                            clip_acc        <= 16'd0;
                            subwin_rail_acc <= 12'd0;
                            mag_acc         <= {(WINDOW_SHIFT+9){1'b0}};
                            state           <= ST_EVAL;
                        end else if (sample_cnt[10:0] == 11'd2047 && rail_next >= FAST_RAIL_HEAVY_TRIG[11:0]) begin
                            eval_rapid_tier <= 2'd1;
                            eval_mag_avg    <= 8'd180;
                            eval_clip_cnt   <= clip_next;
                            sample_cnt      <= {WINDOW_SHIFT{1'b0}};
                            clip_acc        <= 16'd0;
                            subwin_rail_acc <= 12'd0;
                            mag_acc         <= {(WINDOW_SHIFT+9){1'b0}};
                            state           <= ST_EVAL;
                        end else if (sample_cnt == (WINDOW_SAMPLES - 1)) begin
                            eval_rapid_tier <= 2'd0;
                            eval_mag_avg    <= mag_avg_now;
                            eval_clip_cnt   <= clip_next;
                            sample_cnt      <= {WINDOW_SHIFT{1'b0}};
                            clip_acc        <= 16'd0;
                            subwin_rail_acc <= 12'd0;
                            mag_acc         <= {(WINDOW_SHIFT+9){1'b0}};
                            state           <= ST_EVAL;
                        end else begin
                            sample_cnt      <= sample_cnt + {{(WINDOW_SHIFT-1){1'b0}}, 1'b1};
                            clip_acc        <= clip_next;
                            subwin_rail_acc <= (sample_cnt[10:0] == 11'd2047) ? 12'd0 : rail_next;
                            mag_acc         <= mag_next;
                        end
                    end
                end

                ST_EVAL: begin
                    rssi_mag_avg    <= eval_mag_avg;
                    last_clip_count <= eval_clip_cnt;

                    if (eval_rapid_tier == 2'd2) begin
                        overload_flag <= 1'b1;
                        weak_streak   <= 3'd0;
                        if (rapid48_lna != lna_gain_db || rapid48_vga != vga_gain_db) begin
                            lna_gain_db     <= rapid48_lna;
                            vga_gain_db     <= rapid48_vga;
                            gain_update_req <= 1'b1;
                            state           <= ST_WAIT_ACK;
                        end else begin
                            state <= ST_MEASURE;
                        end
                    end else if (eval_rapid_tier == 2'd1) begin
                        overload_flag <= 1'b1;
                        weak_streak   <= 3'd0;
                        if (rapid32_lna != lna_gain_db || rapid32_vga != vga_gain_db) begin
                            lna_gain_db     <= rapid32_lna;
                            vga_gain_db     <= rapid32_vga;
                            gain_update_req <= 1'b1;
                            state           <= ST_WAIT_ACK;
                        end else begin
                            state <= ST_MEASURE;
                        end
                    end else if (eval_clip_cnt > CLIP_COUNT_TRIG[15:0] || eval_mag_avg > MAG_HIGH_THRESH[7:0]) begin
                        overload_flag <= 1'b1;
                        weak_streak   <= 3'd0;
                        if (mod_lna != lna_gain_db || mod_vga != vga_gain_db) begin
                            lna_gain_db     <= mod_lna;
                            vga_gain_db     <= mod_vga;
                            gain_update_req <= 1'b1;
                            state           <= ST_WAIT_ACK;
                        end else begin
                            state <= ST_MEASURE;
                        end
                    end else if (eval_clip_cnt == 16'd0 && eval_mag_avg < MAG_LOW_THRESH[7:0]) begin
                        overload_flag <= 1'b0;
                        if (weak_streak >= (DECAY_WINDOWS - 1)) begin
                            weak_streak <= 3'd0;
                            if (inc_lna != lna_gain_db || inc_vga != vga_gain_db) begin
                                lna_gain_db     <= inc_lna;
                                vga_gain_db     <= inc_vga;
                                gain_update_req <= 1'b1;
                                state           <= ST_WAIT_ACK;
                            end else begin
                                state <= ST_MEASURE;
                            end
                        end else begin
                            weak_streak <= weak_streak + 3'd1;
                            state       <= ST_MEASURE;
                        end
                    end else begin
                        overload_flag <= 1'b0;
                        weak_streak   <= 3'd0;
                        state         <= ST_MEASURE;
                    end
                end

                ST_WAIT_ACK: begin
                    if (gain_commit_ack) begin
                        gain_update_req <= 1'b0;
                        cooldown_cnt    <= 20'd0;
                        state           <= ST_COOLDOWN;
                    end
                end

                ST_COOLDOWN: begin
                    gain_update_req <= 1'b0;
                    if (cooldown_cnt >= (COOLDOWN_CYCLES - 1)) begin
                        cooldown_cnt    <= 20'd0;
                        sample_cnt      <= {WINDOW_SHIFT{1'b0}};
                        clip_acc        <= 16'd0;
                        subwin_rail_acc <= 12'd0;
                        mag_acc         <= {(WINDOW_SHIFT+9){1'b0}};
                        state           <= ST_MEASURE;
                    end else begin
                        cooldown_cnt <= cooldown_cnt + 20'd1;
                    end
                end

                default: state <= ST_MEASURE;
            endcase
        end
    end

endmodule
