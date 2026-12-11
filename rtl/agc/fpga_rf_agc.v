// =============================================================================
// Stage A — Coarse RF/IF Hardware AGC Controller for HackRF One
// Drives MAX2837 LNA_GAIN {0,8,16,24,32,40 dB} and VGA_GAIN {0..62 dB, step 2}
// live over USB EP0 without interrupting RX streaming.
//
// Control Policy:
//   - Measurement window: 32,768 IQ samples (~1.64 ms @ 20 MSPS)
//   - Metrics:
//       * clip_count : samples with |I| >= 116 or |Q| >= 116
//       * mag_avg    : mean(max(|I|,|Q|) + 0.5*min(|I|,|Q|))  [live digital RSSI]
//   - Fast Attack (Overload):
//       * Severe rail-to-rail saturation (>62.5% clip in fast 2,048-sample sub-window):
//         rapid -48 dB backoff (VGA down to 16 dB first, then LNA in 8 dB steps,
//         then remaining VGA) so +60 dB near-field overload clears in < 4 ms.
//       * Moderate overload (clip_count > 256 or mag_avg > 88):
//         step down -6 dB VGA (down to 16 dB), then -8 dB LNA, then -6 dB VGA.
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
    parameter integer WINDOW_SHIFT      = 15,      // 32,768 IQ samples (~1.64 ms @ 20 MSPS)
    parameter integer CLIP_THRESH       = 116,     // |I| >= 116 or |Q| >= 116
    parameter integer CLIP_COUNT_TRIG   = 256,     // > 256 clips (> 0.78%)
    parameter integer FAST_SUBWIN_LEN   = 2048,    // 102 us fast saturation sub-window @ 20 MSPS
    parameter integer FAST_CLIP_TRIG    = 1280,    // > 62.5% clipping -> rapid saturation backoff
    parameter integer MAG_HIGH_THRESH   = 88,      // High envelope threshold
    parameter integer MAG_LOW_THRESH    = 32,      // Weak envelope threshold
    parameter integer DECAY_WINDOWS     = 3,       // 3 consecutive weak windows (~5 ms)
    parameter integer COOLDOWN_CYCLES   = 120_000, // 2.0 ms @ 60 MHz after EP0 commit
    parameter [5:0]   INIT_LNA_DB       = 6'd24,   // {0, 8, 16, 24, 32, 40}
    parameter [5:0]   INIT_VGA_DB       = 6'd20    // 0..62 step 2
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
    reg [WINDOW_SHIFT+8:0] mag_acc;
    reg [2:0]  weak_streak;
    reg [19:0] cooldown_cnt;

    // Stage 1 Pipeline Register: |I|, |Q|, clip flag, and L1 envelope approximation
    wire [7:0] abs_i = iq_i[7] ? (~iq_i + 8'd1) : iq_i;
    wire [7:0] abs_q = iq_q[7] ? (~iq_q + 8'd1) : iq_q;
    wire       is_clip_c = (abs_i >= CLIP_THRESH[7:0]) || (abs_q >= CLIP_THRESH[7:0]);
    wire [7:0] max_iq = (abs_i >= abs_q) ? abs_i : abs_q;
    wire [7:0] min_iq = (abs_i >= abs_q) ? abs_q : abs_i;
    wire [8:0] env_mag_c = {1'b0, max_iq} + {2'b00, min_iq[7:1]};

    reg        s1_valid;
    reg        s1_clip;
    reg [8:0]  s1_env;

    // Stage 2 Accumulator Next Values (from registered s1_*)
    wire [15:0] clip_next = clip_acc + {15'd0, s1_clip};
    wire [WINDOW_SHIFT+8:0] mag_next = mag_acc + {{WINDOW_SHIFT{1'b0}}, s1_env};
    wire [8:0]  mag_avg_full = mag_next[WINDOW_SHIFT+8 : WINDOW_SHIFT];
    wire [7:0]  mag_avg_now  = mag_avg_full[8] ? 8'd255 : mag_avg_full[7:0];

    // Registered window snapshot for ST_EVAL (breaks long accumulator -> policy LUT chain)
    reg        eval_rapid;
    reg [7:0]  eval_mag_avg;
    reg [15:0] eval_clip_cnt;

    // 3-stage pipelined precomputation for rapid (-48 dB) backoff (settles in 3 cycles << 2048-sample sub-window):
    // Strictly obeys: reduce VGA down to 16 dB first, then LNA in 8 dB steps, then remaining VGA.
    // Ensures even a full +60 dB saturation step from max gain clears in <= 2 commits (< 2.5 ms).
    reg [5:0] r1_lna, r1_vga, r1_rem;
    reg [5:0] r2_lna, r2_vga, r2_rem;
    reg [5:0] rapid_lna, rapid_vga;

    wire [6:0] r1_rem_sub    = 7'd64 - {1'b0, vga_gain_db};
    wire [5:0] r2_rem_floor8 = {r1_rem[5:3], 3'b000};
    wire [5:0] r2_lna_cut    = (r2_rem_floor8 > r1_lna) ? r1_lna : r2_rem_floor8;
    wire [5:0] r3_rem_even   = {r2_rem[5:1], 1'b0};
    wire [5:0] r3_vga_cut    = (r3_rem_even > r2_vga) ? r2_vga : r3_rem_even;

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
            mag_acc         <= {(WINDOW_SHIFT+9){1'b0}};
            s1_valid        <= 1'b0;
            s1_clip         <= 1'b0;
            s1_env          <= 9'd0;
            eval_rapid      <= 1'b0;
            eval_mag_avg    <= 8'd0;
            eval_clip_cnt   <= 16'd0;
            r1_lna          <= INIT_LNA_DB;
            r1_vga          <= INIT_VGA_DB;
            r1_rem          <= 6'd48;
            r2_lna          <= INIT_LNA_DB;
            r2_vga          <= INIT_VGA_DB;
            r2_rem          <= 6'd48;
            rapid_lna       <= 6'd0;
            rapid_vga       <= 6'd0;
            weak_streak     <= 3'd0;
            cooldown_cnt    <= 20'd0;
            gain_update_req <= 1'b0;
            lna_gain_db     <= INIT_LNA_DB;
            vga_gain_db     <= INIT_VGA_DB;
            rssi_mag_avg    <= 8'd0;
            last_clip_count <= 16'd0;
            overload_flag   <= 1'b0;
        end else begin
            // Stage 1 pipeline register (always captures incoming IQ envelope)
            s1_valid <= iq_valid;
            if (iq_valid) begin
                s1_clip <= is_clip_c;
                s1_env  <= env_mag_c;
            end

            // 3-stage pipelined precomputation of rapid -48 dB backoff target
            r1_lna    <= lna_gain_db;
            r1_vga    <= (vga_gain_db > 6'd16) ? 6'd16 : vga_gain_db;
            r1_rem    <= (vga_gain_db > 6'd16) ? r1_rem_sub[5:0] : 6'd48;
            r2_lna    <= r1_lna - r2_lna_cut;
            r2_rem    <= r1_rem - r2_lna_cut;
            r2_vga    <= r1_vga;
            rapid_lna <= r2_lna;
            rapid_vga <= r2_vga - r3_vga_cut;

            case (state)
                ST_MEASURE: begin
                    gain_update_req <= 1'b0;
                    if (s1_valid) begin
                        // Fast rail-to-rail overload check at FAST_SUBWIN_LEN (~102 us)
                        if (sample_cnt == (FAST_SUBWIN_LEN - 1) && clip_next >= FAST_CLIP_TRIG[15:0]) begin
                            eval_rapid    <= 1'b1;
                            eval_mag_avg  <= 8'd192;
                            eval_clip_cnt <= clip_next;
                            sample_cnt    <= {WINDOW_SHIFT{1'b0}};
                            clip_acc      <= 16'd0;
                            mag_acc       <= {(WINDOW_SHIFT+9){1'b0}};
                            state         <= ST_EVAL;
                        end else if (sample_cnt == (WINDOW_SAMPLES - 1)) begin
                            eval_rapid    <= 1'b0;
                            eval_mag_avg  <= mag_avg_now;
                            eval_clip_cnt <= clip_next;
                            sample_cnt    <= {WINDOW_SHIFT{1'b0}};
                            clip_acc      <= 16'd0;
                            mag_acc       <= {(WINDOW_SHIFT+9){1'b0}};
                            state         <= ST_EVAL;
                        end else begin
                            sample_cnt <= sample_cnt + {{(WINDOW_SHIFT-1){1'b0}}, 1'b1};
                            clip_acc   <= clip_next;
                            mag_acc    <= mag_next;
                        end
                    end
                end

                ST_EVAL: begin
                    // 1-cycle gain policy evaluation on registered window snapshot (clean >100 MHz timing)
                    rssi_mag_avg    <= eval_mag_avg;
                    last_clip_count <= eval_clip_cnt;

                    if (eval_rapid) begin
                        overload_flag <= 1'b1;
                        weak_streak   <= 3'd0;
                        if (rapid_lna != lna_gain_db || rapid_vga != vga_gain_db) begin
                            lna_gain_db     <= rapid_lna;
                            vga_gain_db     <= rapid_vga;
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
                        cooldown_cnt <= 20'd0;
                        sample_cnt   <= {WINDOW_SHIFT{1'b0}};
                        clip_acc     <= 16'd0;
                        mag_acc      <= {(WINDOW_SHIFT+9){1'b0}};
                        state        <= ST_MEASURE;
                    end else begin
                        cooldown_cnt <= cooldown_cnt + 20'd1;
                    end
                end

                default: state <= ST_MEASURE;
            endcase
        end
    end

endmodule
