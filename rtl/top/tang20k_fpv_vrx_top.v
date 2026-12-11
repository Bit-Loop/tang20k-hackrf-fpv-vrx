// =============================================================================
// tang20k_fpv_vrx_top — Top-Level 5.8 GHz Analog FPV Video Receiver
// Target Board: Sipeed Tang Primer 20K SOM + Dock (Gowin GW2A-LV18PG256C8/I7)
//
// End-to-End Hardware Pipeline (< 0.25 ms glass-to-glass latency):
//   1. Bare-Metal USB 2.0 HS ULPI Host (USB3317 @ 60 MHz) controlling HackRF One
//      in 20 MSPS SDR RX mode with -2.5 MHz (-Fs/8) zero-IF LO offset.
//   2. Dual-Clock 1024x16 BSRAM Elastic IQ FIFO smoothing 512-byte bulk bursts
//      into a steady 20.0 MSPS IQ stream (~6-13 us elastic buffering).
//   3. Dual-Loop Hardware AGC:
//        - Stage A (fpga_rf_agc): fast-attack / slow-decay Friis-priority RF AGC
//          updating HackRF LNA & VGA gains live over USB EP0 without stalling RX.
//        - Stage B (video_sync_agc): baseband sync-tip & back-porch DC clamp +
//          40 IRE hardware multiplier normalization.
//   4. Wideband FM Composite Video DSP Demodulator (Zero-IF DC HPF -> -Fs/8
//      complex rotator -> 15-tap RF LPF & 2:1 decimator -> 12-stage CORDIC
//      atan2 -> 9-tap baseband LPF -> 1st-order de-emphasis IIR).
//   5. Noise-Hardened Flywheel Sync Separator (NTSC/PAL auto-detect) + 4-Line
//      Dual-Port BSRAM Ring Buffer Line-Doubler (< 3 scanlines latency).
//   6. Zero-Blue-Screen Free-Running 720x480p60 / 720x576p50 HDMI TX + Live
//      8x8 Bitmap Hardware OSD Overlay via Gowin rPLL + CLKDIV + OSER10 + TLVDS.
// =============================================================================
`timescale 1ns / 1ps

module tang20k_fpv_vrx_top #(
    parameter integer PHY_RST_CYCLES      = 2_700,   // 100 us RESETB @ 27 MHz clk_27m
    parameter integer RESET_HOLD_CYCLES   = 600_000, // 10 ms USB 2.0 T_DRST @ 60 MHz
    parameter integer CHIRP_K_MIN_CYCLES  = 60_000,
    parameter integer CHIRP_SYM_CYCLES    = 3_000,
    parameter integer CHIRP_SE0_CYCLES    = 15_000,
    parameter integer SOF_PERIOD_CYCLES   = 7_500,
    parameter integer BTN_DEBOUNCE_CYCLES = 1_200_000 // 20 ms @ 60 MHz
) (
    input  wire       clk_27m,       // H11: 27.0 MHz crystal clock
    input  wire       rst_n,         // T10: Active-low reset (Dock S0)
    input  wire [3:0] btn_n,         // S1..S4: T3 (CH+), T2 (CH-), D7 (BAND+), C7 (AMP)
    output wire [5:0] led_n,         // Active-low Dock LEDs: L16, L14, N14, N16, A13, C13

    // Microchip USB3317 ULPI PHY (60 MHz)
    input  wire       ulpi_clk,      // T15
    input  wire       ulpi_dir,      // K12
    input  wire       ulpi_nxt,      // K13
    output wire       ulpi_stp,      // K11
    output wire       ulpi_rst,      // F10 (active-low RESETB)
    inout  wire [7:0] ulpi_data,     // G11, H12, J12, H13, T14, R13, P13, R12

    // HDMI Type-A Differential TMDS TX
    output wire       tmds_clk_p,    // G16
    output wire       tmds_clk_n,    // H15
    output wire [2:0] tmds_d_p,      // H14, J15, K14
    output wire [2:0] tmds_d_n       // H16, K16, K15
);

    // =========================================================================
    // 1. HDMI Clock Generation: 27.0 MHz -> rPLL (135.0 MHz) -> CLKDIV (27.0 MHz)
    // =========================================================================
    wire tmds_ser_clk;
    wire pll_lock;
    wire pix_clk;

    rPLL #(
        .FCLKIN           ("27.0"),
        .DYN_IDIV_SEL     ("false"),
        .IDIV_SEL         (0),         // PFD = 27.0 MHz
        .DYN_FBDIV_SEL    ("false"),
        .FBDIV_SEL        (4),         // CLKOUT = 135.0 MHz (5x DDR TMDS bit clock)
        .DYN_ODIV_SEL     ("false"),
        .ODIV_SEL         (4),         // VCO = 540.0 MHz (GW2A-18C range 500-1250 MHz)
        .PSDA_SEL         ("0000"),
        .DYN_DA_EN        ("false"),
        .DUTYDA_SEL       ("1000"),
        .CLKOUT_FT_DIR    (1'b1),
        .CLKOUTP_FT_DIR   (1'b1),
        .CLKOUT_DLY_STEP  (0),
        .CLKOUTP_DLY_STEP (0),
        .CLKFB_SEL        ("internal"),
        .CLKOUT_BYPASS    ("false"),
        .CLKOUTP_BYPASS   ("false"),
        .CLKOUTD_BYPASS   ("false"),
        .DYN_SDIV_SEL     (2),
        .CLKOUTD_SRC      ("CLKOUT"),
        .CLKOUTD3_SRC     ("CLKOUT"),
        .DEVICE           ("GW2A-18C")
    ) u_tmds_pll (
        .CLKOUT  (tmds_ser_clk),
        .LOCK    (pll_lock),
        .CLKOUTP (),
        .CLKOUTD (),
        .CLKOUTD3(),
        .RESET   (~rst_n),
        .RESET_P (1'b0),
        .CLKIN   (clk_27m),
        .CLKFB   (1'b0),
        .FBDSEL  (6'd0),
        .IDSEL   (6'd0),
        .ODSEL   (6'd0),
        .PSDA    (4'd0),
        .DUTYDA  (4'd0),
        .FDLY    (4'd0)
    );

    CLKDIV #(
        .DIV_MODE("5"),
        .GSREN   ("false")
    ) u_pix_clkdiv (
        .HCLKIN (tmds_ser_clk),
        .RESETN (rst_n & pll_lock),
        .CALIB  (1'b0),
        .CLKOUT (pix_clk)
    );

    // Synchronized domain resets (active-high internal sync FFs drive Gowin DFFCE.CLEAR directly without LUT1 invert)
    reg  hdmi_rst_meta_p;
    reg  hdmi_rst_sync_p;
    wire hdmi_rst_n = ~hdmi_rst_sync_p;
    always @(posedge pix_clk or negedge rst_n) begin
        if (!rst_n) begin
            hdmi_rst_meta_p <= 1'b1;
            hdmi_rst_sync_p <= 1'b1;
        end else begin
            hdmi_rst_meta_p <= ~pll_lock;
            hdmi_rst_sync_p <= hdmi_rst_meta_p;
        end
    end

    reg  ulpi_rst_meta_p;
    reg  ulpi_rst_sync_p;
    wire ulpi_rst_n = ~ulpi_rst_sync_p;
    always @(posedge ulpi_clk or negedge rst_n) begin
        if (!rst_n) begin
            ulpi_rst_meta_p <= 1'b1;
            ulpi_rst_sync_p <= 1'b1;
        end else begin
            ulpi_rst_meta_p <= ~ulpi_rst;
            ulpi_rst_sync_p <= ulpi_rst_meta_p;
        end
    end

    // =========================================================================
    // 2. User Button Debouncers (S1: CH+, S2: CH-, S3: BAND+, S4: AMP Toggle)
    // =========================================================================
    reg [3:0]  btn_s1, btn_s2;
    reg [3:0]  btn_clean, btn_clean_d;
    reg [20:0] btn_cnt [0:3];
    integer bi;

    always @(posedge ulpi_clk or negedge ulpi_rst_n) begin
        if (!ulpi_rst_n) begin
            btn_s1      <= 4'hF;
            btn_s2      <= 4'hF;
            btn_clean   <= 4'hF;
            btn_clean_d <= 4'hF;
            for (bi = 0; bi < 4; bi = bi + 1)
                btn_cnt[bi] <= 21'd0;
        end else begin
            btn_s1      <= btn_n;
            btn_s2      <= btn_s1;
            btn_clean_d <= btn_clean;
            for (bi = 0; bi < 4; bi = bi + 1) begin
                if (btn_s2[bi] == btn_clean[bi]) begin
                    btn_cnt[bi] <= 21'd0;
                end else if (btn_cnt[bi] >= (BTN_DEBOUNCE_CYCLES - 1)) begin
                    btn_clean[bi] <= btn_s2[bi];
                    btn_cnt[bi]   <= 21'd0;
                end else begin
                    btn_cnt[bi] <= btn_cnt[bi] + 21'd1;
                end
            end
        end
    end

    // Falling-edge press strobes (buttons are active-low)
    wire [3:0] btn_press = btn_clean_d & ~btn_clean;

    reg [2:0] band_sel;
    reg [2:0] ch_sel;
    reg       amp_enable;
    reg [2:0] committed_band, inflight_band;
    reg [2:0] committed_ch,   inflight_ch;
    reg       committed_amp,  inflight_amp;
    reg       tune_busy;
    reg       amp_busy;
    wire      tune_req_r     = tune_busy;
    wire      amp_req_r      = amp_busy;
    wire      btn_press_tune = btn_press[0] | btn_press[1] | btn_press[2];
    wire      tune_ack;
    wire      amp_ack;
    wire      hs_connected;
    wire      hackrf_ready;
    wire      streaming_active;

    always @(posedge ulpi_clk or negedge ulpi_rst_n) begin
        if (!ulpi_rst_n) begin
            band_sel       <= 3'd0; // Raceband R1 (5658 MHz) default
            ch_sel         <= 3'd0;
            amp_enable     <= 1'b0; // RF 14 dB amp OFF by default
            committed_band <= 3'd0;
            committed_ch   <= 3'd0;
            committed_amp  <= 1'b0;
            inflight_band  <= 3'd0;
            inflight_ch    <= 3'd0;
            inflight_amp   <= 1'b0;
            tune_busy      <= 1'b0;
            amp_busy       <= 1'b0;
        end else begin
            // Always accept user button presses even while an earlier USB EP0 transfer is in flight
            if (btn_press[0]) begin
                // S1: Channel Up
                ch_sel <= ch_sel + 3'd1;
            end else if (btn_press[1]) begin
                // S2: Channel Down
                ch_sel <= ch_sel - 3'd1;
            end else if (btn_press[2]) begin
                // S3: Band Step (0..5: R, F, A, B, E, L)
                band_sel <= (band_sel >= 3'd5) ? 3'd0 : (band_sel + 3'd1);
            end

            if (btn_press[3]) begin
                // S4: RF 14 dB Amp Toggle
                amp_enable <= ~amp_enable;
            end

            // Committed-state tracker guarantees rapid back-to-back presses never desync HackRF from OSD/LEDs
            if (!hackrf_ready) begin
                tune_busy      <= 1'b0;
                amp_busy       <= 1'b0;
                committed_band <= band_sel;
                committed_ch   <= ch_sel;
                committed_amp  <= amp_enable;
            end else begin
                if (tune_ack) begin
                    tune_busy      <= 1'b0;
                    committed_band <= inflight_band;
                    committed_ch   <= inflight_ch;
                end else if (!tune_busy && !btn_press_tune &&
                             ((band_sel != committed_band) || (ch_sel != committed_ch))) begin
                    tune_busy     <= 1'b1;
                    inflight_band <= band_sel;
                    inflight_ch   <= ch_sel;
                end

                if (amp_ack) begin
                    amp_busy      <= 1'b0;
                    committed_amp <= inflight_amp;
                end else if (!amp_busy && !btn_press[3] && (amp_enable != committed_amp)) begin
                    amp_busy     <= 1'b1;
                    inflight_amp <= amp_enable;
                end
            end
        end
    end

    wire [12:0] ch_freq_mhz;
    wire [7:0]  band_ascii;

    fpv_channel_lut u_ch_lut (
        .band_sel    (band_sel),
        .ch_sel      (ch_sel),
        .ch_freq_mhz (ch_freq_mhz),
        .lo_freq_mhz (),
        .lo_freq_hz  (),
        .band_ascii  (band_ascii)
    );

    // =========================================================================
    // 3. Bare-Metal USB 2.0 HS ULPI Host & HackRF One Controller (60 MHz)
    // =========================================================================
    wire [7:0] ulpi_data_o;
    wire       ulpi_data_oe;
    wire [7:0] ulpi_data_i = ulpi_data;
    assign     ulpi_data   = ulpi_data_oe ? ulpi_data_o : 8'hzz;

    wire signed [7:0] usb_iq_i;
    wire signed [7:0] usb_iq_q;
    wire              usb_iq_valid;

    wire [5:0] agc_lna_db;
    wire [5:0] agc_vga_db;
    wire       agc_req;
    wire       agc_ack;

    usb_ulpi_host_hackrf #(
        .PHY_RST_CYCLES     (PHY_RST_CYCLES),
        .RESET_HOLD_CYCLES  (RESET_HOLD_CYCLES),
        .CHIRP_K_MIN_CYCLES (CHIRP_K_MIN_CYCLES),
        .CHIRP_SYM_CYCLES   (CHIRP_SYM_CYCLES),
        .CHIRP_SE0_CYCLES   (CHIRP_SE0_CYCLES),
        .SOF_PERIOD_CYCLES  (SOF_PERIOD_CYCLES)
    ) u_usb_host (
        .ref_clk          (clk_27m),
        .ulpi_clk         (ulpi_clk),
        .rst_n            (rst_n),
        .ulpi_rst         (ulpi_rst),
        .ulpi_dir         (ulpi_dir),
        .ulpi_nxt         (ulpi_nxt),
        .ulpi_stp         (ulpi_stp),
        .ulpi_data_i      (ulpi_data_i),
        .ulpi_data_o      (ulpi_data_o),
        .ulpi_data_oe     (ulpi_data_oe),
        .ch_freq_mhz      (ch_freq_mhz),
        .tune_req         (tune_req_r),
        .tune_ack         (tune_ack),
        .amp_enable       (amp_enable),
        .amp_req          (amp_req_r),
        .amp_ack          (amp_ack),
        .agc_lna_db       (agc_lna_db),
        .agc_vga_db       (agc_vga_db),
        .agc_req          (agc_req),
        .agc_ack          (agc_ack),
        .iq_i             (usb_iq_i),
        .iq_q             (usb_iq_q),
        .iq_valid         (usb_iq_valid),
        .hs_connected     (hs_connected),
        .hackrf_ready     (hackrf_ready),
        .streaming_active (streaming_active),
        .rx_pkt_count     (),
        .sof_count        ()
    );

    // =========================================================================
    // 4. Elastic BSRAM IQ FIFO (1024x16) & 20 MSPS Pacing Controller
    // =========================================================================
    wire [15:0] fifo_rd_data;
    wire        fifo_rd_valid;
    wire        fifo_rd_empty;
    wire [10:0] fifo_rd_level;
    reg         fifo_high_water;
    reg  [1:0]  pace_cnt;
    wire        pace_rd_en = !fifo_rd_empty &&
                             (fifo_high_water ? (pace_cnt >= 2'd1) : (pace_cnt >= 2'd2));

    always @(posedge ulpi_clk or negedge ulpi_rst_n) begin
        if (!ulpi_rst_n) begin
            pace_cnt        <= 2'd0;
            fifo_high_water <= 1'b0;
        end else begin
            fifo_high_water <= (fifo_rd_level > 11'd640);
            if (pace_rd_en) begin
                pace_cnt <= 2'd0;
            end else if (pace_cnt < 2'd2) begin
                pace_cnt <= pace_cnt + 2'd1;
            end
        end
    end

    async_iq_fifo #(
        .ADDR_BITS(10),
        .DATA_BITS(16)
    ) u_iq_fifo (
        .wr_clk   (ulpi_clk),
        .wr_rst_n (ulpi_rst_n),
        .wr_en    (usb_iq_valid),
        .wr_data  ({usb_iq_i, usb_iq_q}),
        .wr_full  (),
        .rd_clk   (ulpi_clk),
        .rd_rst_n (ulpi_rst_n),
        .rd_en    (pace_rd_en),
        .rd_data  (fifo_rd_data),
        .rd_valid (fifo_rd_valid),
        .rd_empty (fifo_rd_empty),
        .rd_level (fifo_rd_level)
    );

    // 1-cycle BSRAM output pipeline register (isolates BSRAM DOB clk-to-q from AGC & DSP datapaths)
    reg signed [7:0] dsp_iq_i;
    reg signed [7:0] dsp_iq_q;
    reg              dsp_iq_valid;

    always @(posedge ulpi_clk or negedge ulpi_rst_n) begin
        if (!ulpi_rst_n) begin
            dsp_iq_i     <= 8'sd0;
            dsp_iq_q     <= 8'sd0;
            dsp_iq_valid <= 1'b0;
        end else begin
            dsp_iq_valid <= fifo_rd_valid;
            if (fifo_rd_valid) begin
                dsp_iq_i <= $signed(fifo_rd_data[15:8]);
                dsp_iq_q <= $signed(fifo_rd_data[7:0]);
            end
        end
    end

    // =========================================================================
    // 5. Stage A Coarse RF/IF Hardware AGC (60 MHz / 20 MSPS)
    // =========================================================================
    wire [7:0] rssi_mag_avg;

    fpga_rf_agc u_rf_agc (
        .clk             (ulpi_clk),
        .rst_n           (ulpi_rst_n),
        .iq_valid        (dsp_iq_valid),
        .iq_i            (dsp_iq_i),
        .iq_q            (dsp_iq_q),
        .gain_commit_ack (agc_ack),
        .gain_update_req (agc_req),
        .lna_gain_db     (agc_lna_db),
        .vga_gain_db     (agc_vga_db),
        .rssi_mag_avg    (rssi_mag_avg),
        .last_clip_count (),
        .overload_flag   ()
    );

    // =========================================================================
    // 6. Wideband FM Composite Video DSP Demodulator (20 MSPS -> 10 MSPS)
    // =========================================================================
    wire               demod_valid;
    wire signed [15:0] demod_video;

    fm_video_demod u_fm_demod (
        .clk           (ulpi_clk),
        .rst_n         (ulpi_rst_n),
        .in_valid      (dsp_iq_valid),
        .iq_i          (dsp_iq_i),
        .iq_q          (dsp_iq_q),
        .dc_out_valid  (),
        .dc_out_i      (),
        .dc_out_q      (),
        .out_valid     (demod_valid),
        .video_out     (demod_video),
        .overflow_flag ()
    );

    // =========================================================================
    // 7. Stage B Fine Baseband Composite Video AGC & Flywheel Sync Separator
    // =========================================================================
    wire               v_agc_valid;
    wire [7:0]         v_agc_luma;
    wire signed [15:0] v_agc_comp_norm;

    video_sync_agc u_video_agc (
        .clk           (ulpi_clk),
        .rst_n         (ulpi_rst_n),
        .in_valid      (demod_valid),
        .video_in      (demod_video),
        .out_valid     (v_agc_valid),
        .luma_out      (v_agc_luma),
        .comp_norm_out (v_agc_comp_norm),
        .v_sync_est    (),
        .v_blank_est   (),
        .gain_q8_out   ()
    );

    wire sync_hsync_pulse;
    wire sync_vsync_pulse;
    wire sync_locked;
    wire is_pal;

    sync_separator u_sync_sep (
        .clk          (ulpi_clk),
        .rst_n        (ulpi_rst_n),
        .in_valid     (v_agc_valid),
        .comp_in      (v_agc_comp_norm),
        .hsync_pulse  (sync_hsync_pulse),
        .hsync_active (),
        .vsync_pulse  (sync_vsync_pulse),
        .vsync_active (),
        .sync_locked  (sync_locked),
        .is_pal       (is_pal),
        .line_num     ()
    );

    // =========================================================================
    // 8. 4-Line Dual-Port BSRAM Ring Buffer Line-Doubler (60 MHz -> 27 MHz)
    // =========================================================================
    wire       ld_hsync_start;
    wire [9:0] ld_rd_x;
    wire [7:0] ld_rd_luma;

    bsram_linedoubler u_linedoubler (
        .wr_clk         (ulpi_clk),
        .wr_rst_n       (ulpi_rst_n),
        .wr_valid       (v_agc_valid),
        .wr_hsync       (sync_hsync_pulse),
        .wr_vsync       (sync_vsync_pulse),
        .is_pal         (is_pal),
        .wr_luma        (v_agc_luma),
        .rd_clk         (pix_clk),
        .rd_rst_n       (hdmi_rst_n),
        .rd_hsync_start (ld_hsync_start),
        .rd_x           (ld_rd_x),
        .rd_luma        (ld_rd_luma),
        .dbg_wr_slot    (),
        .dbg_rd_slot    ()
    );

    // =========================================================================
    // 9. Glitch-Free Atomic Telemetry CDC (ulpi_clk -> pix_clk) & HDMI TX + OSD
    //    Toggle-handshake snapshots the full 46-bit telemetry bundle every ~34 us
    //    so multi-bit buses (freq, RSSI, LNA, VGA) never skew across clock edges.
    // =========================================================================
    reg [10:0] telem_div;
    reg        telem_tog_u;
    reg [45:0] telem_snap_u;

    always @(posedge ulpi_clk or negedge ulpi_rst_n) begin
        if (!ulpi_rst_n) begin
            telem_div    <= 11'd0;
            telem_tog_u  <= 1'b0;
            telem_snap_u <= {8'h52, 3'd0, 13'd5658, 8'd0, 6'd24, 6'd20, 1'b0, 1'b0};
        end else begin
            telem_div <= telem_div + 11'd1;
            if (telem_div == 11'd0) begin
                telem_snap_u <= {band_ascii, ch_sel, ch_freq_mhz, rssi_mag_avg,
                                 agc_lna_db, agc_vga_db, sync_locked, is_pal};
            end else if (telem_div == 11'd16) begin
                telem_tog_u <= ~telem_tog_u;
            end
        end
    end

    reg [2:0]  telem_tog_p;
    reg [45:0] telem_snap_p;

    always @(posedge pix_clk or negedge hdmi_rst_n) begin
        if (!hdmi_rst_n) begin
            telem_tog_p  <= 3'b000;
            telem_snap_p <= {8'h52, 3'd0, 13'd5658, 8'd0, 6'd24, 6'd20, 1'b0, 1'b0};
        end else begin
            telem_tog_p <= {telem_tog_p[1:0], telem_tog_u};
            if (telem_tog_p[2] ^ telem_tog_p[1]) begin
                telem_snap_p <= telem_snap_u;
            end
        end
    end

    wire [7:0]  osd_band_p = telem_snap_p[45:38];
    wire [2:0]  osd_ch_p   = telem_snap_p[37:35];
    wire [12:0] osd_freq_p = telem_snap_p[34:22];
    wire [7:0]  osd_rssi_p = telem_snap_p[21:14];
    wire [5:0]  osd_lna_p  = telem_snap_p[13:8];
    wire [5:0]  osd_vga_p  = telem_snap_p[7:2];
    wire        osd_lock_p = telem_snap_p[1];
    wire        osd_pal_p  = telem_snap_p[0];

    hdmi_tx_top u_hdmi_tx (
        .pix_clk        (pix_clk),
        .ser_clk        (tmds_ser_clk),
        .rst_n          (hdmi_rst_n),
        .is_pal         (osd_pal_p),
        .osd_en         (1'b1),
        .rd_hsync_start (ld_hsync_start),
        .rd_x           (ld_rd_x),
        .rd_y           (),
        .video_de       (),
        .video_hsync    (),
        .video_vsync    (),
        .video_luma     (ld_rd_luma),
        .band_ascii     (osd_band_p),
        .ch_sel         (osd_ch_p),
        .ch_freq_mhz    (osd_freq_p),
        .rssi_mag       (osd_rssi_p),
        .lna_db         (osd_lna_p),
        .vga_db         (osd_vga_p),
        .sync_locked    (osd_lock_p),
        .tmds_clk_p     (tmds_clk_p),
        .tmds_clk_n     (tmds_clk_n),
        .tmds_d_p       (tmds_d_p),
        .tmds_d_n       (tmds_d_n)
    );

    // =========================================================================
    // 10. 6 Onboard Status LEDs (Active-Low on Tang Primer 20K Dock)
    // =========================================================================
    assign led_n[0] = ~pll_lock;         // LED0: HDMI PLL Locked
    assign led_n[1] = ~hs_connected;     // LED1: USB 2.0 HS Chirp Connected
    assign led_n[2] = ~hackrf_ready;     // LED2: HackRF Enumerated & RX Active
    assign led_n[3] = ~streaming_active; // LED3: EP1 IN Bulk IQ Streaming
    assign led_n[4] = ~sync_locked;      // LED4: Flywheel Video Sync Locked
    assign led_n[5] = ~amp_enable;       // LED5: HackRF 14 dB RF Amp Enabled

endmodule
