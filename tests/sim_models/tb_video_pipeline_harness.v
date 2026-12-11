// =============================================================================
// Simulation-Only Video Pipeline Harness + Physical DDR TMDS Deserializer
// Instantiates the full synthesizable RTL chain:
//   fm_video_demod -> video_sync_agc -> sync_separator -> bsram_linedoubler -> hdmi_tx_top
// and deserializes the physical 135 MHz DDR differential TMDS pins
// (tmds_clk_p/n, tmds_d_p/n[2:0]) back into 10-bit TMDS words at 27 MHz so
// cocotb can decode every pixel bit-for-bit without 270 MHz VPI overhead.
// =============================================================================
`timescale 1ns / 1ps

module tb_video_pipeline_harness (
    input  wire               dsp_clk,       // 20 MHz (1 IQ/clk) or 60 MHz (paced)
    input  wire               ser_clk,       // 135.0 MHz 5x DDR TMDS serial clock
    input  wire               rst_n,

    // IQ Input Stream (dsp_clk domain, 20 MSPS effective)
    input  wire               iq_valid,
    input  wire signed [7:0]  iq_i,
    input  wire signed [7:0]  iq_q,

    // OSD Telemetry Inputs
    input  wire               osd_en,
    input  wire [7:0]         band_ascii,
    input  wire [2:0]         ch_sel,
    input  wire [12:0]        ch_freq_mhz,
    input  wire [7:0]         rssi_mag,
    input  wire [5:0]         lna_db,
    input  wire [5:0]         vga_db,

    // Internal Sync / Pipeline Probes
    output wire               pix_clk,
    output wire               sync_locked,
    output wire               is_pal,
    output wire               sync_hsync_pulse,
    output wire               sync_vsync_pulse,
    output wire               hdmi_hsync,
    output wire               hdmi_vsync,
    output wire               hdmi_de,
    output wire [9:0]         hdmi_x,
    output wire [9:0]         hdmi_y,

    // Physical Differential TMDS Outputs
    output wire               tmds_clk_p,
    output wire               tmds_clk_n,
    output wire [2:0]         tmds_d_p,
    output wire [2:0]         tmds_d_n,

    // Deserialized 10-bit TMDS Symbols Captured Directly from Physical DDR Pins (pix_clk domain)
    output reg  [9:0]         rx_tmds_clk_sym,
    output reg  [9:0]         rx_tmds_ch0_sym,
    output reg  [9:0]         rx_tmds_ch1_sym,
    output reg  [9:0]         rx_tmds_ch2_sym,
    output reg                rx_tmds_valid,
    output reg                diff_pair_err
);
    // Derive phase-locked 27.0 MHz pix_clk from 135.0 MHz ser_clk via Gowin CLKDIV(/5)
    CLKDIV #(
        .DIV_MODE("5"),
        .GSREN("false")
    ) u_clkdiv (
        .HCLKIN (ser_clk),
        .RESETN (rst_n),
        .CALIB  (1'b0),
        .CLKOUT (pix_clk)
    );

    // 1. Wideband FM Composite Video Demodulator (20 MSPS -> 10 MSPS)
    wire               demod_valid;
    wire signed [15:0] demod_video;
    wire               demod_ovf;

    fm_video_demod u_demod (
        .clk           (dsp_clk),
        .rst_n         (rst_n),
        .in_valid      (iq_valid),
        .iq_i          (iq_i),
        .iq_q          (iq_q),
        .dc_out_valid  (),
        .dc_out_i      (),
        .dc_out_q      (),
        .out_valid     (demod_valid),
        .video_out     (demod_video),
        .overflow_flag (demod_ovf)
    );

    // 2. Stage B Baseband Composite Video AGC & DC Pedestal Clamp (10 MSPS)
    wire               agc_valid;
    wire [7:0]         agc_luma;
    wire signed [15:0] agc_comp_norm;

    video_sync_agc u_vid_agc (
        .clk           (dsp_clk),
        .rst_n         (rst_n),
        .in_valid      (demod_valid),
        .video_in      (demod_video),
        .out_valid     (agc_valid),
        .luma_out      (agc_luma),
        .comp_norm_out (agc_comp_norm),
        .v_sync_est    (),
        .v_blank_est   (),
        .gain_q8_out   ()
    );

    // 3. Noise-Hardened Flywheel Sync Separator & NTSC/PAL Auto-Detector (10 MSPS)
    sync_separator u_sync (
        .clk          (dsp_clk),
        .rst_n        (rst_n),
        .in_valid     (agc_valid),
        .comp_in      (agc_comp_norm),
        .hsync_pulse  (sync_hsync_pulse),
        .hsync_active (),
        .vsync_pulse  (sync_vsync_pulse),
        .vsync_active (),
        .sync_locked  (sync_locked),
        .is_pal       (is_pal),
        .line_num     ()
    );

    // 4. 4-Line Dual-Port BSRAM Ring Buffer Line-Doubler (10 MSPS -> 27 MHz)
    wire       ld_hsync_start;
    wire [9:0] ld_rd_x;
    wire [7:0] ld_rd_luma;

    bsram_linedoubler u_linedoubler (
        .wr_clk         (dsp_clk),
        .wr_rst_n       (rst_n),
        .wr_valid       (agc_valid),
        .wr_hsync       (sync_hsync_pulse),
        .wr_vsync       (sync_vsync_pulse),
        .is_pal         (is_pal),
        .wr_luma        (agc_luma),
        .rd_clk         (pix_clk),
        .rd_rst_n       (rst_n),
        .rd_hsync_start (ld_hsync_start),
        .rd_x           (ld_rd_x),
        .rd_luma        (ld_rd_luma),
        .dbg_wr_slot    (),
        .dbg_rd_slot    ()
    );

    // Synchronize slow status flags into pix_clk domain
    reg [1:0] lock_sync, pal_sync;
    always @(posedge pix_clk or negedge rst_n) begin
        if (!rst_n) begin
            lock_sync <= 2'b00;
            pal_sync  <= 2'b00;
        end else begin
            lock_sync <= {lock_sync[0], sync_locked};
            pal_sync  <= {pal_sync[0],  is_pal};
        end
    end

    // 5. Free-Running Zero-Blue-Screen HDMI TX + Hardware OSD + OSER10/TLVDS_OBUF
    hdmi_tx_top u_hdmi (
        .pix_clk        (pix_clk),
        .ser_clk        (ser_clk),
        .rst_n          (rst_n),
        .is_pal         (pal_sync[1]),
        .osd_en         (osd_en),
        .rd_hsync_start (ld_hsync_start),
        .rd_x           (ld_rd_x),
        .rd_y           (hdmi_y),
        .video_de       (hdmi_de),
        .video_hsync    (hdmi_hsync),
        .video_vsync    (hdmi_vsync),
        .video_luma     (ld_rd_luma),
        .band_ascii     (band_ascii),
        .ch_sel         (ch_sel),
        .ch_freq_mhz    (ch_freq_mhz),
        .rssi_mag       (rssi_mag),
        .lna_db         (lna_db),
        .vga_db         (vga_db),
        .sync_locked    (lock_sync[1]),
        .tmds_clk_p     (tmds_clk_p),
        .tmds_clk_n     (tmds_clk_n),
        .tmds_d_p       (tmds_d_p),
        .tmds_d_n       (tmds_d_n)
    );
    assign hdmi_x = ld_rd_x;

    // =========================================================================
    // Physical 135 MHz DDR Differential TMDS Deserializer (Verification Probe)
    // Samples tmds_clk_p/n and tmds_d_p/n[2:0] on BOTH edges of ser_clk.
    // Separate even/odd shift registers avoid MULTIDRIVEN issues in Verilator.
    // =========================================================================
    reg [4:0] ev_clk, ev_c0, ev_c1, ev_c2;
    reg [3:0] od_clk, od_c0, od_c1, od_c2;
    reg [2:0] pair_idx;
    reg       pclk_at_pos;
    reg       start_word_at_pos;
    reg       word_armed;

    // Sample even bits (D0, D2, D4, D6, D8) on negedge ser_clk (while FCLK=1 drove q_pos)
    always @(negedge ser_clk or negedge rst_n) begin
        if (!rst_n) begin
            ev_clk        <= 5'd0;
            ev_c0         <= 5'd0;
            ev_c1         <= 5'd0;
            ev_c2         <= 5'd0;
            pair_idx      <= 3'd0;
            word_armed    <= 1'b0;
            diff_pair_err <= 1'b0;
        end else begin
            if ((tmds_clk_p === tmds_clk_n) ||
                (tmds_d_p[0] === tmds_d_n[0]) ||
                (tmds_d_p[1] === tmds_d_n[1]) ||
                (tmds_d_p[2] === tmds_d_n[2]))
                diff_pair_err <= 1'b1;

            if (start_word_at_pos) begin
                // OSER10 drove D0 on the posedge ser_clk immediately preceding this negedge
                ev_clk[0]  <= tmds_clk_p;
                ev_c0[0]   <= tmds_d_p[0];
                ev_c1[0]   <= tmds_d_p[1];
                ev_c2[0]   <= tmds_d_p[2];
                pair_idx   <= 3'd1;
                word_armed <= 1'b1;
            end else if (word_armed) begin
                case (pair_idx)
                    3'd1: begin ev_clk[1] <= tmds_clk_p; ev_c0[1] <= tmds_d_p[0]; ev_c1[1] <= tmds_d_p[1]; ev_c2[1] <= tmds_d_p[2]; pair_idx <= 3'd2; end
                    3'd2: begin ev_clk[2] <= tmds_clk_p; ev_c0[2] <= tmds_d_p[0]; ev_c1[2] <= tmds_d_p[1]; ev_c2[2] <= tmds_d_p[2]; pair_idx <= 3'd3; end
                    3'd3: begin ev_clk[3] <= tmds_clk_p; ev_c0[3] <= tmds_d_p[0]; ev_c1[3] <= tmds_d_p[1]; ev_c2[3] <= tmds_d_p[2]; pair_idx <= 3'd4; end
                    3'd4: begin ev_clk[4] <= tmds_clk_p; ev_c0[4] <= tmds_d_p[0]; ev_c1[4] <= tmds_d_p[1]; ev_c2[4] <= tmds_d_p[2]; pair_idx <= 3'd5; end
                    default: ;
                endcase
            end
        end
    end

    // Sample odd bits (D1, D3, D5, D7, D9) on posedge ser_clk (while FCLK=0 drove q_neg)
    always @(posedge ser_clk or negedge rst_n) begin
        if (!rst_n) begin
            pclk_at_pos       <= 1'b0;
            start_word_at_pos <= 1'b0;
            od_clk            <= 4'd0;
            od_c0             <= 4'd0;
            od_c1             <= 4'd0;
            od_c2             <= 4'd0;
            rx_tmds_clk_sym   <= 10'd0;
            rx_tmds_ch0_sym   <= 10'd0;
            rx_tmds_ch1_sym   <= 10'd0;
            rx_tmds_ch2_sym   <= 10'd0;
            rx_tmds_valid     <= 1'b0;
        end else begin
            pclk_at_pos       <= pix_clk;
            start_word_at_pos <= (pix_clk && !pclk_at_pos);
            if (word_armed) begin
                case (pair_idx)
                    3'd1: begin od_clk[0] <= tmds_clk_p; od_c0[0] <= tmds_d_p[0]; od_c1[0] <= tmds_d_p[1]; od_c2[0] <= tmds_d_p[2]; end
                    3'd2: begin od_clk[1] <= tmds_clk_p; od_c0[1] <= tmds_d_p[0]; od_c1[1] <= tmds_d_p[1]; od_c2[1] <= tmds_d_p[2]; end
                    3'd3: begin od_clk[2] <= tmds_clk_p; od_c0[2] <= tmds_d_p[0]; od_c1[2] <= tmds_d_p[1]; od_c2[2] <= tmds_d_p[2]; end
                    3'd4: begin od_clk[3] <= tmds_clk_p; od_c0[3] <= tmds_d_p[0]; od_c1[3] <= tmds_d_p[1]; od_c2[3] <= tmds_d_p[2]; end
                    3'd5: begin
                        rx_tmds_clk_sym <= {tmds_clk_p,  ev_clk[4], od_clk[3], ev_clk[3], od_clk[2], ev_clk[2], od_clk[1], ev_clk[1], od_clk[0], ev_clk[0]};
                        rx_tmds_ch0_sym <= {tmds_d_p[0], ev_c0[4],  od_c0[3],  ev_c0[3],  od_c0[2],  ev_c0[2],  od_c0[1],  ev_c0[1],  od_c0[0],  ev_c0[0]};
                        rx_tmds_ch1_sym <= {tmds_d_p[1], ev_c1[4],  od_c1[3],  ev_c1[3],  od_c1[2],  ev_c1[2],  od_c1[1],  ev_c1[1],  od_c1[0],  ev_c1[0]};
                        rx_tmds_ch2_sym <= {tmds_d_p[2], ev_c2[4],  od_c2[3],  ev_c2[3],  od_c2[2],  ev_c2[2],  od_c2[1],  ev_c2[1],  od_c2[0],  ev_c2[0]};
                        rx_tmds_valid   <= 1'b1;
                    end
                    default: ;
                endcase
            end
        end
    end

endmodule
