// =============================================================================
// Zero-Blue-Screen Free-Running HDMI TX Top (720x480p60 & 720x576p50)
// Target FPGA: Gowin GW2A-LV18PG256C8/I7 (Sipeed Tang Primer 20K Dock)
//
// Features:
//   - Crystal-locked 27.0 MHz pixel clock + 135.0 MHz (5x DDR) TMDS bit clock.
//   - Timing counters (h_cnt, v_cnt) NEVER reset or stall on RF signal loss:
//     guarantees 0 pixel clocks of HSYNC/VSYNC/DE jitter under total RF blackout,
//     preventing monitor/goggles HDMI drop or blue-screen blanking.
//   - Integrates hardware 8x8 bitmap OSD overlay, 3x 8b/10b TMDS encoders,
//     4x Gowin OSER10 10:1 DDR serializers, and 4x Gowin ELVDS_OBUF buffers.
// =============================================================================
`timescale 1ns / 1ps

module hdmi_tx_top (
    input  wire        pix_clk,       // 27.0 MHz pixel clock
    input  wire        ser_clk,       // 135.0 MHz 5x DDR TMDS serial clock
    input  wire        rst_n,         // Active-low system reset (NEVER driven by RF loss!)
    input  wire        is_pal,        // 0 = 720x480p60 (NTSC), 1 = 720x576p50 (PAL)
    input  wire        osd_en,

    // Line-Doubler Read Interface (pix_clk domain)
    output wire        rd_hsync_start,
    output wire [9:0]  rd_x,
    output wire [9:0]  rd_y,
    output wire        video_de,
    output wire        video_hsync,
    output wire        video_vsync,
    input  wire [7:0]  video_luma,

    // Hardware OSD Telemetry (pix_clk domain)
    input  wire [7:0]  band_ascii,
    input  wire [2:0]  ch_sel,
    input  wire [12:0] ch_freq_mhz,
    input  wire [7:0]  rssi_mag,
    input  wire [5:0]  lna_db,
    input  wire [5:0]  vga_db,
    input  wire        sync_locked,

    // Physical Gowin Differential TMDS Pins
    output wire        tmds_clk_p,
    output wire        tmds_clk_n,
    output wire [2:0]  tmds_d_p,
    output wire [2:0]  tmds_d_n
);
    // CEA-861 Standard Timings @ 27.000 MHz Pixel Clock:
    //   720x480p60 (VIC 2/3):  H=858 (720 + 16 + 62 + 60), V=525 (480 + 9 + 6 + 30)
    //   720x576p50 (VIC 17/18): H=864 (720 + 12 + 64 + 68), V=625 (576 + 5 + 5 + 39)
    reg        pal_mode_latched;
    reg [9:0]  h_cnt;
    reg [9:0]  v_cnt;

    wire [9:0] h_total  = pal_mode_latched ? 10'd864 : 10'd858;
    wire [9:0] h_fp     = pal_mode_latched ? 10'd12  : 10'd16;
    wire [9:0] h_sync_w = pal_mode_latched ? 10'd64  : 10'd62;
    wire [9:0] v_active = pal_mode_latched ? 10'd576 : 10'd480;
    wire [9:0] v_fp     = pal_mode_latched ? 10'd5   : 10'd9;
    wire [9:0] v_sync_w = pal_mode_latched ? 10'd5   : 10'd6;
    wire [9:0] v_total  = pal_mode_latched ? 10'd625 : 10'd525;

    // Strictly free-running timing generator (ZERO RF-loss dependency!)
    always @(posedge pix_clk or negedge rst_n) begin
        if (!rst_n) begin
            h_cnt            <= 10'd0;
            v_cnt            <= 10'd0;
            pal_mode_latched <= 1'b0;
        end else begin
            if (h_cnt >= (h_total - 10'd1)) begin
                h_cnt <= 10'd0;
                if (v_cnt >= (v_total - 10'd1)) begin
                    v_cnt <= 10'd0;
                    // Only latch NTSC/PAL standard at exact frame boundary when RF sync is locked
                    if (sync_locked)
                        pal_mode_latched <= is_pal;
                end else begin
                    v_cnt <= v_cnt + 10'd1;
                end
            end else begin
                h_cnt <= h_cnt + 10'd1;
            end
        end
    end

    // Stage 0 timing signals (driving BSRAM read address)
    wire       de_s0    = (h_cnt < 10'd720) && (v_cnt < v_active);
    wire       hsync_s0 = !((h_cnt >= (10'd720 + h_fp)) && (h_cnt < (10'd720 + h_fp + h_sync_w)));
    wire       vsync_s0 = !((v_cnt >= (v_active + v_fp)) && (v_cnt < (v_active + v_fp + v_sync_w)));

    assign rd_x           = (h_cnt < 10'd720) ? h_cnt : 10'd0;
    assign rd_y           = v_cnt;
    assign rd_hsync_start = (h_cnt == (10'd720 + h_fp));

    // Pipeline Delay Stage 1 (matches 1-cycle BSRAM read latency into osd_overlay)
    reg [9:0] x_d1, y_d1;
    reg       de_d1, hs_d1, vs_d1;

    // Pipeline Delay Stage 2 (matches 1-cycle osd_overlay latency into tmds_encoder)
    reg       de_d2, hs_d2, vs_d2;

    always @(posedge pix_clk or negedge rst_n) begin
        if (!rst_n) begin
            x_d1  <= 10'd0; y_d1  <= 10'd0;
            de_d1 <= 1'b0;  hs_d1 <= 1'b1; vs_d1 <= 1'b1;
            de_d2 <= 1'b0;  hs_d2 <= 1'b1; vs_d2 <= 1'b1;
        end else begin
            x_d1  <= rd_x;  y_d1  <= rd_y;
            de_d1 <= de_s0; hs_d1 <= hsync_s0; vs_d1 <= vsync_s0;
            de_d2 <= de_d1; hs_d2 <= hs_d1;    vs_d2 <= vs_d1;
        end
    end

    assign video_de    = de_d2;
    assign video_hsync = hs_d2;
    assign video_vsync = vs_d2;

    // Hardware OSD Overlay (1-cycle registered RGB output)
    wire [7:0] osd_r, osd_g, osd_b;

    osd_overlay u_osd (
        .clk         (pix_clk),
        .rst_n       (rst_n),
        .osd_en      (osd_en),
        .x           (x_d1),
        .y           (y_d1),
        .luma_in     (video_luma),
        .band_ascii  (band_ascii),
        .ch_sel      (ch_sel),
        .ch_freq_mhz (ch_freq_mhz),
        .rssi_mag    (rssi_mag),
        .lna_db      (lna_db),
        .vga_db      (vga_db),
        .sync_locked (sync_locked),
        .r_out       (osd_r),
        .g_out       (osd_g),
        .b_out       (osd_b)
    );

    // 3x 8b/10b TMDS Encoders (Channel 0 = Blue + {vsync, hsync}, Ch1 = Green, Ch2 = Red)
    wire [9:0] tmds_ch0, tmds_ch1, tmds_ch2;

    tmds_encoder u_tmds_b (
        .clk      (pix_clk),
        .rst_n    (rst_n),
        .data_in  (osd_b),
        .ctrl_in  ({vs_d2, hs_d2}),
        .de_in    (de_d2),
        .tmds_out (tmds_ch0)
    );

    tmds_encoder u_tmds_g (
        .clk      (pix_clk),
        .rst_n    (rst_n),
        .data_in  (osd_g),
        .ctrl_in  (2'b00),
        .de_in    (de_d2),
        .tmds_out (tmds_ch1)
    );

    tmds_encoder u_tmds_r (
        .clk      (pix_clk),
        .rst_n    (rst_n),
        .data_in  (osd_r),
        .ctrl_in  (2'b00),
        .de_in    (de_d2),
        .tmds_out (tmds_ch2)
    );

    // 4x Gowin OSER10 (10:1 DDR @ 135 MHz -> 270 Mbps/lane) + ELVDS_OBUF
    wire tmds_ser_clk_o;
    wire [2:0] tmds_ser_d_o;
    wire ser_rst = ~rst_n;

    OSER10 #(.GSREN("false"), .LSREN("true")) u_oser_clk (
        .Q(tmds_ser_clk_o),
        .D0(1'b1), .D1(1'b1), .D2(1'b1), .D3(1'b1), .D4(1'b1),
        .D5(1'b0), .D6(1'b0), .D7(1'b0), .D8(1'b0), .D9(1'b0),
        .FCLK(ser_clk), .PCLK(pix_clk), .RESET(ser_rst)
    );

    OSER10 #(.GSREN("false"), .LSREN("true")) u_oser_d0 (
        .Q(tmds_ser_d_o[0]),
        .D0(tmds_ch0[0]), .D1(tmds_ch0[1]), .D2(tmds_ch0[2]), .D3(tmds_ch0[3]), .D4(tmds_ch0[4]),
        .D5(tmds_ch0[5]), .D6(tmds_ch0[6]), .D7(tmds_ch0[7]), .D8(tmds_ch0[8]), .D9(tmds_ch0[9]),
        .FCLK(ser_clk), .PCLK(pix_clk), .RESET(ser_rst)
    );

    OSER10 #(.GSREN("false"), .LSREN("true")) u_oser_d1 (
        .Q(tmds_ser_d_o[1]),
        .D0(tmds_ch1[0]), .D1(tmds_ch1[1]), .D2(tmds_ch1[2]), .D3(tmds_ch1[3]), .D4(tmds_ch1[4]),
        .D5(tmds_ch1[5]), .D6(tmds_ch1[6]), .D7(tmds_ch1[7]), .D8(tmds_ch1[8]), .D9(tmds_ch1[9]),
        .FCLK(ser_clk), .PCLK(pix_clk), .RESET(ser_rst)
    );

    OSER10 #(.GSREN("false"), .LSREN("true")) u_oser_d2 (
        .Q(tmds_ser_d_o[2]),
        .D0(tmds_ch2[0]), .D1(tmds_ch2[1]), .D2(tmds_ch2[2]), .D3(tmds_ch2[3]), .D4(tmds_ch2[4]),
        .D5(tmds_ch2[5]), .D6(tmds_ch2[6]), .D7(tmds_ch2[7]), .D8(tmds_ch2[8]), .D9(tmds_ch2[9]),
        .FCLK(ser_clk), .PCLK(pix_clk), .RESET(ser_rst)
    );

    TLVDS_OBUF u_tlvds_clk (.I(tmds_ser_clk_o),  .O(tmds_clk_p),  .OB(tmds_clk_n));
    TLVDS_OBUF u_tlvds_d0  (.I(tmds_ser_d_o[0]), .O(tmds_d_p[0]), .OB(tmds_d_n[0]));
    TLVDS_OBUF u_tlvds_d1  (.I(tmds_ser_d_o[1]), .O(tmds_d_p[1]), .OB(tmds_d_n[1]));
    TLVDS_OBUF u_tlvds_d2  (.I(tmds_ser_d_o[2]), .O(tmds_d_p[2]), .OB(tmds_d_n[2]));

endmodule
