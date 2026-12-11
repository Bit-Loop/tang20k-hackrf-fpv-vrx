// =============================================================================
// 4-Line Dual-Port BSRAM Ring Buffer Line-Doubler
// Bridges 10.0 MSPS analog composite video (wr_clk domain) to 27.0 MHz
// free-running progressive HDMI (720x480p60 / 720x576p50, rd_clk domain).
//
// Features:
//   - Infers 2 Gowin 18Kbit SDPB BSRAM blocks (4096 x 8-bit = 4 lines x 1024 px).
//   - Linearly resamples 533.33 active samples @ 10 MSPS -> 720 pixels @ 13.5 MHz
//     (STEP_Q16 = 88474 = 1.35 * 65536) with 2-cycle single-port write filling.
//   - Gray-coded 2-bit ring pointer CDC; HDMI latches most recently completed
//     line (wr_slot - 1) on horizontal blanking, reading each analog line twice.
//   - Guaranteed buffering latency: 1 to 2 analog scanlines (64 - 127 us << 200 us).
// =============================================================================
`timescale 1ns / 1ps

module bsram_linedoubler #(
    parameter integer ACTIVE_START_NTSC = 94,     // 4.7us HSYNC + 4.7us back porch @ 10 MSPS
    parameter integer ACTIVE_START_PAL  = 104,    // 4.7us HSYNC + 5.7us back porch @ 10 MSPS
    parameter integer STEP_Q16          = 88474   // 13.5 MHz / 10.0 MSPS * 65536
) (
    // Write domain (10 MSPS luma strobe in wr_clk domain)
    input  wire       wr_clk,
    input  wire       wr_rst_n,
    input  wire       wr_valid,
    input  wire       wr_hsync,
    input  wire       wr_vsync,
    input  wire       is_pal,
    input  wire [7:0] wr_luma,

    // Read domain (27.0 MHz free-running HDMI pixel clock)
    input  wire       rd_clk,
    input  wire       rd_rst_n,
    input  wire       rd_hsync_start,
    input  wire [9:0] rd_x,
    output reg  [7:0] rd_luma,

    output wire [1:0] dbg_wr_slot,
    output wire [1:0] dbg_rd_slot
);
    // 4 lines x 1024 pixels x 8-bit dual-port BSRAM (32 Kbit = 2x Gowin SDPB)
    // Gowin BSRAM initializes to zero at configuration; guard sim init with SYNTHESIS macro.
    reg [7:0] line_mem [0:4095];
`ifndef SYNTHESIS
    integer init_i;
    initial begin
        for (init_i = 0; init_i < 4096; init_i = init_i + 1)
            line_mem[init_i] = 8'd0;
    end
`endif

    // -------------------------------------------------------------------------
    // Write Domain (wr_clk): 10 MSPS -> 13.5 MHz (720 px/line) Resampling Writer
    // -------------------------------------------------------------------------
    reg [1:0]  wr_slot;
    reg [1:0]  wr_slot_gray;
    reg [9:0]  wr_sample_cnt;
    reg [9:0]  wr_x;
    reg [15:0] px_frac;
    reg [7:0]  prev_luma;

    // Pending 2nd pixel write when fractional step advances by 2 integer pixels
    reg        pend_wr2;
    reg [1:0]  pend_slot2;
    reg [9:0]  pend_x2;
    reg [7:0]  pend_luma2;

    wire [17:0] next_acc  = {2'b00, px_frac} + STEP_Q16[17:0];
    wire [1:0]  px_step   = next_acc[17:16];
    wire [8:0]  interp_s  = {1'b0, prev_luma} + {1'b0, wr_luma};
    wire [7:0]  interp_px = interp_s[8:1];

    wire [1:0]  wr_slot_next      = wr_slot + 2'd1;
    wire [1:0]  wr_slot_gray_next = {wr_slot_next[1], wr_slot_next[1] ^ wr_slot_next[0]};

    assign dbg_wr_slot = wr_slot;

    // Single-port BSRAM write multiplexing (wr_valid cycle vs pend_wr2 cycle)
    wire       do_mem_wr;
    wire [11:0] mem_wr_addr;
    wire [7:0]  mem_wr_data;
    wire [9:0]  active_start_s = is_pal ? ACTIVE_START_PAL[9:0] : ACTIVE_START_NTSC[9:0];

    wire active_wr_now = wr_valid && !wr_hsync &&
                         (wr_sample_cnt >= active_start_s) &&
                         (wr_x < 10'd720);

    assign do_mem_wr   = active_wr_now || pend_wr2;
    assign mem_wr_addr = active_wr_now ? {wr_slot, wr_x} : {pend_slot2, pend_x2};
    assign mem_wr_data = active_wr_now ? ((px_step >= 2'd2) ? interp_px : wr_luma) : pend_luma2;

    always @(posedge wr_clk) begin
        if (do_mem_wr) begin
            line_mem[mem_wr_addr] <= mem_wr_data;
        end
    end

    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            wr_slot       <= 2'd0;
            wr_slot_gray  <= 2'd0;
            wr_sample_cnt <= 10'd0;
            wr_x          <= 10'd0;
            px_frac       <= 16'd0;
            prev_luma     <= 8'd0;
            pend_wr2      <= 1'b0;
            pend_slot2    <= 2'd0;
            pend_x2       <= 10'd0;
            pend_luma2    <= 8'd0;
        end else begin
            pend_wr2 <= 1'b0;

            if (wr_hsync) begin
                wr_slot       <= wr_slot_next;
                wr_slot_gray  <= wr_slot_gray_next;
                wr_sample_cnt <= 10'd0;
                wr_x          <= 10'd0;
                px_frac       <= 16'd0;
            end else if (wr_valid) begin
                prev_luma <= wr_luma;
                if (wr_sample_cnt < 10'd1023)
                    wr_sample_cnt <= wr_sample_cnt + 10'd1;

                if ((wr_sample_cnt >= active_start_s) && (wr_x < 10'd720)) begin
                    px_frac <= next_acc[15:0];
                    if (px_step >= 2'd2) begin
                        if ((wr_x + 10'd1) < 10'd720) begin
                            pend_wr2   <= 1'b1;
                            pend_slot2 <= wr_slot;
                            pend_x2    <= wr_x + 10'd1;
                            pend_luma2 <= wr_luma;
                        end
                        wr_x <= wr_x + 10'd2;
                    end else if (px_step == 2'd1) begin
                        wr_x <= wr_x + 10'd1;
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Read Domain (rd_clk = 27.0 MHz): Gray-Code CDC & Double-Read Output
    // -------------------------------------------------------------------------
    reg [1:0] wr_gray_s1, wr_gray_s2;
    reg [1:0] rd_slot;

    wire [1:0] wr_slot_sync = {wr_gray_s2[1], wr_gray_s2[1] ^ wr_gray_s2[0]};
    assign dbg_rd_slot = rd_slot;

    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            wr_gray_s1 <= 2'd0;
            wr_gray_s2 <= 2'd0;
            rd_slot    <= 2'd0;
        end else begin
            wr_gray_s1 <= wr_slot_gray;
            wr_gray_s2 <= wr_gray_s1;
            if (rd_hsync_start) begin
                // Always read the most recently completed analog scanline (1..2 lines lag)
                rd_slot <= wr_slot_sync - 2'd1;
            end
        end
    end

    // Registered synchronous BSRAM read (1-cycle latency, infers Gowin SDPB)
    always @(posedge rd_clk) begin
        rd_luma <= line_mem[{rd_slot, rd_x}];
    end

endmodule
