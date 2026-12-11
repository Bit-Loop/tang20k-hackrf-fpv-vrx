// =============================================================================
// Hardware Bitmap OSD Overlay (8x8 Font ROM, Zero-CPU, 1-Cycle Pipeline)
// Renders live FPV status banner in top-left corner (x=16..399, y=8..23):
//   [R1 5658MHz] [########] [LNA:24dB VGA:20dB] [LOCK]
//   [R1 5658MHz] [##......] [LNA:40dB VGA:54dB] [SNOW]
// =============================================================================
`timescale 1ns / 1ps

module osd_overlay (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        osd_en,
    input  wire [9:0]  x,             // Active pixel x [0..719]
    input  wire [9:0]  y,             // Active pixel y [0..479/575]
    input  wire [7:0]  luma_in,       // Underlying grayscale video luma

    // Live Telemetry (pix_clk domain)
    input  wire [7:0]  band_ascii,    // 'R','F','A','B','E','L'
    input  wire [2:0]  ch_sel,        // 0..7 -> '1'..'8'
    input  wire [12:0] ch_freq_mhz,   // 5362..5945 MHz
    input  wire [7:0]  rssi_mag,      // 0..192 digital RSSI
    input  wire [5:0]  lna_db,        // 0..40 dB
    input  wire [5:0]  vga_db,        // 0..62 dB
    input  wire        sync_locked,   // 1 = LOCK, 0 = SNOW

    output reg  [7:0]  r_out,
    output reg  [7:0]  g_out,
    output reg  [7:0]  b_out
);
    // OSD Banner geometry: 50 chars * 8 px = 400 px wide (x=16..415), 2x vertical (y=8..23)
    localparam [9:0] OSD_X0 = 10'd16;
    localparam [9:0] OSD_Y0 = 10'd8;
    localparam [9:0] OSD_W  = 10'd400; // 50 characters
    localparam [9:0] OSD_H  = 10'd16;  // 8 font rows x 2

    wire in_box = osd_en &&
                  (x >= OSD_X0) && (x < (OSD_X0 + OSD_W)) &&
                  (y >= OSD_Y0) && (y < (OSD_Y0 + OSD_H));

    wire [9:0] rel_x    = x - OSD_X0;
    wire [9:0] rel_y    = y - OSD_Y0;
    wire [5:0] char_idx = rel_x[8:3];  // 0..49
    wire [2:0] font_col = rel_x[2:0];  // 0..7
    wire [2:0] font_row = rel_y[3:1];  // 0..7 (2x vertical scale)

    // -------------------------------------------------------------------------
    // Combinational Binary-to-BCD Helpers (4-digit freq, 2-digit LNA/VGA)
    // -------------------------------------------------------------------------
    // 4-digit BCD for ch_freq_mhz (5000..5999 MHz -> thousands is always 5 for 5.8 GHz!)
    reg [3:0] f_thou, f_hund, f_tens, f_ones;
    reg [12:0] rem_f;
    always @(*) begin
        rem_f  = ch_freq_mhz;
        f_thou = 4'd0;
        f_hund = 4'd0;
        f_tens = 4'd0;
        if (rem_f >= 13'd5000) begin f_thou = 4'd5; rem_f = rem_f - 13'd5000; end
        else if (rem_f >= 13'd4000) begin f_thou = 4'd4; rem_f = rem_f - 13'd4000; end
        if (rem_f >= 13'd900) begin f_hund = 4'd9; rem_f = rem_f - 13'd900; end
        else if (rem_f >= 13'd800) begin f_hund = 4'd8; rem_f = rem_f - 13'd800; end
        else if (rem_f >= 13'd700) begin f_hund = 4'd7; rem_f = rem_f - 13'd700; end
        else if (rem_f >= 13'd600) begin f_hund = 4'd6; rem_f = rem_f - 13'd600; end
        else if (rem_f >= 13'd500) begin f_hund = 4'd5; rem_f = rem_f - 13'd500; end
        else if (rem_f >= 13'd400) begin f_hund = 4'd4; rem_f = rem_f - 13'd400; end
        else if (rem_f >= 13'd300) begin f_hund = 4'd3; rem_f = rem_f - 13'd300; end
        else if (rem_f >= 13'd200) begin f_hund = 4'd2; rem_f = rem_f - 13'd200; end
        else if (rem_f >= 13'd100) begin f_hund = 4'd1; rem_f = rem_f - 13'd100; end
        if (rem_f >= 13'd90) begin f_tens = 4'd9; rem_f = rem_f - 13'd90; end
        else if (rem_f >= 13'd80) begin f_tens = 4'd8; rem_f = rem_f - 13'd80; end
        else if (rem_f >= 13'd70) begin f_tens = 4'd7; rem_f = rem_f - 13'd70; end
        else if (rem_f >= 13'd60) begin f_tens = 4'd6; rem_f = rem_f - 13'd60; end
        else if (rem_f >= 13'd50) begin f_tens = 4'd5; rem_f = rem_f - 13'd50; end
        else if (rem_f >= 13'd40) begin f_tens = 4'd4; rem_f = rem_f - 13'd40; end
        else if (rem_f >= 13'd30) begin f_tens = 4'd3; rem_f = rem_f - 13'd30; end
        else if (rem_f >= 13'd20) begin f_tens = 4'd2; rem_f = rem_f - 13'd20; end
        else if (rem_f >= 13'd10) begin f_tens = 4'd1; rem_f = rem_f - 13'd10; end
        f_ones = rem_f[3:0];
    end

    // 2-digit BCD for LNA (0..40) and VGA (0..62)
    function [7:0] bin6_to_bcd;
        input [5:0] v;
        reg [3:0] t;
        reg [5:0] rem;
        begin
            if (v >= 6'd60)      begin t = 4'd6; rem = v - 6'd60; end
            else if (v >= 6'd50) begin t = 4'd5; rem = v - 6'd50; end
            else if (v >= 6'd40) begin t = 4'd4; rem = v - 6'd40; end
            else if (v >= 6'd30) begin t = 4'd3; rem = v - 6'd30; end
            else if (v >= 6'd20) begin t = 4'd2; rem = v - 6'd20; end
            else if (v >= 6'd10) begin t = 4'd1; rem = v - 6'd10; end
            else                 begin t = 4'd0; rem = v;         end
            bin6_to_bcd = {t, rem[3:0]};
        end
    endfunction

    wire [7:0] lna_bcd = bin6_to_bcd(lna_db);
    wire [7:0] vga_bcd = bin6_to_bcd(vga_db);

    // 8-segment RSSI bar level (0..8) from rssi_mag (0..128+)
    wire [3:0] rssi_bars = (rssi_mag >= 8'd112) ? 4'd8 :
                           (rssi_mag >= 8'd96)  ? 4'd7 :
                           (rssi_mag >= 8'd80)  ? 4'd6 :
                           (rssi_mag >= 8'd64)  ? 4'd5 :
                           (rssi_mag >= 8'd48)  ? 4'd4 :
                           (rssi_mag >= 8'd32)  ? 4'd3 :
                           (rssi_mag >= 8'd18)  ? 4'd2 :
                           (rssi_mag >= 8'd8)   ? 4'd1 : 4'd0;

    // Registered telemetry BCD digits & status (cycle-aligned & off pix_clk critical path)
    reg [3:0] f_thou_r, f_hund_r, f_tens_r, f_ones_r;
    reg [7:0] lna_bcd_r, vga_bcd_r;
    reg [3:0] rssi_bars_r;
    reg [7:0] band_ascii_r;
    reg [2:0] ch_sel_r;
    reg       sync_locked_r;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            f_thou_r      <= 4'd5;
            f_hund_r      <= 4'd6;
            f_tens_r      <= 4'd5;
            f_ones_r      <= 4'd8;
            lna_bcd_r     <= 8'h24;
            vga_bcd_r     <= 8'h20;
            rssi_bars_r   <= 4'd0;
            band_ascii_r  <= "R";
            ch_sel_r      <= 3'd0;
            sync_locked_r <= 1'b0;
        end else begin
            f_thou_r      <= f_thou;
            f_hund_r      <= f_hund;
            f_tens_r      <= f_tens;
            f_ones_r      <= f_ones;
            lna_bcd_r     <= lna_bcd;
            vga_bcd_r     <= vga_bcd;
            rssi_bars_r   <= rssi_bars;
            band_ascii_r  <= band_ascii;
            ch_sel_r      <= ch_sel;
            sync_locked_r <= sync_locked;
        end
    end

    // -------------------------------------------------------------------------
    // Dynamic 50-Character Banner Multiplexer:
    //  0..11 : [R1 5658MHz]
    // 12     : ' '
    // 13..22 : [########]
    // 23     : ' '
    // 24..42 : [LNA:24dB VGA:20dB]
    // 43     : ' '
    // 44..49 : [LOCK] / [SNOW]
    // -------------------------------------------------------------------------
    reg [7:0] ch_ascii;
    always @(*) begin
        case (char_idx)
            6'd0:  ch_ascii = "[";
            6'd1:  ch_ascii = band_ascii_r;
            6'd2:  ch_ascii = 8'h31 + {5'd0, ch_sel_r}; // '1'..'8'
            6'd3:  ch_ascii = " ";
            6'd4:  ch_ascii = 8'h30 + {4'd0, f_thou_r};
            6'd5:  ch_ascii = 8'h30 + {4'd0, f_hund_r};
            6'd6:  ch_ascii = 8'h30 + {4'd0, f_tens_r};
            6'd7:  ch_ascii = 8'h30 + {4'd0, f_ones_r};
            6'd8:  ch_ascii = "M";
            6'd9:  ch_ascii = "H";
            6'd10: ch_ascii = "Z";
            6'd11: ch_ascii = "]";
            6'd12: ch_ascii = " ";
            6'd13: ch_ascii = "[";
            6'd14: ch_ascii = (rssi_bars_r >= 4'd1) ? "#" : ".";
            6'd15: ch_ascii = (rssi_bars_r >= 4'd2) ? "#" : ".";
            6'd16: ch_ascii = (rssi_bars_r >= 4'd3) ? "#" : ".";
            6'd17: ch_ascii = (rssi_bars_r >= 4'd4) ? "#" : ".";
            6'd18: ch_ascii = (rssi_bars_r >= 4'd5) ? "#" : ".";
            6'd19: ch_ascii = (rssi_bars_r >= 4'd6) ? "#" : ".";
            6'd20: ch_ascii = (rssi_bars_r >= 4'd7) ? "#" : ".";
            6'd21: ch_ascii = (rssi_bars_r >= 4'd8) ? "#" : ".";
            6'd22: ch_ascii = "]";
            6'd23: ch_ascii = " ";
            6'd24: ch_ascii = "[";
            6'd25: ch_ascii = "L";
            6'd26: ch_ascii = "N";
            6'd27: ch_ascii = "A";
            6'd28: ch_ascii = ":";
            6'd29: ch_ascii = 8'h30 + {4'd0, lna_bcd_r[7:4]};
            6'd30: ch_ascii = 8'h30 + {4'd0, lna_bcd_r[3:0]};
            6'd31: ch_ascii = "D";
            6'd32: ch_ascii = "B";
            6'd33: ch_ascii = " ";
            6'd34: ch_ascii = "V";
            6'd35: ch_ascii = "G";
            6'd36: ch_ascii = "A";
            6'd37: ch_ascii = ":";
            6'd38: ch_ascii = 8'h30 + {4'd0, vga_bcd_r[7:4]};
            6'd39: ch_ascii = 8'h30 + {4'd0, vga_bcd_r[3:0]};
            6'd40: ch_ascii = "D";
            6'd41: ch_ascii = "B";
            6'd42: ch_ascii = "]";
            6'd43: ch_ascii = " ";
            6'd44: ch_ascii = "[";
            6'd45: ch_ascii = sync_locked_r ? "L" : "S";
            6'd46: ch_ascii = sync_locked_r ? "O" : "N";
            6'd47: ch_ascii = sync_locked_r ? "C" : "O";
            6'd48: ch_ascii = sync_locked_r ? "K" : "W";
            6'd49: ch_ascii = "]";
            default: ch_ascii = " ";
        endcase
    end

    // -------------------------------------------------------------------------
    // Compact 8x8 Bitmap Font ROM (MSB = leftmost pixel)
    // -------------------------------------------------------------------------
    function [7:0] font8x8_row;
        input [7:0] ch;
        input [2:0] row;
        begin
            case (ch)
                "0": case(row) 0:font8x8_row=8'h3C; 1:font8x8_row=8'h66; 2:font8x8_row=8'h6E; 3:font8x8_row=8'h76; 4:font8x8_row=8'h66; 5:font8x8_row=8'h66; 6:font8x8_row=8'h3C; default:font8x8_row=8'h00; endcase
                "1": case(row) 0:font8x8_row=8'h18; 1:font8x8_row=8'h38; 2:font8x8_row=8'h18; 3:font8x8_row=8'h18; 4:font8x8_row=8'h18; 5:font8x8_row=8'h18; 6:font8x8_row=8'h7E; default:font8x8_row=8'h00; endcase
                "2": case(row) 0:font8x8_row=8'h3C; 1:font8x8_row=8'h66; 2:font8x8_row=8'h06; 3:font8x8_row=8'h1C; 4:font8x8_row=8'h30; 5:font8x8_row=8'h60; 6:font8x8_row=8'h7E; default:font8x8_row=8'h00; endcase
                "3": case(row) 0:font8x8_row=8'h3C; 1:font8x8_row=8'h66; 2:font8x8_row=8'h06; 3:font8x8_row=8'h1C; 4:font8x8_row=8'h06; 5:font8x8_row=8'h66; 6:font8x8_row=8'h3C; default:font8x8_row=8'h00; endcase
                "4": case(row) 0:font8x8_row=8'h0C; 1:font8x8_row=8'h1C; 2:font8x8_row=8'h3C; 3:font8x8_row=8'h6C; 4:font8x8_row=8'h7E; 5:font8x8_row=8'h0C; 6:font8x8_row=8'h0C; default:font8x8_row=8'h00; endcase
                "5": case(row) 0:font8x8_row=8'h7E; 1:font8x8_row=8'h60; 2:font8x8_row=8'h7C; 3:font8x8_row=8'h06; 4:font8x8_row=8'h06; 5:font8x8_row=8'h66; 6:font8x8_row=8'h3C; default:font8x8_row=8'h00; endcase
                "6": case(row) 0:font8x8_row=8'h3C; 1:font8x8_row=8'h60; 2:font8x8_row=8'h7C; 3:font8x8_row=8'h66; 4:font8x8_row=8'h66; 5:font8x8_row=8'h66; 6:font8x8_row=8'h3C; default:font8x8_row=8'h00; endcase
                "7": case(row) 0:font8x8_row=8'h7E; 1:font8x8_row=8'h06; 2:font8x8_row=8'h0C; 3:font8x8_row=8'h18; 4:font8x8_row=8'h30; 5:font8x8_row=8'h30; 6:font8x8_row=8'h30; default:font8x8_row=8'h00; endcase
                "8": case(row) 0:font8x8_row=8'h3C; 1:font8x8_row=8'h66; 2:font8x8_row=8'h66; 3:font8x8_row=8'h3C; 4:font8x8_row=8'h66; 5:font8x8_row=8'h66; 6:font8x8_row=8'h3C; default:font8x8_row=8'h00; endcase
                "9": case(row) 0:font8x8_row=8'h3C; 1:font8x8_row=8'h66; 2:font8x8_row=8'h66; 3:font8x8_row=8'h3E; 4:font8x8_row=8'h06; 5:font8x8_row=8'h0C; 6:font8x8_row=8'h38; default:font8x8_row=8'h00; endcase
                "A": case(row) 0:font8x8_row=8'h18; 1:font8x8_row=8'h3C; 2:font8x8_row=8'h66; 3:font8x8_row=8'h7E; 4:font8x8_row=8'h66; 5:font8x8_row=8'h66; 6:font8x8_row=8'h66; default:font8x8_row=8'h00; endcase
                "B": case(row) 0:font8x8_row=8'h7C; 1:font8x8_row=8'h66; 2:font8x8_row=8'h66; 3:font8x8_row=8'h7C; 4:font8x8_row=8'h66; 5:font8x8_row=8'h66; 6:font8x8_row=8'h7C; default:font8x8_row=8'h00; endcase
                "C": case(row) 0:font8x8_row=8'h3C; 1:font8x8_row=8'h66; 2:font8x8_row=8'h60; 3:font8x8_row=8'h60; 4:font8x8_row=8'h60; 5:font8x8_row=8'h66; 6:font8x8_row=8'h3C; default:font8x8_row=8'h00; endcase
                "D": case(row) 0:font8x8_row=8'h78; 1:font8x8_row=8'h6C; 2:font8x8_row=8'h66; 3:font8x8_row=8'h66; 4:font8x8_row=8'h66; 5:font8x8_row=8'h6C; 6:font8x8_row=8'h78; default:font8x8_row=8'h00; endcase
                "E": case(row) 0:font8x8_row=8'h7E; 1:font8x8_row=8'h60; 2:font8x8_row=8'h60; 3:font8x8_row=8'h78; 4:font8x8_row=8'h60; 5:font8x8_row=8'h60; 6:font8x8_row=8'h7E; default:font8x8_row=8'h00; endcase
                "F": case(row) 0:font8x8_row=8'h7E; 1:font8x8_row=8'h60; 2:font8x8_row=8'h60; 3:font8x8_row=8'h78; 4:font8x8_row=8'h60; 5:font8x8_row=8'h60; 6:font8x8_row=8'h60; default:font8x8_row=8'h00; endcase
                "G": case(row) 0:font8x8_row=8'h3C; 1:font8x8_row=8'h66; 2:font8x8_row=8'h60; 3:font8x8_row=8'h6E; 4:font8x8_row=8'h66; 5:font8x8_row=8'h66; 6:font8x8_row=8'h3E; default:font8x8_row=8'h00; endcase
                "H": case(row) 0:font8x8_row=8'h66; 1:font8x8_row=8'h66; 2:font8x8_row=8'h66; 3:font8x8_row=8'h7E; 4:font8x8_row=8'h66; 5:font8x8_row=8'h66; 6:font8x8_row=8'h66; default:font8x8_row=8'h00; endcase
                "K": case(row) 0:font8x8_row=8'h66; 1:font8x8_row=8'h6C; 2:font8x8_row=8'h78; 3:font8x8_row=8'h70; 4:font8x8_row=8'h78; 5:font8x8_row=8'h6C; 6:font8x8_row=8'h66; default:font8x8_row=8'h00; endcase
                "L": case(row) 0:font8x8_row=8'h60; 1:font8x8_row=8'h60; 2:font8x8_row=8'h60; 3:font8x8_row=8'h60; 4:font8x8_row=8'h60; 5:font8x8_row=8'h60; 6:font8x8_row=8'h7E; default:font8x8_row=8'h00; endcase
                "M": case(row) 0:font8x8_row=8'h63; 1:font8x8_row=8'h77; 2:font8x8_row=8'h7F; 3:font8x8_row=8'h6B; 4:font8x8_row=8'h63; 5:font8x8_row=8'h63; 6:font8x8_row=8'h63; default:font8x8_row=8'h00; endcase
                "N": case(row) 0:font8x8_row=8'h66; 1:font8x8_row=8'h76; 2:font8x8_row=8'h7E; 3:font8x8_row=8'h7E; 4:font8x8_row=8'h6E; 5:font8x8_row=8'h66; 6:font8x8_row=8'h66; default:font8x8_row=8'h00; endcase
                "O": case(row) 0:font8x8_row=8'h3C; 1:font8x8_row=8'h66; 2:font8x8_row=8'h66; 3:font8x8_row=8'h66; 4:font8x8_row=8'h66; 5:font8x8_row=8'h66; 6:font8x8_row=8'h3C; default:font8x8_row=8'h00; endcase
                "R": case(row) 0:font8x8_row=8'h7C; 1:font8x8_row=8'h66; 2:font8x8_row=8'h66; 3:font8x8_row=8'h7C; 4:font8x8_row=8'h6C; 5:font8x8_row=8'h66; 6:font8x8_row=8'h66; default:font8x8_row=8'h00; endcase
                "S": case(row) 0:font8x8_row=8'h3C; 1:font8x8_row=8'h66; 2:font8x8_row=8'h60; 3:font8x8_row=8'h3C; 4:font8x8_row=8'h06; 5:font8x8_row=8'h66; 6:font8x8_row=8'h3C; default:font8x8_row=8'h00; endcase
                "V": case(row) 0:font8x8_row=8'h66; 1:font8x8_row=8'h66; 2:font8x8_row=8'h66; 3:font8x8_row=8'h66; 4:font8x8_row=8'h66; 5:font8x8_row=8'h3C; 6:font8x8_row=8'h18; default:font8x8_row=8'h00; endcase
                "W": case(row) 0:font8x8_row=8'h63; 1:font8x8_row=8'h63; 2:font8x8_row=8'h63; 3:font8x8_row=8'h6B; 4:font8x8_row=8'h7F; 5:font8x8_row=8'h77; 6:font8x8_row=8'h63; default:font8x8_row=8'h00; endcase
                "Z": case(row) 0:font8x8_row=8'h7E; 1:font8x8_row=8'h06; 2:font8x8_row=8'h0C; 3:font8x8_row=8'h18; 4:font8x8_row=8'h30; 5:font8x8_row=8'h60; 6:font8x8_row=8'h7E; default:font8x8_row=8'h00; endcase
                "[": case(row) 0:font8x8_row=8'h3C; 1:font8x8_row=8'h30; 2:font8x8_row=8'h30; 3:font8x8_row=8'h30; 4:font8x8_row=8'h30; 5:font8x8_row=8'h30; 6:font8x8_row=8'h3C; default:font8x8_row=8'h00; endcase
                "]": case(row) 0:font8x8_row=8'h3C; 1:font8x8_row=8'h0C; 2:font8x8_row=8'h0C; 3:font8x8_row=8'h0C; 4:font8x8_row=8'h0C; 5:font8x8_row=8'h0C; 6:font8x8_row=8'h3C; default:font8x8_row=8'h00; endcase
                ":": case(row) 1:font8x8_row=8'h18; 2:font8x8_row=8'h18; 4:font8x8_row=8'h18; 5:font8x8_row=8'h18; default:font8x8_row=8'h00; endcase
                "#": case(row) 0:font8x8_row=8'h7E; 1:font8x8_row=8'h7E; 2:font8x8_row=8'h7E; 3:font8x8_row=8'h7E; 4:font8x8_row=8'h7E; 5:font8x8_row=8'h7E; 6:font8x8_row=8'h7E; default:font8x8_row=8'h00; endcase
                ".": case(row) 5:font8x8_row=8'h18; 6:font8x8_row=8'h18; default:font8x8_row=8'h00; endcase
                default: font8x8_row = 8'h00;
            endcase
        end
    endfunction

    wire [7:0] glyph_bits = font8x8_row(ch_ascii, font_row);
    wire       px_on      = glyph_bits[3'd7 - font_col];
    wire       in_rssi    = (char_idx >= 6'd14) && (char_idx <= 6'd21);
    wire       in_status  = (char_idx >= 6'd45) && (char_idx <= 6'd48);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_out <= 8'd0;
            g_out <= 8'd0;
            b_out <= 8'd0;
        end else if (in_box) begin
            if (px_on) begin
                if (in_status) begin
                    // Bright green [LOCK], vivid orange-red [SNOW]
                    r_out <= sync_locked_r ? 8'd48  : 8'd255;
                    g_out <= sync_locked_r ? 8'd255 : 8'd80;
                    b_out <= sync_locked_r ? 8'd64  : 8'd48;
                end else if (in_rssi && ch_ascii == "#") begin
                    // Signal bar color: green (>=4), yellow (2-3), red (1)
                    r_out <= (rssi_bars_r >= 4'd4) ? 8'd64  : 8'd255;
                    g_out <= (rssi_bars_r >= 4'd2) ? 8'd240 : 8'd64;
                    b_out <= 8'd48;
                end else begin
                    // Crisp white text
                    r_out <= 8'd255;
                    g_out <= 8'd255;
                    b_out <= 8'd255;
                end
            end else begin
                // Translucent dark backdrop (25% luma) for crisp legibility over bright bars or snow
                r_out <= {2'b00, luma_in[7:2]};
                g_out <= {2'b00, luma_in[7:2]};
                b_out <= {2'b00, luma_in[7:2]};
            end
        end else begin
            // Untouched grayscale composite video
            r_out <= luma_in;
            g_out <= luma_in;
            b_out <= luma_in;
        end
    end

endmodule
