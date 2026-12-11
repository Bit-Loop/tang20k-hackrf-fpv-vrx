// =============================================================================
// 48-Channel 5.8 GHz Analog FPV Frequency LUT
// Bands (band_sel 0..5, ch_sel 0..7):
//   0: Raceband (R1..R8)   5658..5917 MHz
//   1: Fatshark (F1..F8)   5740..5880 MHz
//   2: Boscam A (A1..A8)   5865..5725 MHz
//   3: Boscam B (B1..B8)   5733..5866 MHz
//   4: Boscam E (E1..E8)   5705..5945 MHz
//   5: Lowband  (L1..L8)   5362..5621 MHz
//
// Outputs both channel center frequency (MHz) and HackRF -2.5 MHz LO offset
// parameters: F_LO = F_CH - 2,500,000 Hz = (ch_freq_mhz - 3) MHz + 500,000 Hz.
// =============================================================================
`timescale 1ns / 1ps

module fpv_channel_lut (
    input  wire [2:0]  band_sel,      // 0..5 (clamped to 0..5)
    input  wire [2:0]  ch_sel,        // 0..7
    output reg  [12:0] ch_freq_mhz,   // Channel center frequency (MHz)
    output wire [12:0] lo_freq_mhz,   // HackRF LO integer MHz (-2.5 MHz offset)
    output wire [31:0] lo_freq_hz,    // HackRF LO remainder Hz (500,000 Hz)
    output reg  [7:0]  band_ascii     // ASCII letter 'R','F','A','B','E','L'
);
    assign lo_freq_mhz = ch_freq_mhz - 13'd3;
    assign lo_freq_hz  = 32'd500_000;

    always @(*) begin
        case (band_sel)
            3'd0: begin // Raceband R1..R8
                band_ascii = "R";
                case (ch_sel)
                    3'd0: ch_freq_mhz = 13'd5658;
                    3'd1: ch_freq_mhz = 13'd5695;
                    3'd2: ch_freq_mhz = 13'd5732;
                    3'd3: ch_freq_mhz = 13'd5769;
                    3'd4: ch_freq_mhz = 13'd5806;
                    3'd5: ch_freq_mhz = 13'd5843;
                    3'd6: ch_freq_mhz = 13'd5880;
                    default: ch_freq_mhz = 13'd5917;
                endcase
            end
            3'd1: begin // Fatshark F1..F8
                band_ascii = "F";
                case (ch_sel)
                    3'd0: ch_freq_mhz = 13'd5740;
                    3'd1: ch_freq_mhz = 13'd5760;
                    3'd2: ch_freq_mhz = 13'd5780;
                    3'd3: ch_freq_mhz = 13'd5800;
                    3'd4: ch_freq_mhz = 13'd5820;
                    3'd5: ch_freq_mhz = 13'd5840;
                    3'd6: ch_freq_mhz = 13'd5860;
                    default: ch_freq_mhz = 13'd5880;
                endcase
            end
            3'd2: begin // Boscam A1..A8
                band_ascii = "A";
                case (ch_sel)
                    3'd0: ch_freq_mhz = 13'd5865;
                    3'd1: ch_freq_mhz = 13'd5845;
                    3'd2: ch_freq_mhz = 13'd5825;
                    3'd3: ch_freq_mhz = 13'd5805;
                    3'd4: ch_freq_mhz = 13'd5785;
                    3'd5: ch_freq_mhz = 13'd5765;
                    3'd6: ch_freq_mhz = 13'd5745;
                    default: ch_freq_mhz = 13'd5725;
                endcase
            end
            3'd3: begin // Boscam B1..B8
                band_ascii = "B";
                case (ch_sel)
                    3'd0: ch_freq_mhz = 13'd5733;
                    3'd1: ch_freq_mhz = 13'd5752;
                    3'd2: ch_freq_mhz = 13'd5771;
                    3'd3: ch_freq_mhz = 13'd5790;
                    3'd4: ch_freq_mhz = 13'd5809;
                    3'd5: ch_freq_mhz = 13'd5828;
                    3'd6: ch_freq_mhz = 13'd5847;
                    default: ch_freq_mhz = 13'd5866;
                endcase
            end
            3'd4: begin // Boscam E1..E8
                band_ascii = "E";
                case (ch_sel)
                    3'd0: ch_freq_mhz = 13'd5705;
                    3'd1: ch_freq_mhz = 13'd5685;
                    3'd2: ch_freq_mhz = 13'd5665;
                    3'd3: ch_freq_mhz = 13'd5645;
                    3'd4: ch_freq_mhz = 13'd5885;
                    3'd5: ch_freq_mhz = 13'd5905;
                    3'd6: ch_freq_mhz = 13'd5925;
                    default: ch_freq_mhz = 13'd5945;
                endcase
            end
            default: begin // Lowband L1..L8
                band_ascii = "L";
                case (ch_sel)
                    3'd0: ch_freq_mhz = 13'd5362;
                    3'd1: ch_freq_mhz = 13'd5399;
                    3'd2: ch_freq_mhz = 13'd5436;
                    3'd3: ch_freq_mhz = 13'd5473;
                    3'd4: ch_freq_mhz = 13'd5510;
                    3'd5: ch_freq_mhz = 13'd5547;
                    3'd6: ch_freq_mhz = 13'd5584;
                    default: ch_freq_mhz = 13'd5621;
                endcase
            end
        endcase
    end
endmodule
