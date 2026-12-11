// =============================================================================
// Bare-Metal USB 2.0 High-Speed ULPI Host & HackRF One Controller
// Target PHY: Microchip USB3317 (60 MHz ULPI) on Sipeed Tang Primer 20K Dock
// Target SDR: Great Scott Gadgets HackRF One (VID=0x1d50, PID=0x6089)
//
// Features:
//   - Always-on ref_clk (27 MHz) USB3317 active-low RESETB pulse generator
//     (avoids silicon deadlock since USB3317 stops ulpi_clk while RESETB=0).
//   - OTG_CTRL DpPulldown/DmPulldown + VBUS enable, FS/HS attach detection,
//     full USB 2.0 §7.1.7.5 HS Reset (>= RESET_HOLD_CYCLES) + Device Chirp-K +
//     single unbroken NOPID Host Chirp K-J-K-J-K-J (zero STP/SE0 gaps),
//     post-chirp SE0 idle period (T_DCHSE0 = 250 us default, 100..500 us spec),
//     and FUNC_CTRL HS normal mode (Xcvr=00, Term=0, OpMode=00).
//   - Unbroken 125 us microframe SOF scheduler (7,500 cycles @ 60 MHz) serviced
//     across enumeration, EP0 NAK retries, and live EP1 IN bulk streaming.
//   - Deterministic HackRF EP0 enumeration & libhackrf vendor control transfers
//     with VID=0x1d50/PID=0x6089 verification, DATA0/DATA1 toggling, TX+RX
//     CRC5/CRC16 verification, and spec-compliant USB 2.0 HS NAK/NYET handling:
//       * GET_DESCRIPTOR(Device), SET_ADDRESS(1), SET_CONFIGURATION(1)
//       * SAMPLE_RATE_SET (20 MSPS, bRequest=6, 0x40)
//       * BASEBAND_FILTER_BANDWIDTH_SET (15 MHz, bRequest=7, 0x40)
//       * AMP_ENABLE (bRequest=17, 0x40, default OFF, button toggleable)
//       * SET_LNA_GAIN (bRequest=19, bmRequestType=0xC0 Control-IN, wLength=1)
//       * SET_VGA_GAIN (bRequest=20, bmRequestType=0xC0 Control-IN, wLength=1)
//       * SET_FREQ (bRequest=16, 0x40, F_LO = F_CH - 2.5 MHz = -Fs/8 offset)
//       * SET_TRANSCEIVER_MODE (bRequest=1, 0x40, wValue=1 RX)
//   - Continuous 512-byte EP1 IN bulk streaming outputting signed int8 (I, Q)
//     pairs with RX CRC16 + RxError validation, duplicate-toggle filtering,
//     HostDisconnect recovery, and glitch-free mid-stream EP0 interleaving.
// =============================================================================
`timescale 1ns / 1ps

module usb_ulpi_host_hackrf #(
    parameter integer PHY_RST_CYCLES      = 2_700,   // 100 us active-low USB3317 RESETB @ 27 MHz ref_clk
    parameter integer RESET_HOLD_CYCLES   = 600_000, // 10 ms USB 2.0 T_DRST @ 60 MHz (overridden in sim)
    parameter integer CHIRP_K_MIN_CYCLES  = 60_000,  // 1 ms Device Chirp-K qualification @ 60 MHz
    parameter integer CHIRP_SYM_CYCLES    = 3_000,   // 50 us Host Chirp K/J symbol length @ 60 MHz
    parameter integer CHIRP_SE0_CYCLES    = 15_000,  // 250 us post-chirp SE0 idle (USB 2.0 T_DCHSE0: 100..500 us)
    parameter integer SOF_PERIOD_CYCLES   = 7_500    // 125 us microframe SOF @ 60 MHz
) (
    input  wire        ref_clk,          // Always-on 27 MHz reference clock (drives ulpi_rst!)
    input  wire        ulpi_clk,         // 60 MHz ULPI CLKOUT from USB3317
    input  wire        rst_n,            // Active-low async global reset

    // ULPI PHY Interface
    output reg         ulpi_rst,         // Active-low RESETB to USB3317 (driven in ref_clk domain)
    input  wire        ulpi_dir,
    input  wire        ulpi_nxt,
    output reg         ulpi_stp,
    input  wire [7:0]  ulpi_data_i,
    output reg  [7:0]  ulpi_data_o,
    output wire        ulpi_data_oe,

    // Tuning & RF Amp Control (ulpi_clk domain)
    input  wire [12:0] ch_freq_mhz,      // Selected 5.8 GHz FPV channel center (MHz)
    input  wire        tune_req,
    output reg         tune_ack,
    input  wire        amp_enable,       // 0=OFF (default), 1=ON
    input  wire        amp_req,
    output reg         amp_ack,

    // Live Hardware AGC Interface (ulpi_clk domain)
    input  wire [5:0]  agc_lna_db,       // {0, 8, 16, 24, 32, 40}
    input  wire [5:0]  agc_vga_db,       // 0..62 step 2
    input  wire        agc_req,
    output reg         agc_ack,

    // Signed 8-bit IQ Output Stream (ulpi_clk domain)
    output reg  signed [7:0] iq_i,
    output reg  signed [7:0] iq_q,
    output reg               iq_valid,

    // Status Outputs
    output reg         hs_connected,
    output reg         hackrf_ready,
    output reg         streaming_active,
    output reg  [15:0] rx_pkt_count,
    output reg  [15:0] sof_count
);

    // =========================================================================
    // 0. Always-On ref_clk Domain: USB3317 Active-Low RESETB Generator
    //    CRITICAL: USB3317 stops/tri-states CLKOUT (ulpi_clk) while RESETB=0,
    //    so ulpi_rst MUST be timed off the independent 27 MHz crystal clock!
    // =========================================================================
    reg [15:0] phy_rst_cnt;

    always @(posedge ref_clk or negedge rst_n) begin
        if (!rst_n) begin
            phy_rst_cnt <= 16'd0;
            ulpi_rst    <= 1'b0;
        end else if (phy_rst_cnt >= (PHY_RST_CYCLES - 1)) begin
            ulpi_rst    <= 1'b1;
        end else begin
            phy_rst_cnt <= phy_rst_cnt + 16'd1;
            ulpi_rst    <= 1'b0;
        end
    end

    // Synchronize ulpi_rst release into ulpi_clk domain
    reg [1:0] ulpi_rst_sync;
    always @(posedge ulpi_clk or negedge rst_n) begin
        if (!rst_n)
            ulpi_rst_sync <= 2'b00;
        else
            ulpi_rst_sync <= {ulpi_rst_sync[0], ulpi_rst};
    end
    wire phy_rst_released = ulpi_rst_sync[1];

    // =========================================================================
    // USB PID Constants (4-bit lower nibble)
    // =========================================================================
    localparam [3:0] PID_NOPID = 4'h0;
    localparam [3:0] PID_OUT   = 4'h1;
    localparam [3:0] PID_ACK   = 4'h2;
    localparam [3:0] PID_DATA0 = 4'h3;
    localparam [3:0] PID_SOF   = 4'h5;
    localparam [3:0] PID_NYET  = 4'h6;
    localparam [3:0] PID_IN    = 4'h9;
    localparam [3:0] PID_NAK   = 4'hA;
    localparam [3:0] PID_DATA1 = 4'hB;
    localparam [3:0] PID_SETUP = 4'hD;
    localparam [3:0] PID_STALL = 4'hE;

    // ULPI Register Addresses
    localparam [5:0] ULPI_REG_FUNC_CTRL = 6'h04;
    localparam [5:0] ULPI_REG_OTG_CTRL  = 6'h0A;

    // =========================================================================
    // Combinational USB CRC5 & CRC16 Functions
    // =========================================================================
    function [4:0] calc_crc5;
        input [10:0] d;
        reg [4:0] crc;
        reg [4:0] inv;
        integer k;
        begin
            crc = 5'h1F;
            for (k = 0; k < 11; k = k + 1) begin
                if (d[k] ^ crc[4])
                    crc = {crc[3:0], 1'b0} ^ 5'h05;
                else
                    crc = {crc[3:0], 1'b0};
            end
            inv = ~crc;
            calc_crc5 = {inv[0], inv[1], inv[2], inv[3], inv[4]};
        end
    endfunction

    function [15:0] crc16_step;
        input [15:0] c;
        input [7:0]  b;
        reg [15:0] crc;
        integer k;
        begin
            crc = c;
            for (k = 0; k < 8; k = k + 1) begin
                if (b[k] ^ crc[15])
                    crc = {crc[14:0], 1'b0} ^ 16'h8005;
                else
                    crc = {crc[14:0], 1'b0};
            end
            crc16_step = crc;
        end
    endfunction

    function [15:0] crc16_finish;
        input [15:0] c;
        reg [15:0] inv;
        integer k;
        begin
            inv = ~c;
            for (k = 0; k < 16; k = k + 1)
                crc16_finish[k] = inv[15 - k];
        end
    endfunction

    // =========================================================================
    // ULPI Bus Turnaround & RXCMD / USB Packet Receiver (with RX CRC16 Check)
    // =========================================================================
    reg       dir_d;
    wire      turnaround = ulpi_dir ^ dir_d;
    assign    ulpi_data_oe = ~ulpi_dir & ~dir_d;

    reg [1:0]  linestate;
    reg        rx_active;
    reg        rx_pkt_done;
    reg        rx_err_seen;
    reg        host_disc_pulse;
    reg [3:0]  rx_pid4;
    reg        rx_pid_valid;
    reg [10:0] rx_byte_cnt;
    reg [15:0] rx_crc16;
    reg [7:0]  rx_pipe0, rx_pipe1; // 2-byte pipeline strips trailing CRC16 cleanly
    reg        rx_iq_en;           // High when receiving EP1 IN bulk DATA packet
    reg        rx_desc_en;         // High when receiving GET_DESCRIPTOR(Device)
    reg        rx_is_q_byte;
    reg signed [7:0] rx_i_hold;

    // Device Descriptor VID/PID capture registers (HackRF One: VID=0x1d50, PID=0x6089)
    reg [7:0]  desc_b8, desc_b9, desc_b10, desc_b11;
    wire       vid_pid_ok = ({desc_b9, desc_b8} == 16'h1D50) && ({desc_b11, desc_b10} == 16'h6089);

    // USB 2.0 CRC16 receiver residue for any valid DATA packet (payload + 2B CRC16) is 16'h800D
    wire       rx_crc_ok = (rx_byte_cnt >= 11'd3) && (rx_crc16 == 16'h800D);

    reg        ep1_toggle;
    wire [3:0] ep1_expected_pid = ep1_toggle ? PID_DATA1 : PID_DATA0;

    always @(posedge ulpi_clk or negedge rst_n) begin
        if (!rst_n) begin
            dir_d           <= 1'b0;
            linestate       <= 2'b00;
            rx_active       <= 1'b0;
            rx_pkt_done     <= 1'b0;
            rx_err_seen     <= 1'b0;
            host_disc_pulse <= 1'b0;
            rx_pid4         <= 4'h0;
            rx_pid_valid    <= 1'b0;
            rx_byte_cnt     <= 11'd0;
            rx_crc16        <= 16'hFFFF;
            rx_pipe0        <= 8'd0;
            rx_pipe1        <= 8'd0;
            rx_is_q_byte    <= 1'b0;
            rx_i_hold       <= 8'sd0;
            desc_b8         <= 8'd0;
            desc_b9         <= 8'd0;
            desc_b10        <= 8'd0;
            desc_b11        <= 8'd0;
            iq_i            <= 8'sd0;
            iq_q            <= 8'sd0;
            iq_valid        <= 1'b0;
        end else begin
            dir_d           <= ulpi_dir;
            rx_pkt_done     <= 1'b0;
            host_disc_pulse <= 1'b0;
            iq_valid        <= 1'b0;

            if (ulpi_dir && !turnaround) begin
                if (!ulpi_nxt) begin
                    // RXCMD byte: [1:0]=LineState, [3:2]=VbusState, [5:4]=RxEvent
                    linestate <= ulpi_data_i[1:0];
                    case (ulpi_data_i[5:4])
                        2'b01: begin // RxActive=1, RxError=0
                            if (!rx_active) begin
                                rx_active    <= 1'b1;
                                rx_err_seen  <= 1'b0;
                                rx_byte_cnt  <= 11'd0;
                                rx_pid_valid <= 1'b0;
                                rx_crc16     <= 16'hFFFF;
                                rx_is_q_byte <= 1'b0;
                            end
                        end
                        2'b11: begin // RxActive=1, RxError=1
                            rx_err_seen <= 1'b1;
                        end
                        2'b10: begin // HostDisconnect!
                            host_disc_pulse <= 1'b1;
                            desc_b8         <= 8'd0;
                            desc_b9         <= 8'd0;
                            desc_b10        <= 8'd0;
                            desc_b11        <= 8'd0;
                            if (rx_active) begin
                                rx_active   <= 1'b0;
                                rx_err_seen <= 1'b1;
                                rx_pkt_done <= 1'b1;
                            end
                        end
                        default: begin // 2'b00: Idle / EOP
                            if (rx_active) begin
                                rx_active   <= 1'b0;
                                rx_pkt_done <= 1'b1;
                            end
                        end
                    endcase
                end else begin
                    // USB RX Packet Data Byte
                    if (rx_byte_cnt == 11'd0) begin
                        rx_pid4      <= ulpi_data_i[3:0];
                        rx_pid_valid <= (ulpi_data_i[7:4] == ~ulpi_data_i[3:0]);
                        rx_crc16     <= 16'hFFFF;
                    end else begin
                        rx_crc16 <= crc16_step(rx_crc16, ulpi_data_i);
                        rx_pipe0 <= ulpi_data_i;
                        rx_pipe1 <= rx_pipe0;

                        // Capture HackRF Device Descriptor VID (bytes 8..9) & PID (bytes 10..11)
                        if (rx_desc_en && rx_pid_valid && (rx_pid4 == PID_DATA1 || rx_pid4 == PID_DATA0)) begin
                            case (rx_byte_cnt)
                                11'd9:  desc_b8  <= ulpi_data_i;
                                11'd10: desc_b9  <= ulpi_data_i;
                                11'd11: desc_b10 <= ulpi_data_i;
                                11'd12: desc_b11 <= ulpi_data_i;
                                default: ;
                            endcase
                        end

                        // Stream EP1 IN IQ pairs ONLY when DATA0/DATA1 toggle matches expected!
                        // (Completely blocks duplicate-toggle packets right at PID byte 0.)
                        if (rx_byte_cnt >= 11'd3 && rx_iq_en &&
                            rx_pid_valid && (rx_pid4 == ep1_expected_pid)) begin
                            if (!rx_is_q_byte) begin
                                rx_i_hold    <= $signed(rx_pipe1);
                                rx_is_q_byte <= 1'b1;
                            end else begin
                                iq_i         <= rx_i_hold;
                                iq_q         <= $signed(rx_pipe1);
                                iq_valid     <= 1'b1;
                                rx_is_q_byte <= 1'b0;
                            end
                        end
                    end
                    rx_byte_cnt <= rx_byte_cnt + 11'd1;
                end
            end else if (!ulpi_dir && rx_active) begin
                rx_active   <= 1'b0;
                rx_pkt_done <= 1'b1;
            end
        end
    end

    // =========================================================================
    // Microframe 125 us SOF Timer (7,500 cycles @ 60 MHz)
    // =========================================================================
    reg [13:0] sof_timer;
    reg        sof_due;
    reg [13:0] uframe_cnt; // [13:3] = 11-bit USB frame number (8 microframes/frame)
    reg        sof_sent_pulse;

    always @(posedge ulpi_clk or negedge rst_n) begin
        if (!rst_n) begin
            sof_timer  <= 14'd0;
            sof_due    <= 1'b0;
            uframe_cnt <= 14'd0;
            sof_count  <= 16'd0;
        end else if (!hs_connected) begin
            sof_timer  <= 14'd0;
            sof_due    <= 1'b0;
            uframe_cnt <= 14'd0;
            sof_count  <= 16'd0;
        end else begin
            if (sof_sent_pulse) begin
                sof_due    <= 1'b0;
                uframe_cnt <= uframe_cnt + 14'd1;
                sof_count  <= sof_count + 16'd1;
            end
            if (sof_timer >= (SOF_PERIOD_CYCLES - 1)) begin
                sof_timer <= 14'd0;
                sof_due   <= 1'b1;
            end else begin
                sof_timer <= sof_timer + 14'd1;
            end
        end
    end

    // =========================================================================
    // USB 2.0 HS Bus Reset Duration Timer (T_DRST >= RESET_HOLD_CYCLES = 10 ms)
    // =========================================================================
    reg        reset_timer_run;
    reg [19:0] reset_timer;
    wire       reset_hold_met = (reset_timer >= RESET_HOLD_CYCLES[19:0]);

    always @(posedge ulpi_clk or negedge rst_n) begin
        if (!rst_n) begin
            reset_timer <= 20'd0;
        end else if (!reset_timer_run) begin
            reset_timer <= 20'd0;
        end else if (!reset_hold_met) begin
            reset_timer <= reset_timer + 20'd1;
        end
    end

    // =========================================================================
    // Low-Level ULPI TX Engine
    // Operations:
    //   TX_OP_REGW  : Write ULPI register (tx_reg_addr, tx_reg_val)
    //   TX_OP_CHIRP : Single unbroken NOPID stream alternating K (0x00) / J (0xFF)
    //                 every CHIRP_SYM_CYCLES bytes until >= 6 symbols AND T_DRST met!
    //   TX_OP_TOK   : Send Token/SOF packet (tx_pid4, tx_tok_field11)
    //   TX_OP_HSHK  : Send Handshake packet (tx_pid4, 0 payload)
    //   TX_OP_DATA  : Send DATA0/DATA1 packet (tx_pid4, tx_data_len, tx_buf[0..7])
    // =========================================================================
    localparam [2:0] TX_OP_NONE  = 3'd0;
    localparam [2:0] TX_OP_REGW  = 3'd1;
    localparam [2:0] TX_OP_CHIRP = 3'd2;
    localparam [2:0] TX_OP_TOK   = 3'd3;
    localparam [2:0] TX_OP_HSHK  = 3'd4;
    localparam [2:0] TX_OP_DATA  = 3'd5;

    localparam [2:0] TXS_IDLE = 3'd0;
    localparam [2:0] TXS_CMD  = 3'd1;
    localparam [2:0] TXS_BODY = 3'd2;
    localparam [2:0] TXS_CRC0 = 3'd3;
    localparam [2:0] TXS_CRC1 = 3'd4;
    localparam [2:0] TXS_STP  = 3'd5;

    reg [2:0]  tx_state;
    reg [2:0]  tx_op_req;
    reg        tx_start;
    reg        tx_done;

    reg [5:0]  tx_reg_addr;
    reg [7:0]  tx_reg_val;
    reg [3:0]  tx_pid4;
    reg [10:0] tx_tok_field11;
    reg [3:0]  tx_data_len;
    reg [7:0]  tx_buf [0:7];

    // =========================================================================
    // Main Host Controller FSM State Constants (declared before TX engine for disc_abort)
    // =========================================================================
    localparam [5:0] ST_WAIT_PHY_READY   = 6'd0;
    localparam [5:0] ST_WR_OTG           = 6'd1;
    localparam [5:0] ST_WR_FUNC_FS       = 6'd2;
    localparam [5:0] ST_WAIT_ATTACH      = 6'd3;
    localparam [5:0] ST_WR_FUNC_HS_RST   = 6'd4;
    localparam [5:0] ST_WAIT_CHIRP_K     = 6'd5;
    localparam [5:0] ST_WAIT_CHIRP_K_END = 6'd6;
    localparam [5:0] ST_HOST_CHIRP       = 6'd7;
    localparam [5:0] ST_POST_CHIRP_SE0   = 6'd8;
    localparam [5:0] ST_WR_FUNC_HS_NORM  = 6'd9;

    // Control transfer sub-states
    localparam [5:0] ST_CTRL_LOAD        = 6'd10;
    localparam [5:0] ST_CTRL_SETUP_TOK   = 6'd11;
    localparam [5:0] ST_CTRL_SETUP_DATA  = 6'd12;
    localparam [5:0] ST_CTRL_SETUP_ACK   = 6'd13;
    localparam [5:0] ST_CTRL_DATA_TOK    = 6'd14;
    localparam [5:0] ST_CTRL_DATA_OUT    = 6'd15;
    localparam [5:0] ST_CTRL_DATA_WAIT   = 6'd16;
    localparam [5:0] ST_CTRL_DATA_ACK    = 6'd17;
    localparam [5:0] ST_CTRL_STAT_TOK    = 6'd18;
    localparam [5:0] ST_CTRL_STAT_OUT    = 6'd19;
    localparam [5:0] ST_CTRL_STAT_WAIT   = 6'd20;
    localparam [5:0] ST_CTRL_STAT_ACK    = 6'd21;
    localparam [5:0] ST_CTRL_RETRY_WAIT  = 6'd22;
    localparam [5:0] ST_CTRL_DONE        = 6'd23;

    // Live streaming & scheduler states
    localparam [5:0] ST_SCHED            = 6'd24;
    localparam [5:0] ST_SEND_SOF         = 6'd25;
    localparam [5:0] ST_BULK_IN_TOK      = 6'd26;
    localparam [5:0] ST_BULK_IN_WAIT     = 6'd27;
    localparam [5:0] ST_BULK_IN_ACK      = 6'd28;
    localparam [5:0] ST_BULK_BACKOFF     = 6'd29;
    localparam [5:0] ST_DISC_RECOVER     = 6'd30;

    reg [5:0]  state;

    reg [15:0] tx_idx;
    reg        chirp_is_j;
    reg [3:0]  chirp_sym_cnt;
    reg [15:0] tx_crc16;
    wire [4:0]  tx_tok_crc5     = calc_crc5(tx_tok_field11);
    wire [15:0] tx_crc16_fin    = crc16_finish(tx_crc16);
    wire        in_hs_handshake = (state == ST_WR_FUNC_HS_RST)   ||
                                  (state == ST_WAIT_CHIRP_K)     ||
                                  (state == ST_WAIT_CHIRP_K_END) ||
                                  (state == ST_HOST_CHIRP)       ||
                                  (state == ST_POST_CHIRP_SE0)   ||
                                  (state == ST_WR_FUNC_HS_NORM);
    wire        disc_abort      = (hs_connected || in_hs_handshake) && host_disc_pulse;

    always @(posedge ulpi_clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_state      <= TXS_IDLE;
            tx_done       <= 1'b0;
            ulpi_stp      <= 1'b0;
            ulpi_data_o   <= 8'h00;
            tx_idx        <= 16'd0;
            chirp_is_j    <= 1'b0;
            chirp_sym_cnt <= 4'd0;
            tx_crc16      <= 16'hFFFF;
        end else if (disc_abort) begin
            // Abort any active TX (including TXS_STP) on HostDisconnect so no stale tx_done leaks
            tx_state      <= TXS_IDLE;
            tx_done       <= 1'b0;
            ulpi_stp      <= 1'b0;
            ulpi_data_o   <= 8'h00;
        end else begin
            tx_done  <= 1'b0;
            ulpi_stp <= 1'b0;

            case (tx_state)
                TXS_IDLE: begin
                    ulpi_data_o <= 8'h00;
                    if (tx_start && !ulpi_dir && !dir_d) begin
                        tx_idx        <= 16'd0;
                        chirp_is_j    <= 1'b0; // Start Host Chirp with K (0x00)
                        chirp_sym_cnt <= 4'd0;
                        tx_crc16      <= 16'hFFFF;
                        case (tx_op_req)
                            TX_OP_REGW:  ulpi_data_o <= {2'b10, tx_reg_addr};
                            TX_OP_CHIRP: ulpi_data_o <= {4'b0100, PID_NOPID};
                            TX_OP_TOK,
                            TX_OP_HSHK,
                            TX_OP_DATA:  ulpi_data_o <= {4'b0100, tx_pid4};
                            default:     ulpi_data_o <= 8'h00;
                        endcase
                        tx_state <= TXS_CMD;
                    end
                end

                TXS_CMD: begin
                    if (ulpi_dir) begin
                        ulpi_data_o <= 8'h00;
                        tx_state    <= TXS_IDLE;
                    end else if (ulpi_nxt) begin
                        case (tx_op_req)
                            TX_OP_REGW: begin
                                ulpi_data_o <= tx_reg_val;
                                tx_state    <= TXS_BODY;
                            end
                            TX_OP_CHIRP: begin
                                // Byte 0 of first Host Chirp K (0x00)
                                ulpi_data_o <= 8'h00;
                                tx_idx      <= 16'd1;
                                tx_state    <= TXS_BODY;
                            end
                            TX_OP_TOK: begin
                                ulpi_data_o <= tx_tok_field11[7:0];
                                tx_idx      <= 16'd0;
                                tx_state    <= TXS_BODY;
                            end
                            TX_OP_HSHK: begin
                                ulpi_data_o <= 8'h00;
                                ulpi_stp    <= 1'b1;
                                tx_state    <= TXS_STP;
                            end
                            TX_OP_DATA: begin
                                if (tx_data_len == 4'd0) begin
                                    ulpi_data_o <= tx_crc16_fin[7:0];
                                    tx_state    <= TXS_CRC0;
                                end else begin
                                    ulpi_data_o <= tx_buf[0];
                                    tx_crc16    <= crc16_step(16'hFFFF, tx_buf[0]);
                                    tx_idx      <= 16'd1;
                                    tx_state    <= TXS_BODY;
                                end
                            end
                            default: tx_state <= TXS_IDLE;
                        endcase
                    end
                end

                TXS_BODY: begin
                    if (ulpi_dir) begin
                        ulpi_data_o <= 8'h00;
                        tx_state    <= TXS_IDLE;
                    end else if (ulpi_nxt) begin
                        case (tx_op_req)
                            TX_OP_REGW: begin
                                ulpi_data_o <= 8'h00;
                                ulpi_stp    <= 1'b1;
                                tx_state    <= TXS_STP;
                            end
                            TX_OP_CHIRP: begin
                                // Single continuous NOPID stream: K(0x00) <-> J(0xFF) with ZERO STP gaps!
                                if (tx_idx >= CHIRP_SYM_CYCLES[15:0]) begin
                                    if (chirp_is_j && (chirp_sym_cnt >= 4'd5) && reset_hold_met) begin
                                        // >= 3 K-J pairs completed (ending on J) AND T_DRST met -> single STP!
                                        ulpi_data_o <= 8'h00;
                                        ulpi_stp    <= 1'b1;
                                        tx_state    <= TXS_STP;
                                    end else begin
                                        // Seamlessly flip K <-> J on the very next byte (no SE0 break!)
                                        chirp_is_j  <= ~chirp_is_j;
                                        ulpi_data_o <= chirp_is_j ? 8'h00 : 8'hFF;
                                        tx_idx      <= 16'd1;
                                        if (chirp_sym_cnt < 4'd15)
                                            chirp_sym_cnt <= chirp_sym_cnt + 4'd1;
                                    end
                                end else begin
                                    ulpi_data_o <= chirp_is_j ? 8'hFF : 8'h00;
                                    tx_idx      <= tx_idx + 16'd1;
                                end
                            end
                            TX_OP_TOK: begin
                                if (tx_idx == 16'd0) begin
                                    ulpi_data_o <= {tx_tok_crc5, tx_tok_field11[10:8]};
                                    tx_idx      <= 16'd1;
                                end else begin
                                    ulpi_data_o <= 8'h00;
                                    ulpi_stp    <= 1'b1;
                                    tx_state    <= TXS_STP;
                                end
                            end
                            TX_OP_DATA: begin
                                if (tx_idx < {12'd0, tx_data_len}) begin
                                    ulpi_data_o <= tx_buf[tx_idx[2:0]];
                                    tx_crc16    <= crc16_step(tx_crc16, tx_buf[tx_idx[2:0]]);
                                    tx_idx      <= tx_idx + 16'd1;
                                end else begin
                                    ulpi_data_o <= tx_crc16_fin[7:0];
                                    tx_state    <= TXS_CRC0;
                                end
                            end
                            default: tx_state <= TXS_IDLE;
                        endcase
                    end
                end

                TXS_CRC0: begin
                    if (ulpi_dir) begin
                        ulpi_data_o <= 8'h00;
                        tx_state    <= TXS_IDLE;
                    end else if (ulpi_nxt) begin
                        ulpi_data_o <= tx_crc16_fin[15:8];
                        tx_state    <= TXS_CRC1;
                    end
                end

                TXS_CRC1: begin
                    if (ulpi_dir) begin
                        ulpi_data_o <= 8'h00;
                        tx_state    <= TXS_IDLE;
                    end else if (ulpi_nxt) begin
                        ulpi_data_o <= 8'h00;
                        ulpi_stp    <= 1'b1;
                        tx_state    <= TXS_STP;
                    end
                end

                TXS_STP: begin
                    ulpi_data_o <= 8'h00;
                    tx_done     <= 1'b1;
                    tx_state    <= TXS_IDLE;
                end

                default: tx_state <= TXS_IDLE;
            endcase
        end
    end

    // =========================================================================
    // Latch External Mid-Stream Requests (AGC, Channel Tune, RF Amp)
    // =========================================================================
    reg        agc_pend;
    reg [5:0]  agc_lna_latched;
    reg [5:0]  agc_vga_latched;
    reg        tune_pend;
    reg [12:0] tune_freq_latched;
    reg        amp_pend;
    reg        amp_en_latched;

    reg        clr_agc_pend;
    reg        clr_tune_pend;
    reg        clr_amp_pend;

    always @(posedge ulpi_clk or negedge rst_n) begin
        if (!rst_n) begin
            agc_pend          <= 1'b0;
            agc_lna_latched   <= 6'd24;
            agc_vga_latched   <= 6'd20;
            tune_pend         <= 1'b0;
            tune_freq_latched <= 13'd5658;
            amp_pend          <= 1'b0;
            amp_en_latched    <= 1'b0;
        end else begin
            if (clr_agc_pend || !hs_connected)
                agc_pend <= 1'b0;
            else if (agc_req && hackrf_ready && !agc_pend) begin
                agc_pend        <= 1'b1;
                agc_lna_latched <= agc_lna_db;
                agc_vga_latched <= agc_vga_db;
            end

            if (clr_tune_pend || !hs_connected)
                tune_pend <= 1'b0;
            else if (tune_req && hackrf_ready && !tune_pend) begin
                tune_pend         <= 1'b1;
                tune_freq_latched <= ch_freq_mhz;
            end

            if (clr_amp_pend || !hs_connected)
                amp_pend <= 1'b0;
            else if (amp_req && hackrf_ready && !amp_pend) begin
                amp_pend       <= 1'b1;
                amp_en_latched <= amp_enable;
            end
        end
    end

    // =========================================================================
    // Main Host Controller + HackRF Enumeration + Streaming FSM
    // =========================================================================
    // Enumeration / Control Command IDs
    localparam [3:0] CMD_GET_DESC      = 4'd0;
    localparam [3:0] CMD_SET_ADDR      = 4'd1;
    localparam [3:0] CMD_SET_CFG       = 4'd2;
    localparam [3:0] CMD_SAMPLE_RATE   = 4'd3;
    localparam [3:0] CMD_FILTER_BW     = 4'd4;
    localparam [3:0] CMD_AMP_INIT      = 4'd5;
    localparam [3:0] CMD_LNA_INIT      = 4'd6;
    localparam [3:0] CMD_VGA_INIT      = 4'd7;
    localparam [3:0] CMD_FREQ_INIT     = 4'd8;
    localparam [3:0] CMD_RX_MODE       = 4'd9;
    localparam [3:0] CMD_LIVE_LNA      = 4'd10;
    localparam [3:0] CMD_LIVE_VGA      = 4'd11;
    localparam [3:0] CMD_LIVE_FREQ     = 4'd12;
    localparam [3:0] CMD_LIVE_AMP      = 4'd13;

    reg [5:0]  retry_target_state;
    reg [5:0]  sof_return_state;
    reg [3:0]  cmd_id;
    reg [19:0] timer;
    reg [6:0]  dev_addr;

    // Control transfer descriptor registers
    reg [7:0]  c_setup [0:7];
    reg [7:0]  c_odata [0:7];
    reg        c_is_in;
    reg [7:0]  c_wlen;

    // Helper LO frequency calculation: F_LO = F_CH - 2.5 MHz = (ch_freq_mhz - 3) MHz + 500,000 Hz
    wire [12:0] cur_ch_mhz   = (cmd_id == CMD_LIVE_FREQ) ? tune_freq_latched : ch_freq_mhz;
    wire [31:0] lo_mhz_u32   = {19'd0, (cur_ch_mhz - 13'd3)};
    wire [31:0] lo_hz_rem32  = 32'd500_000;
    wire [5:0]  cur_lna_db   = (cmd_id == CMD_LIVE_LNA) ? agc_lna_latched : agc_lna_db;
    wire [5:0]  cur_vga_db   = (cmd_id == CMD_LIVE_VGA) ? agc_vga_latched : agc_vga_db;
    wire        cur_amp_en   = (cmd_id == CMD_LIVE_AMP) ? amp_en_latched  : amp_enable;

    // 15,000,000 Hz = 0x00E4_E1C0 -> wValue = 0xE1C0, wIndex = 0x00E4
    localparam [15:0] BW_15M_WVAL = 16'hE1C0;
    localparam [15:0] BW_15M_WIDX = 16'h00E4;

    // 20,000,000 Hz = 0x0131_2D00
    localparam [31:0] SR_20M_HZ   = 32'd20_000_000;

    always @(posedge ulpi_clk or negedge rst_n) begin
        if (!rst_n) begin
            state              <= ST_WAIT_PHY_READY;
            retry_target_state <= ST_SCHED;
            sof_return_state   <= ST_CTRL_LOAD;
            cmd_id             <= CMD_GET_DESC;
            timer              <= 20'd0;
            dev_addr           <= 7'd0;
            ep1_toggle         <= 1'b0;
            reset_timer_run    <= 1'b0;
            hs_connected       <= 1'b0;
            hackrf_ready       <= 1'b0;
            streaming_active   <= 1'b0;
            rx_pkt_count       <= 16'd0;
            rx_iq_en           <= 1'b0;
            rx_desc_en         <= 1'b0;
            tx_op_req          <= TX_OP_NONE;
            tx_start           <= 1'b0;
            tx_reg_addr        <= 6'd0;
            tx_reg_val         <= 8'd0;
            tx_pid4            <= 4'd0;
            tx_tok_field11     <= 11'd0;
            tx_data_len        <= 4'd0;
            sof_sent_pulse     <= 1'b0;
            agc_ack            <= 1'b0;
            tune_ack           <= 1'b0;
            amp_ack            <= 1'b0;
            clr_agc_pend       <= 1'b0;
            clr_tune_pend      <= 1'b0;
            clr_amp_pend       <= 1'b0;
            c_is_in            <= 1'b0;
            c_wlen             <= 8'd0;
        end else begin
            tx_start       <= 1'b0;
            sof_sent_pulse <= 1'b0;
            agc_ack        <= 1'b0;
            tune_ack       <= 1'b0;
            amp_ack        <= 1'b0;
            clr_agc_pend   <= 1'b0;
            clr_tune_pend  <= 1'b0;
            clr_amp_pend   <= 1'b0;

            // Global USB HostDisconnect handler (RXCMD[5:4] == 2'b10) -> automatic re-enumeration!
            // Route through ST_DISC_RECOVER so any aborted TX (including TXS_STP) clears cleanly
            // before launching FUNC_CTRL = 0x45 in ST_WR_FUNC_FS.
            if (disc_abort) begin
                hs_connected     <= 1'b0;
                hackrf_ready     <= 1'b0;
                streaming_active <= 1'b0;
                rx_iq_en         <= 1'b0;
                rx_desc_en       <= 1'b0;
                reset_timer_run  <= 1'b0;
                dev_addr         <= 7'd0;
                ep1_toggle       <= 1'b0;
                cmd_id           <= CMD_GET_DESC;
                timer            <= 20'd0;
                state            <= ST_DISC_RECOVER;
            end else case (state)
                // -------------------------------------------------------------
                // ULPI PHY Bring-Up & USB 2.0 High-Speed Chirp Handshake
                // -------------------------------------------------------------
                ST_WAIT_PHY_READY: begin
                    reset_timer_run <= 1'b0;
                    if (phy_rst_released && !ulpi_dir && !dir_d) begin
                        if (timer >= 20'd8) begin
                            timer       <= 20'd0;
                            tx_op_req   <= TX_OP_REGW;
                            tx_reg_addr <= ULPI_REG_OTG_CTRL;
                            // DrvVbusExt=1, DrvVbus=1, DpPulldown=1, DmPulldown=1
                            tx_reg_val  <= 8'h66;
                            tx_start    <= 1'b1;
                            state       <= ST_WR_OTG;
                        end else begin
                            timer <= timer + 20'd1;
                        end
                    end
                end

                ST_WR_OTG: begin
                    if (tx_done) begin
                        tx_op_req   <= TX_OP_REGW;
                        tx_reg_addr <= ULPI_REG_FUNC_CTRL;
                        // SuspendM=1, TermSelect=1, XcvrSelect=01 (FS attach detect)
                        tx_reg_val  <= 8'h45;
                        tx_start    <= 1'b1;
                        state       <= ST_WR_FUNC_FS;
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                ST_WR_FUNC_FS: begin
                    if (tx_done) begin
                        timer <= 20'd0;
                        state <= ST_WAIT_ATTACH;
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                ST_WAIT_ATTACH: begin
                    // Detect FS/HS device pull-up (J-state: LineState == 2'b01)
                    if (linestate == 2'b01) begin
                        if (timer >= 20'd16) begin
                            timer       <= 20'd0;
                            tx_op_req   <= TX_OP_REGW;
                            tx_reg_addr <= ULPI_REG_FUNC_CTRL;
                            // HS Reset SE0: SuspendM=1, OpMode=10 (no bitstuff/NRZI), Term=0, Xcvr=00
                            tx_reg_val  <= 8'h50;
                            tx_start    <= 1'b1;
                            state       <= ST_WR_FUNC_HS_RST;
                        end else begin
                            timer <= timer + 20'd1;
                        end
                    end else begin
                        timer <= 20'd0;
                    end
                end

                ST_WR_FUNC_HS_RST: begin
                    if (tx_done) begin
                        reset_timer_run <= 1'b1; // Start T_DRST >= RESET_HOLD_CYCLES timer
                        timer           <= 20'd0;
                        state           <= ST_WAIT_CHIRP_K;
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                ST_WAIT_CHIRP_K: begin
                    // Qualify Device Chirp-K (LineState == 2'b10); recover to FS attach if T_DRST expires
                    if (reset_hold_met) begin
                        reset_timer_run <= 1'b0;
                        timer           <= 20'd0;
                        state           <= ST_DISC_RECOVER;
                    end else if (linestate == 2'b10) begin
                        if (timer >= (CHIRP_K_MIN_CYCLES - 1)) begin
                            timer <= 20'd0;
                            state <= ST_WAIT_CHIRP_K_END;
                        end else begin
                            timer <= timer + 20'd1;
                        end
                    end else begin
                        timer <= 20'd0;
                    end
                end

                ST_WAIT_CHIRP_K_END: begin
                    if (reset_hold_met) begin
                        reset_timer_run <= 1'b0;
                        timer           <= 20'd0;
                        state           <= ST_DISC_RECOVER;
                    end else if (linestate == 2'b00) begin
                        // Launch SINGLE unbroken NOPID Host Chirp K-J-K-J-K-J stream!
                        tx_op_req <= TX_OP_CHIRP;
                        tx_start  <= 1'b1;
                        state     <= ST_HOST_CHIRP;
                    end
                end

                ST_HOST_CHIRP: begin
                    if (tx_done) begin
                        // USB 2.0 §7.1.7.5: Hold SE0 idle for T_DCHSE0 (100..500 us) after
                        // Host Chirp K-J ends before switching FUNC_CTRL to HS normal (0x40) / SOF.
                        timer <= 20'd0;
                        state <= ST_POST_CHIRP_SE0;
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                ST_POST_CHIRP_SE0: begin
                    if ((timer + 20'd1) >= CHIRP_SE0_CYCLES[19:0]) begin
                        // Post-chirp SE0 idle complete -> switch FUNC_CTRL to HS Normal Mode (0x40)
                        // SuspendM=1, OpMode=00, TermSelect=0, XcvrSelect=00 -> 8'h40
                        reset_timer_run <= 1'b0;
                        timer           <= 20'd0;
                        tx_op_req       <= TX_OP_REGW;
                        tx_reg_addr     <= ULPI_REG_FUNC_CTRL;
                        tx_reg_val      <= 8'h40;
                        tx_start        <= 1'b1;
                        state           <= ST_WR_FUNC_HS_NORM;
                    end else begin
                        timer <= timer + 20'd1;
                    end
                end

                ST_WR_FUNC_HS_NORM: begin
                    if (tx_done) begin
                        hs_connected     <= 1'b1;
                        dev_addr         <= 7'd0;
                        cmd_id           <= CMD_GET_DESC;
                        // Emit initial microframe SOF immediately upon HS entry
                        tx_op_req        <= TX_OP_TOK;
                        tx_pid4          <= PID_SOF;
                        tx_tok_field11   <= 11'd0;
                        tx_start         <= 1'b1;
                        sof_sent_pulse   <= 1'b1;
                        sof_return_state <= ST_CTRL_LOAD;
                        state            <= ST_SEND_SOF;
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                // -------------------------------------------------------------
                // EP0 Control Transfer Builder & Sequencer
                // -------------------------------------------------------------
                ST_CTRL_LOAD: begin
                    rx_iq_en   <= 1'b0;
                    rx_desc_en <= (cmd_id == CMD_GET_DESC);
                    c_odata[0] <= 8'd0; c_odata[1] <= 8'd0; c_odata[2] <= 8'd0; c_odata[3] <= 8'd0;
                    c_odata[4] <= 8'd0; c_odata[5] <= 8'd0; c_odata[6] <= 8'd0; c_odata[7] <= 8'd0;

                    case (cmd_id)
                        CMD_GET_DESC: begin
                            // GET_DESCRIPTOR(Device): 80 06 00 01 00 00 12 00
                            c_setup[0] <= 8'h80; c_setup[1] <= 8'h06;
                            c_setup[2] <= 8'h00; c_setup[3] <= 8'h01;
                            c_setup[4] <= 8'h00; c_setup[5] <= 8'h00;
                            c_setup[6] <= 8'h12; c_setup[7] <= 8'h00;
                            c_is_in <= 1'b1; c_wlen <= 8'd18;
                        end
                        CMD_SET_ADDR: begin
                            // SET_ADDRESS(1): 00 05 01 00 00 00 00 00
                            c_setup[0] <= 8'h00; c_setup[1] <= 8'h05;
                            c_setup[2] <= 8'h01; c_setup[3] <= 8'h00;
                            c_setup[4] <= 8'h00; c_setup[5] <= 8'h00;
                            c_setup[6] <= 8'h00; c_setup[7] <= 8'h00;
                            c_is_in <= 1'b0; c_wlen <= 8'd0;
                        end
                        CMD_SET_CFG: begin
                            // SET_CONFIGURATION(1): 00 09 01 00 00 00 00 00
                            c_setup[0] <= 8'h00; c_setup[1] <= 8'h09;
                            c_setup[2] <= 8'h01; c_setup[3] <= 8'h00;
                            c_setup[4] <= 8'h00; c_setup[5] <= 8'h00;
                            c_setup[6] <= 8'h00; c_setup[7] <= 8'h00;
                            c_is_in <= 1'b0; c_wlen <= 8'd0;
                        end
                        CMD_SAMPLE_RATE: begin
                            // SAMPLE_RATE_SET (bRequest=6, 0x40, wLength=8): {20_000_000, 1}
                            c_setup[0] <= 8'h40; c_setup[1] <= 8'h06;
                            c_setup[2] <= 8'h00; c_setup[3] <= 8'h00;
                            c_setup[4] <= 8'h00; c_setup[5] <= 8'h00;
                            c_setup[6] <= 8'h08; c_setup[7] <= 8'h00;
                            c_odata[0] <= SR_20M_HZ[7:0];   c_odata[1] <= SR_20M_HZ[15:8];
                            c_odata[2] <= SR_20M_HZ[23:16]; c_odata[3] <= SR_20M_HZ[31:24];
                            c_odata[4] <= 8'h01; c_odata[5] <= 8'h00;
                            c_odata[6] <= 8'h00; c_odata[7] <= 8'h00;
                            c_is_in <= 1'b0; c_wlen <= 8'd8;
                        end
                        CMD_FILTER_BW: begin
                            // BASEBAND_FILTER_BANDWIDTH_SET (bRequest=7, 0x40, 15 MHz)
                            c_setup[0] <= 8'h40; c_setup[1] <= 8'h07;
                            c_setup[2] <= BW_15M_WVAL[7:0]; c_setup[3] <= BW_15M_WVAL[15:8];
                            c_setup[4] <= BW_15M_WIDX[7:0]; c_setup[5] <= BW_15M_WIDX[15:8];
                            c_setup[6] <= 8'h00; c_setup[7] <= 8'h00;
                            c_is_in <= 1'b0; c_wlen <= 8'd0;
                        end
                        CMD_AMP_INIT, CMD_LIVE_AMP: begin
                            // AMP_ENABLE (bRequest=17=0x11, 0x40, wValue=cur_amp_en; boots OFF=0)
                            c_setup[0] <= 8'h40; c_setup[1] <= 8'h11;
                            c_setup[2] <= {7'd0, cur_amp_en};
                            c_setup[3] <= 8'h00;
                            c_setup[4] <= 8'h00; c_setup[5] <= 8'h00;
                            c_setup[6] <= 8'h00; c_setup[7] <= 8'h00;
                            c_is_in <= 1'b0; c_wlen <= 8'd0;
                        end
                        CMD_LNA_INIT, CMD_LIVE_LNA: begin
                            // SET_LNA_GAIN (bRequest=19=0x13, bmRequestType=0xC0 Control-IN!, wIndex=lna_db, wLength=1)
                            c_setup[0] <= 8'hC0; c_setup[1] <= 8'h13;
                            c_setup[2] <= 8'h00; c_setup[3] <= 8'h00;
                            c_setup[4] <= {2'b00, cur_lna_db}; c_setup[5] <= 8'h00;
                            c_setup[6] <= 8'h01; c_setup[7] <= 8'h00;
                            c_is_in <= 1'b1; c_wlen <= 8'd1;
                        end
                        CMD_VGA_INIT, CMD_LIVE_VGA: begin
                            // SET_VGA_GAIN (bRequest=20=0x14, bmRequestType=0xC0 Control-IN!, wIndex=vga_db, wLength=1)
                            c_setup[0] <= 8'hC0; c_setup[1] <= 8'h14;
                            c_setup[2] <= 8'h00; c_setup[3] <= 8'h00;
                            c_setup[4] <= {2'b00, cur_vga_db}; c_setup[5] <= 8'h00;
                            c_setup[6] <= 8'h01; c_setup[7] <= 8'h00;
                            c_is_in <= 1'b1; c_wlen <= 8'd1;
                        end
                        CMD_FREQ_INIT, CMD_LIVE_FREQ: begin
                            // SET_FREQ (bRequest=16=0x10, 0x40, wLength=8): {lo_mhz, 500_000} (-2.5 MHz LO offset)
                            c_setup[0] <= 8'h40; c_setup[1] <= 8'h10;
                            c_setup[2] <= 8'h00; c_setup[3] <= 8'h00;
                            c_setup[4] <= 8'h00; c_setup[5] <= 8'h00;
                            c_setup[6] <= 8'h08; c_setup[7] <= 8'h00;
                            c_odata[0] <= lo_mhz_u32[7:0];   c_odata[1] <= lo_mhz_u32[15:8];
                            c_odata[2] <= lo_mhz_u32[23:16]; c_odata[3] <= lo_mhz_u32[31:24];
                            c_odata[4] <= lo_hz_rem32[7:0];  c_odata[5] <= lo_hz_rem32[15:8];
                            c_odata[6] <= lo_hz_rem32[23:16];c_odata[7] <= lo_hz_rem32[31:24];
                            c_is_in <= 1'b0; c_wlen <= 8'd8;
                        end
                        default: begin // CMD_RX_MODE
                            // SET_TRANSCEIVER_MODE (bRequest=1, 0x40, wValue=1 RX)
                            c_setup[0] <= 8'h40; c_setup[1] <= 8'h01;
                            c_setup[2] <= 8'h01; c_setup[3] <= 8'h00;
                            c_setup[4] <= 8'h00; c_setup[5] <= 8'h00;
                            c_setup[6] <= 8'h00; c_setup[7] <= 8'h00;
                            c_is_in <= 1'b0; c_wlen <= 8'd0;
                        end
                    endcase

                    // Kick off SETUP token
                    tx_op_req      <= TX_OP_TOK;
                    tx_pid4        <= PID_SETUP;
                    tx_tok_field11 <= {4'd0, dev_addr};
                    tx_start       <= 1'b1;
                    state          <= ST_CTRL_SETUP_TOK;
                end

                ST_CTRL_SETUP_TOK: begin
                    if (tx_done) begin
                        tx_op_req   <= TX_OP_DATA;
                        tx_pid4     <= PID_DATA0;
                        tx_data_len <= 4'd8;
                        tx_buf[0] <= c_setup[0]; tx_buf[1] <= c_setup[1];
                        tx_buf[2] <= c_setup[2]; tx_buf[3] <= c_setup[3];
                        tx_buf[4] <= c_setup[4]; tx_buf[5] <= c_setup[5];
                        tx_buf[6] <= c_setup[6]; tx_buf[7] <= c_setup[7];
                        tx_start    <= 1'b1;
                        state       <= ST_CTRL_SETUP_DATA;
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                ST_CTRL_SETUP_DATA: begin
                    if (tx_done) begin
                        timer <= 20'd0;
                        state <= ST_CTRL_SETUP_ACK;
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                ST_CTRL_SETUP_ACK: begin
                    if (rx_pkt_done) begin
                        if (!rx_err_seen && rx_pid_valid && rx_pid4 == PID_ACK) begin
                            if (c_wlen > 8'd0) begin
                                tx_op_req      <= TX_OP_TOK;
                                tx_pid4        <= c_is_in ? PID_IN : PID_OUT;
                                tx_tok_field11 <= {4'd0, dev_addr};
                                tx_start       <= 1'b1;
                                state          <= ST_CTRL_DATA_TOK;
                            end else begin
                                tx_op_req      <= TX_OP_TOK;
                                tx_pid4        <= PID_IN;
                                tx_tok_field11 <= {4'd0, dev_addr};
                                tx_start       <= 1'b1;
                                state          <= ST_CTRL_STAT_TOK;
                            end
                        end else begin
                            timer              <= 20'd0;
                            retry_target_state <= ST_CTRL_LOAD;
                            state              <= ST_CTRL_RETRY_WAIT;
                        end
                    end else if (!rx_active) begin
                        if (timer >= 20'd400) begin
                            timer              <= 20'd0;
                            retry_target_state <= ST_CTRL_LOAD;
                            state              <= ST_CTRL_RETRY_WAIT;
                        end else begin
                            timer <= timer + 20'd1;
                        end
                    end
                end

                ST_CTRL_DATA_TOK: begin
                    if (tx_done) begin
                        if (c_is_in) begin
                            timer <= 20'd0;
                            state <= ST_CTRL_DATA_WAIT;
                        end else begin
                            tx_op_req   <= TX_OP_DATA;
                            tx_pid4     <= PID_DATA1;
                            tx_data_len <= c_wlen[3:0];
                            tx_buf[0] <= c_odata[0]; tx_buf[1] <= c_odata[1];
                            tx_buf[2] <= c_odata[2]; tx_buf[3] <= c_odata[3];
                            tx_buf[4] <= c_odata[4]; tx_buf[5] <= c_odata[5];
                            tx_buf[6] <= c_odata[6]; tx_buf[7] <= c_odata[7];
                            tx_start    <= 1'b1;
                            state       <= ST_CTRL_DATA_OUT;
                        end
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                ST_CTRL_DATA_OUT: begin
                    if (tx_done) begin
                        timer <= 20'd0;
                        state <= ST_CTRL_DATA_WAIT;
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                ST_CTRL_DATA_WAIT: begin
                    if (rx_pkt_done) begin
                        if (c_is_in) begin
                            if (!rx_err_seen && rx_pid_valid && rx_crc_ok &&
                                (rx_pid4 == PID_DATA1 || rx_pid4 == PID_DATA0)) begin
                                // Valid Control-IN DATA -> send ACK
                                tx_op_req <= TX_OP_HSHK;
                                tx_pid4   <= PID_ACK;
                                tx_start  <= 1'b1;
                                state     <= ST_CTRL_DATA_ACK;
                            end else begin
                                // NAK / CRC error -> retry IN token (no ACK!)
                                timer              <= 20'd0;
                                retry_target_state <= ST_CTRL_DATA_TOK;
                                state              <= ST_CTRL_RETRY_WAIT;
                            end
                        end else begin
                            // USB 2.0 HS §8.5.1: On single-packet Control-OUT DATA1 (<= 8 bytes),
                            // BOTH ACK and NYET mean the device ACCEPTED DATA1 -> proceed to STATUS IN!
                            // Only NAK/error retries OUT+DATA1.
                            if (!rx_err_seen && rx_pid_valid &&
                                (rx_pid4 == PID_ACK || rx_pid4 == PID_NYET)) begin
                                tx_op_req      <= TX_OP_TOK;
                                tx_pid4        <= PID_IN;
                                tx_tok_field11 <= {4'd0, dev_addr};
                                tx_start       <= 1'b1;
                                state          <= ST_CTRL_STAT_TOK;
                            end else begin
                                timer              <= 20'd0;
                                retry_target_state <= ST_CTRL_DATA_TOK;
                                state              <= ST_CTRL_RETRY_WAIT;
                            end
                        end
                    end else if (!rx_active) begin
                        if (timer >= 20'd400) begin
                            timer              <= 20'd0;
                            retry_target_state <= ST_CTRL_DATA_TOK;
                            state              <= ST_CTRL_RETRY_WAIT;
                        end else begin
                            timer <= timer + 20'd1;
                        end
                    end
                end

                ST_CTRL_DATA_ACK: begin
                    if (tx_done) begin
                        rx_desc_en     <= 1'b0;
                        // Proceed to Control-IN STATUS stage (OUT 0-byte DATA1)
                        tx_op_req      <= TX_OP_TOK;
                        tx_pid4        <= PID_OUT;
                        tx_tok_field11 <= {4'd0, dev_addr};
                        tx_start       <= 1'b1;
                        state          <= ST_CTRL_STAT_TOK;
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                ST_CTRL_STAT_TOK: begin
                    if (tx_done) begin
                        if (c_is_in && c_wlen > 8'd0) begin
                            tx_op_req   <= TX_OP_DATA;
                            tx_pid4     <= PID_DATA1;
                            tx_data_len <= 4'd0;
                            tx_start    <= 1'b1;
                            state       <= ST_CTRL_STAT_OUT;
                        end else begin
                            timer <= 20'd0;
                            state <= ST_CTRL_STAT_WAIT;
                        end
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                ST_CTRL_STAT_OUT: begin
                    if (tx_done) begin
                        timer <= 20'd0;
                        state <= ST_CTRL_STAT_WAIT;
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                ST_CTRL_STAT_WAIT: begin
                    if (rx_pkt_done) begin
                        if (c_is_in && c_wlen > 8'd0) begin
                            if (!rx_err_seen && rx_pid_valid &&
                                (rx_pid4 == PID_ACK || rx_pid4 == PID_NYET)) begin
                                state <= ST_CTRL_DONE;
                            end else begin
                                timer              <= 20'd0;
                                retry_target_state <= ST_CTRL_STAT_TOK;
                                state              <= ST_CTRL_RETRY_WAIT;
                            end
                        end else begin
                            if (!rx_err_seen && rx_pid_valid && rx_crc_ok &&
                                (rx_pid4 == PID_DATA1 || rx_pid4 == PID_DATA0)) begin
                                tx_op_req <= TX_OP_HSHK;
                                tx_pid4   <= PID_ACK;
                                tx_start  <= 1'b1;
                                state     <= ST_CTRL_STAT_ACK;
                            end else begin
                                timer              <= 20'd0;
                                retry_target_state <= ST_CTRL_STAT_TOK;
                                state              <= ST_CTRL_RETRY_WAIT;
                            end
                        end
                    end else if (!rx_active) begin
                        if (timer >= 20'd400) begin
                            timer              <= 20'd0;
                            retry_target_state <= ST_CTRL_STAT_TOK;
                            state              <= ST_CTRL_RETRY_WAIT;
                        end else begin
                            timer <= timer + 20'd1;
                        end
                    end
                end

                ST_CTRL_STAT_ACK: begin
                    if (tx_done) begin
                        state <= ST_CTRL_DONE;
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                ST_CTRL_RETRY_WAIT: begin
                    // Always service microframe SOF even during multi-millisecond EP0 NAK storms!
                    if (sof_due && !ulpi_dir && !dir_d) begin
                        tx_op_req        <= TX_OP_TOK;
                        tx_pid4          <= PID_SOF;
                        tx_tok_field11   <= uframe_cnt[13:3];
                        tx_start         <= 1'b1;
                        sof_sent_pulse   <= 1'b1;
                        sof_return_state <= ST_CTRL_RETRY_WAIT;
                        state            <= ST_SEND_SOF;
                    end else if (timer >= 20'd16) begin
                        timer <= 20'd0;
                        if (retry_target_state == ST_CTRL_DATA_TOK) begin
                            tx_op_req      <= TX_OP_TOK;
                            tx_pid4        <= c_is_in ? PID_IN : PID_OUT;
                            tx_tok_field11 <= {4'd0, dev_addr};
                            tx_start       <= 1'b1;
                        end else if (retry_target_state == ST_CTRL_STAT_TOK) begin
                            tx_op_req      <= TX_OP_TOK;
                            tx_pid4        <= (c_is_in && c_wlen > 8'd0) ? PID_OUT : PID_IN;
                            tx_tok_field11 <= {4'd0, dev_addr};
                            tx_start       <= 1'b1;
                        end
                        state <= retry_target_state;
                    end else begin
                        timer <= timer + 20'd1;
                    end
                end

                ST_CTRL_DONE: begin
                    rx_desc_en <= 1'b0;
                    // Service microframe SOF cleanly between consecutive EP0 commands!
                    if (sof_due && !ulpi_dir && !dir_d) begin
                        tx_op_req        <= TX_OP_TOK;
                        tx_pid4          <= PID_SOF;
                        tx_tok_field11   <= uframe_cnt[13:3];
                        tx_start         <= 1'b1;
                        sof_sent_pulse   <= 1'b1;
                        sof_return_state <= ST_CTRL_DONE;
                        state            <= ST_SEND_SOF;
                    end else begin
                        case (cmd_id)
                            CMD_GET_DESC: begin
                                // Require HackRF One VID=0x1d50, PID=0x6089 before enumerating!
                                if (vid_pid_ok) begin
                                    cmd_id <= CMD_SET_ADDR;
                                    state  <= ST_CTRL_LOAD;
                                end else begin
                                    timer              <= 20'd0;
                                    retry_target_state <= ST_CTRL_LOAD;
                                    state              <= ST_CTRL_RETRY_WAIT;
                                end
                            end
                            CMD_SET_ADDR:    begin dev_addr <= 7'd1; cmd_id <= CMD_SET_CFG; state <= ST_CTRL_LOAD; end
                            CMD_SET_CFG:     begin cmd_id <= CMD_SAMPLE_RATE; state <= ST_CTRL_LOAD; end
                            CMD_SAMPLE_RATE: begin cmd_id <= CMD_FILTER_BW;   state <= ST_CTRL_LOAD; end
                            CMD_FILTER_BW:   begin cmd_id <= CMD_AMP_INIT;    state <= ST_CTRL_LOAD; end
                            CMD_AMP_INIT:    begin cmd_id <= CMD_LNA_INIT;    state <= ST_CTRL_LOAD; end
                            CMD_LNA_INIT:    begin cmd_id <= CMD_VGA_INIT;    state <= ST_CTRL_LOAD; end
                            CMD_VGA_INIT:    begin cmd_id <= CMD_FREQ_INIT;   state <= ST_CTRL_LOAD; end
                            CMD_FREQ_INIT:   begin cmd_id <= CMD_RX_MODE;     state <= ST_CTRL_LOAD; end
                            CMD_RX_MODE: begin
                                hackrf_ready <= 1'b1;
                                ep1_toggle   <= 1'b0;
                                state        <= ST_SCHED;
                            end
                            CMD_LIVE_LNA: begin
                                // Follow live LNA update immediately with live VGA update
                                cmd_id <= CMD_LIVE_VGA;
                                state  <= ST_CTRL_LOAD;
                            end
                            CMD_LIVE_VGA: begin
                                agc_ack      <= 1'b1;
                                clr_agc_pend <= 1'b1;
                                state        <= ST_SCHED;
                            end
                            CMD_LIVE_FREQ: begin
                                tune_ack      <= 1'b1;
                                clr_tune_pend <= 1'b1;
                                state         <= ST_SCHED;
                            end
                            CMD_LIVE_AMP: begin
                                amp_ack      <= 1'b1;
                                clr_amp_pend <= 1'b1;
                                state        <= ST_SCHED;
                            end
                            default: state <= ST_SCHED;
                        endcase
                    end
                end

                // -------------------------------------------------------------
                // Live Scheduler: SOF > Interleaved EP0 AGC/Tune/Amp > EP1 IN
                // -------------------------------------------------------------
                ST_SCHED: begin
                    rx_iq_en   <= 1'b0;
                    rx_desc_en <= 1'b0;
                    if (!ulpi_dir && !dir_d) begin
                        if (sof_due) begin
                            tx_op_req        <= TX_OP_TOK;
                            tx_pid4          <= PID_SOF;
                            tx_tok_field11   <= uframe_cnt[13:3];
                            tx_start         <= 1'b1;
                            sof_sent_pulse   <= 1'b1;
                            sof_return_state <= ST_SCHED;
                            state            <= ST_SEND_SOF;
                        end else if (agc_pend) begin
                            cmd_id <= CMD_LIVE_LNA;
                            state  <= ST_CTRL_LOAD;
                        end else if (tune_pend) begin
                            cmd_id <= CMD_LIVE_FREQ;
                            state  <= ST_CTRL_LOAD;
                        end else if (amp_pend) begin
                            cmd_id <= CMD_LIVE_AMP;
                            state  <= ST_CTRL_LOAD;
                        end else begin
                            // Poll EP1 IN (dev_addr=1, endp=4'd1) for 512-byte IQ bulk packet
                            tx_op_req      <= TX_OP_TOK;
                            tx_pid4        <= PID_IN;
                            tx_tok_field11 <= {4'd1, dev_addr};
                            tx_start       <= 1'b1;
                            state          <= ST_BULK_IN_TOK;
                        end
                    end
                end

                ST_SEND_SOF: begin
                    if (tx_done) begin
                        state <= sof_return_state;
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                ST_BULK_IN_TOK: begin
                    if (tx_done) begin
                        rx_iq_en <= 1'b1;
                        timer    <= 20'd0;
                        state    <= ST_BULK_IN_WAIT;
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                ST_BULK_IN_WAIT: begin
                    if (rx_pkt_done) begin
                        rx_iq_en <= 1'b0;
                        if (!rx_err_seen && rx_pid_valid && rx_crc_ok &&
                            (rx_pid4 == ep1_expected_pid)) begin
                            // Valid fresh bulk DATA packet -> ACK & toggle DATA0/DATA1
                            tx_op_req        <= TX_OP_HSHK;
                            tx_pid4          <= PID_ACK;
                            tx_start         <= 1'b1;
                            streaming_active <= 1'b1;
                            ep1_toggle       <= ~ep1_toggle;
                            rx_pkt_count     <= rx_pkt_count + 16'd1;
                            state            <= ST_BULK_IN_ACK;
                        end else if (!rx_err_seen && rx_pid_valid && rx_crc_ok &&
                                     (rx_pid4 == PID_DATA0 || rx_pid4 == PID_DATA1)) begin
                            // Valid duplicate-toggle bulk DATA (USB 2.0 §8.6.2):
                            // ACK so device advances, but do NOT toggle or count (IQ was already gated off!)
                            tx_op_req <= TX_OP_HSHK;
                            tx_pid4   <= PID_ACK;
                            tx_start  <= 1'b1;
                            state     <= ST_BULK_IN_ACK;
                        end else begin
                            // Bad CRC16, RxError, NAK, or STALL -> DO NOT ACK, backoff & retry!
                            timer <= 20'd0;
                            state <= ST_BULK_BACKOFF;
                        end
                    end else if (!rx_active) begin
                        if (timer >= 20'd1200) begin
                            rx_iq_en <= 1'b0;
                            timer    <= 20'd0;
                            state    <= ST_BULK_BACKOFF;
                        end else begin
                            timer <= timer + 20'd1;
                        end
                    end
                end

                ST_BULK_IN_ACK: begin
                    if (tx_done) begin
                        state <= ST_SCHED;
                    end else if (tx_state == TXS_IDLE && !tx_start && !ulpi_dir && !dir_d) begin
                        tx_start <= 1'b1;
                    end
                end

                ST_BULK_BACKOFF: begin
                    if (timer >= 20'd16) begin
                        timer <= 20'd0;
                        state <= ST_SCHED;
                    end else begin
                        timer <= timer + 20'd1;
                    end
                end

                ST_DISC_RECOVER: begin
                    // Wait until TX engine is cleanly idle (no stale tx_done) and ULPI bus is free
                    if (tx_state == TXS_IDLE && !tx_done && !ulpi_dir && !dir_d) begin
                        tx_op_req   <= TX_OP_REGW;
                        tx_reg_addr <= ULPI_REG_FUNC_CTRL;
                        tx_reg_val  <= 8'h45; // Return to FS attach detection
                        tx_start    <= 1'b1;
                        state       <= ST_WR_FUNC_FS;
                    end
                end

                default: state <= ST_WAIT_PHY_READY;
            endcase
        end
    end

endmodule
