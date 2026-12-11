// =============================================================================
// Asynchronous Dual-Clock BSRAM IQ FIFO (Default: 1024 x 16-bit = 1 BSRAM)
// Smooths 512-byte USB 2.0 HS bulk bursts into a steady 20 MSPS IQ stream and
// supports full asynchronous CDC via Gray-coded pointers.
// =============================================================================
`timescale 1ns / 1ps

module async_iq_fifo #(
    parameter integer ADDR_BITS = 10,  // 1024 IQ pairs (4 USB bulk packets)
    parameter integer DATA_BITS = 16   // {I[7:0], Q[7:0]}
) (
    input  wire                 wr_clk,
    input  wire                 wr_rst_n,
    input  wire                 wr_en,
    input  wire [DATA_BITS-1:0] wr_data,
    output wire                 wr_full,

    input  wire                 rd_clk,
    input  wire                 rd_rst_n,
    input  wire                 rd_en,
    output reg  [DATA_BITS-1:0] rd_data,
    output reg                  rd_valid,
    output wire                 rd_empty,
    output reg  [ADDR_BITS:0]   rd_level
);
    localparam integer DEPTH = (1 << ADDR_BITS);

    // Dual-port BSRAM storage (infers Gowin SDPB 18Kbit block; power-on zero-initialized)
    reg [DATA_BITS-1:0] mem [0:DEPTH-1];
`ifndef SYNTHESIS
    integer init_i;
    initial begin
        for (init_i = 0; init_i < DEPTH; init_i = init_i + 1)
            mem[init_i] = {DATA_BITS{1'b0}};
    end
`endif

    // Write & Read domain pointer declarations
    reg [ADDR_BITS:0] wr_bin;
    reg [ADDR_BITS:0] wr_gray;
    reg [ADDR_BITS:0] rd_bin;
    reg [ADDR_BITS:0] rd_gray;
    reg [ADDR_BITS:0] rd_gray_sync1, rd_gray_sync2;
    reg [ADDR_BITS:0] wr_gray_sync1, wr_gray_sync2;

    wire [ADDR_BITS:0] wr_bin_next  = wr_bin + {{ADDR_BITS{1'b0}}, (wr_en & ~wr_full)};
    wire [ADDR_BITS:0] wr_gray_next = (wr_bin_next >> 1) ^ wr_bin_next;

    assign wr_full = (wr_gray == {~rd_gray_sync2[ADDR_BITS:ADDR_BITS-1], rd_gray_sync2[ADDR_BITS-2:0]});

    // Dedicated reset-free BSRAM write port (guarantees Gowin SDPB inference)
    always @(posedge wr_clk) begin
        if (wr_en && !wr_full) begin
            mem[wr_bin[ADDR_BITS-1:0]] <= wr_data;
        end
    end

    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            wr_bin        <= {(ADDR_BITS+1){1'b0}};
            wr_gray       <= {(ADDR_BITS+1){1'b0}};
            rd_gray_sync1 <= {(ADDR_BITS+1){1'b0}};
            rd_gray_sync2 <= {(ADDR_BITS+1){1'b0}};
        end else begin
            rd_gray_sync1 <= rd_gray;
            rd_gray_sync2 <= rd_gray_sync1;
            if (wr_en && !wr_full) begin
                wr_bin  <= wr_bin_next;
                wr_gray <= wr_gray_next;
            end
        end
    end

    // Read domain logic
    wire [ADDR_BITS:0] rd_bin_next  = rd_bin + {{ADDR_BITS{1'b0}}, (rd_en & ~rd_empty)};
    wire [ADDR_BITS:0] rd_gray_next = (rd_bin_next >> 1) ^ rd_bin_next;

    assign rd_empty = (rd_gray == wr_gray_sync2);

    // Gray-to-binary conversion for read-side fill level reporting
    function [ADDR_BITS:0] gray2bin;
        input [ADDR_BITS:0] g;
        integer idx;
        begin
            gray2bin[ADDR_BITS] = g[ADDR_BITS];
            for (idx = ADDR_BITS - 1; idx >= 0; idx = idx - 1)
                gray2bin[idx] = gray2bin[idx + 1] ^ g[idx];
        end
    endfunction

    wire [ADDR_BITS:0] wr_bin_in_rd = gray2bin(wr_gray_sync2);

    // Dedicated reset-free BSRAM read port (guarantees Gowin SDPB inference)
    always @(posedge rd_clk) begin
        if (rd_en && !rd_empty) begin
            rd_data <= mem[rd_bin[ADDR_BITS-1:0]];
        end
    end

    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            rd_bin        <= {(ADDR_BITS+1){1'b0}};
            rd_gray       <= {(ADDR_BITS+1){1'b0}};
            wr_gray_sync1 <= {(ADDR_BITS+1){1'b0}};
            wr_gray_sync2 <= {(ADDR_BITS+1){1'b0}};
            rd_valid      <= 1'b0;
            rd_level      <= {(ADDR_BITS+1){1'b0}};
        end else begin
            wr_gray_sync1 <= wr_gray;
            wr_gray_sync2 <= wr_gray_sync1;
            // Register fill level (breaks gray2bin -> sub -> comparator -> rd_bin critical path)
            rd_level      <= wr_bin_in_rd - rd_bin_next;
            if (rd_en && !rd_empty) begin
                rd_valid <= 1'b1;
                rd_bin   <= rd_bin_next;
                rd_gray  <= rd_gray_next;
            end else begin
                rd_valid <= 1'b0;
            end
        end
    end
endmodule
