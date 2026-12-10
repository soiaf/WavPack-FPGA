// SPDX-License-Identifier: BSD-3-Clause
// gw_bitreader.v   bit reader for the entropy decoder
//
// A shift register `sr` holding `bc` valid bits, refilled one byte at a time from a block-RAM byte buffer (as the reference getbit() does).
// Bit order is LSB first within each byte. Two request/valid operations (variable latency): getbit consumes one bit and returns it;
// peek8 returns the next 8 bits without consuming them (the ones-count fast path); getn consumes 1..8 bits at once
// and returns them LSB first (the first bit in bit 0), the same bits a run of getbits would return, refilling the same bytes in the
// same order (a byte is fetched only when fewer than n bits are held), so end-of-data errors happen exactly where they did.
// The byte buffer is loaded by the host before a decode (buf_wr_*); reads are a two-clock pipeline (BRAM output is valid a clock after the address).
// `start` sets the position to (start_byte_addr, start_bit_offset) and clears sr: both are 0 for a block's own bitstream and non-zero only to
// resume a mid-stream state between calls. The end position (end_byte_addr / sr / bit offset) is exposed so the sequencer can carry it to the next call.
// ring_base: the window is circular in the byte buffer. Positions (start_byte_addr, valid_byte_count, end_byte_addr) are
// offsets from the window's start, which is at buffer address ring_base (latched at `start`); the buffer address is
// (ring_base + offset) mod MAX_BYTES. stream_decoder then copies only the bytes the previous chunk consumed.
// byte_crc (the correction-file reader): raw CRC-32 of every byte fetched from the buffer, in order, starting from crc_in at
// `start`. The bytes fetched in a call are exactly the bytes it consumed, so over a stream it is the CRC of the consumed bytes.

module gw_bitreader #(
    parameter MAX_BYTES = 4096,
    parameter ADDR_WIDTH = $clog2(MAX_BYTES)
) (
    input  wire                   clk,
    input  wire                   rst_n,

    input  wire                   buf_wr_en,
    input  wire [ADDR_WIDTH-1:0]  buf_wr_addr,
    input  wire [7:0]             buf_wr_data,

    input  wire                   start,
    input  wire [ADDR_WIDTH-1:0]  start_byte_addr,
    input  wire [ADDR_WIDTH-1:0]  ring_base,
    input  wire [3:0]             start_bit_offset,
    input  wire [15:0]            start_sr_value,
    input  wire [ADDR_WIDTH:0]    valid_byte_count,
    input  wire [31:0]            crc_in,
                                                        // number of valid bytes for this request (not the buffer capacity); running past it sets err

    input  wire                   getbit_req,
    output reg                    getbit_valid,
    output reg                    getbit_data,

    input  wire                   peek8_req,
    output reg                    peek8_valid,
    output reg  [7:0]             peek8_data,

    input  wire                   getn_req,
    input  wire [3:0]             getn_count,       // 1..8
    output reg                    getn_valid,
    output reg  [7:0]             getn_data,

    output wire                   busy,
    output wire                   error,

    // Ending position: the sequencer feeds these back as the next call's start values. end_byte_addr is one bit wider than start_byte_addr: it can equal valid_bytes (everything consumed) and must not look like a wrap to 0.
    output wire [ADDR_WIDTH:0]    end_byte_addr,
    output wire [3:0]             end_bit_offset,
    output wire [15:0]            end_sr_value,
    output reg  [31:0]            byte_crc
);
    function [31:0] crc32_b8; input [31:0] c; input [7:0] d; reg [31:0] x; integer k;
        begin x = c ^ {24'd0, d}; for (k = 0; k < 8; k = k + 1) x = x[0] ? ((x >> 1) ^ 32'hEDB88320) : (x >> 1); crc32_b8 = x; end
    endfunction


    reg [7:0] byte_mem [0:MAX_BYTES-1];

    reg [ADDR_WIDTH:0] byte_addr;
                                           // byte_addr is one bit wider than the RAM address: when valid bytes equals the full capacity a narrow counter would wrap to 0 and the "byte_addr >= valid_bytes" end check could never fire (a real hang).
    reg [ADDR_WIDTH:0] valid_bytes;
                                          // one bit wider than ADDR_WIDTH: the count can equal the full capacity.
    reg [15:0]           sr;
    reg [4:0]            bc;
    reg                  err;

    assign error = err;

    // bc is 5 bits internally (headroom for bc+8 in peek8) but never exceeds 15 when idle, so the 4-bit end_bit_offset never truncates.
    assign end_byte_addr  = byte_addr;
    assign end_bit_offset = bc[3:0];
    assign end_sr_value   = sr;

    reg [ADDR_WIDTH-1:0] rd_addr;
    reg [ADDR_WIDTH-1:0] base_r;
    reg [7:0]            rd_data;

    always @(posedge clk) begin
        if (buf_wr_en)
            byte_mem[buf_wr_addr] <= buf_wr_data;
        rd_data <= byte_mem[rd_addr];
    end

    localparam S_IDLE          = 0,
               S_GETBIT_CHECK  = 1,
               S_GETBIT_ADDR   = 2,
               S_GETBIT_DATA   = 3,
               S_PEEK8_CHECK   = 4,
               S_PEEK8_ADDR    = 5,
               S_PEEK8_DATA    = 6,
               S_GETN_CHECK    = 7,
               S_GETN_ADDR     = 8,
               S_GETN_DATA     = 9;

    reg [3:0] state;
    reg [3:0] gn;                                        // getn: bits requested
    wire [7:0]  gn_mask   = (8'd1 << gn) - 8'd1;          // gn = 8 gives 0 - 1 = all ones
    wire [15:0] gn_merged = sr | ({8'b0, rd_data} << bc); // getn refill: bc < gn <= 8, so it fits

    assign busy = (state != S_IDLE);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= S_IDLE;
            byte_addr    <= 0;
            sr           <= 0;
            bc           <= 0;
            err          <= 0;
            byte_crc     <= 32'hFFFFFFFF;
            getbit_valid <= 0;
            peek8_valid  <= 0;
            getn_valid   <= 0;
        end else begin
            getbit_valid <= 0;
            peek8_valid  <= 0;
            getn_valid   <= 0;

            if (start) begin
                byte_addr   <= start_byte_addr;
                base_r      <= ring_base;
                sr          <= start_sr_value;
                bc          <= start_bit_offset;
                valid_bytes <= valid_byte_count;
                byte_crc    <= crc_in;
                err         <= 0;
                state       <= S_IDLE;
            end else case (state)

                S_IDLE: begin
                    if (getbit_req)
                        state <= S_GETBIT_CHECK;
                    else if (peek8_req)
                        state <= S_PEEK8_CHECK;
                    else if (getn_req) begin
                        gn    <= getn_count;
                        state <= S_GETN_CHECK;
                    end
                end

                // --- getn: consumes gn bits (1..8) ---
                S_GETN_CHECK: begin
                    if (bc >= {1'b0, gn}) begin
                        getn_data  <= sr[7:0] & gn_mask;
                        getn_valid <= 1'b1;
                        sr         <= sr >> gn;
                        bc         <= bc - {1'b0, gn};
                        state      <= S_IDLE;
                    end else begin
                        rd_addr <= base_r + byte_addr[ADDR_WIDTH-1:0];
                        state   <= S_GETN_ADDR;
                    end
                end

                S_GETN_ADDR: begin
                    state <= S_GETN_DATA;
                end

                S_GETN_DATA: begin
                    byte_crc <= crc32_b8(byte_crc, rd_data);
                    if (byte_addr >= valid_bytes) begin
                        err <= 1'b1;                 // past the real data (as S_GETBIT_DATA)
                    end
                    getn_data  <= gn_merged[7:0] & gn_mask;
                    getn_valid <= 1'b1;
                    sr         <= gn_merged >> gn;
                    bc         <= bc + 5'd8 - {1'b0, gn};
                    byte_addr  <= byte_addr + 1;
                    state      <= S_IDLE;
                end

                // --- getbit: consumes 1 bit ---
                S_GETBIT_CHECK: begin
                    if (bc > 0) begin
                        getbit_data  <= sr[0];
                        getbit_valid <= 1'b1;
                        sr           <= sr >> 1;
                        bc           <= bc - 1;
                        state        <= S_IDLE;
                    end else begin
                        rd_addr <= base_r + byte_addr[ADDR_WIDTH-1:0];
                        state   <= S_GETBIT_ADDR;
                    end
                end

                S_GETBIT_ADDR: begin
                    // Wait one more clock for the registered BRAM output.
                    state <= S_GETBIT_DATA;
                end

                S_GETBIT_DATA: begin
                    byte_crc <= crc32_b8(byte_crc, rd_data);
                    if (byte_addr >= valid_bytes) begin
                        // Past the real data: error.
                        err <= 1'b1;
                    end
                    getbit_data  <= rd_data[0];
                    getbit_valid <= 1'b1;
                    sr           <= {8'b0, rd_data} >> 1;
                    bc           <= 4'd7;
                    byte_addr    <= byte_addr + 1;
                    state        <= S_IDLE;
                end

                // --- peek8: non-destructive, needs bc>=8 ---
                S_PEEK8_CHECK: begin
                    if (bc >= 8) begin
                        peek8_data  <= sr[7:0];
                        peek8_valid <= 1'b1;
                        state       <= S_IDLE;
                    end else begin
                        rd_addr <= base_r + byte_addr[ADDR_WIDTH-1:0];
                        state   <= S_PEEK8_ADDR;
                    end
                end

                S_PEEK8_ADDR: begin
                    state <= S_PEEK8_DATA;
                end

                S_PEEK8_DATA: begin
                    byte_crc <= crc32_b8(byte_crc, rd_data);
                    // Merge the new byte into sr at bit position bc (general OR, bc may be 0..7).
                    if (byte_addr >= valid_bytes) begin
                        // Same end-of-data check as S_GETBIT_DATA (peek8 is the common path).
                        err <= 1'b1;
                    end
                    sr          <= sr | ({8'b0, rd_data} << bc);
                    bc          <= bc + 4'd8;
                    byte_addr   <= byte_addr + 1;
                    peek8_data  <= sr | ({8'b0, rd_data} << bc);
                    peek8_valid <= 1'b1;
                    state       <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
