// SPDX-License-Identifier: BSD-3-Clause
// stream_status_tx.v
//
// Builds and sends STATUS frames (type 0x81) to the PC through a byte-wide
// transmit port with the same handshake as uart_cdc_bridge.v: pulse
// tx_send for one cycle with tx_data, only when tx_busy is low and not in
// two consecutive cycles.
//
// A STATUS is sent
//   * every STATUS_PERIOD clocks (0 = no periodic status),
//   * as soon as possible after a dropped frame (drop_ev),
//   * after every PING (ping_ev).
// Requests that arrive while a STATUS is being sent or while one is already
// pending are merged.  All fields are sampled at the moment the frame
// starts, so the frame is self-consistent.
//
// Frame:  A5 81 seq_lo seq_hi 50 00 <80 payload bytes> crc_lo crc_hi   (M5: 80 bytes; bytes 40..79 are the playback fields;
//         bitstreams before sent 72 bytes, without the capability word; before 76, without the buffer CRC)
//         (seq = expected_seq; CRC-16/CCITT-FALSE over type..payload)
//
// Payload (all little endian):
//   [0:1]   expected_seq
//   [2]     flags: bit0 dropped a frame since the previous STATUS,
//                  bits 1..7 = flags_ext[7:1] (rx_ovf, tx_ovf, framing error,
//                  pll locked, ... supplied by the top level)
//   [3:6]   consumed_bytes   (cumulative, wraps)
//   [7:10]  descs_consumed   (cumulative, wraps)
//   [11]    state: 0 idle, 1 running, 2 paused, 3 end of stream seen
//   [12:15] fifo_fill (bytes)
//   [16:19] data_crc (raw CRC-32 of the bytes the consumer popped)
//   [20:23] desc_crc (raw CRC-32 of the descriptors the consumer read)
//   [24:27] frames_ok
//   [28:31] frames_bad
//   [32:35] drop_seq   (valid frames rejected for a wrong sequence number)
//   [36:39] drop_ovf   (valid frames rejected because the queue was full)
//   M5 playback fields (the `play` input, 24 bytes):
//   [40:43] consumer_frames  [44:47] consumer_crc  [48:51] underruns
//   [52:53] ring_level (frames, saturated)  [54:55] ring_min  [56] play_flags  [57] div  [58] bits  [59] channels
//   [60:63] frames_pushed (frames the decoder side has put into the ring)
//   [64:67] work_clks (clocks the decoder sequencer spent working since RESET)  [68:71] max_chunk_clks (longest decode of one chunk)
//   [72:75] capabilities: bit 0 DSD decoder, bit 1 native DSD on the jack (m5_host checks bit 1 before sending a native CONFIG),
//           bit 2 silence descriptors (m5_host plays missing blocks as silence only with it)
//           bit 3 frame window in block descriptors (m5_host --start-s / --length-s need it),
//           bit 4 buffer CRC below, bit 5 BLOCK_DONE diagnostics, bit 6 chunk retry (chunks that overrun the window are
//           decoded again with half the frames; m5_host --chunk above 512 needs it)
//           bit 7 DSD256 (set in 75 MHz builds only; the DSD decoder needs about 40-53 MHz for DSD256)
//   [76:79] buffer CRC: raw CRC-32 of the compressed bytes as they leave the buffer memory (SDRAM ring) for the decoder,
//           in stream order; at the end of a stream it equals the CRC of every DATA byte sent (m5_host checks it)
//   EXT2 = 1 (FIFO 2 for correction files; capability bit 8): 96 bytes, with
//   [80:83] consumed2 (FIFO 2 bytes the decoder took, cumulative)  [84:87] fifo2_fill  [88:91] data2_crc (the decoder's CRC of the
//   FIFO 2 bytes it consumed)  [92:95] buf2_crc (FIFO 2 bytes leaving its buffer memory)
//   EXT3 = 1 (with EXT2; capability bit 11): 100 bytes, with [96:99] ext3: the gamepad (the Tang standalone player,
//   m5_core AUX); ext3_ev asks for a STATUS at once (a button changed)
//   EXT4 = 1 (with EXT3; capability bit 14): 104 bytes, with [100:103] ext4: the HDMI screen's EDID, two bytes at a
//   time (the Tang standalone player, m5_core AUX2 = tang/m5/ddc_edid.v)

module stream_status_tx #(
    parameter STATUS_PERIOD = 250000,
    parameter EXT2          = 0,
    parameter EXT3          = 0,
    parameter EXT4          = 0
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,
    input  wire        drop_ev,
    input  wire        ping_ev,
    input  wire [15:0] expected_seq,
    input  wire [7:1]  flags_ext,
    input  wire [31:0] consumed_bytes,
    input  wire [31:0] descs_consumed,
    input  wire [7:0]  state,
    input  wire [31:0] fifo_fill,
    input  wire [31:0] data_crc,
    input  wire [31:0] desc_crc,
    input  wire [31:0] frames_ok,
    input  wire [31:0] frames_bad,
    input  wire [31:0] drop_seq,
    input  wire [31:0] drop_ovf,
    input  wire [287:0] play,
    input  wire [31:0] buf_crc,
    input  wire [127:0] ext2,           // {buf2_crc, data2_crc, fifo2_fill, consumed2} (EXT2)
    input  wire [31:0]  ext3,           // (EXT3)
    input  wire         ext3_ev,        // (EXT3) send a STATUS soon
    input  wire [31:0]  ext4,           // (EXT4)
    output reg  [7:0]  tx_data,
    output reg         tx_send,
    input  wire        tx_busy,
    input  wire        go,
    output wire        want,
    output wire        sending
);
    localparam PLEN = (EXT2 != 0 && EXT3 != 0 && EXT4 != 0) ? 104 : (EXT2 != 0 && EXT3 != 0) ? 100 : (EXT2 != 0) ? 96 : 80;     // payload bytes
    localparam NB   = PLEN + 8;

    function [15:0] crc16_byte;
        input [15:0] c;
        input [7:0]  d;
        reg   [15:0] x;
        integer i;
        begin
            x = c ^ {d, 8'h00};
            for (i = 0; i < 8; i = i + 1)
                x = x[15] ? ((x << 1) ^ 16'h1021) : (x << 1);
            crc16_byte = x;
        end
    endfunction

    reg        dropped;
    reg        pending;
    reg [31:0] tmr;
    reg        active;
    reg [6:0]  idx;
    reg [15:0] crc;
    reg [15:0] snap_seq;
    reg [831:0] snap;

    assign sending = active;
    assign want    = pending && !active;

    wire [831:0] pl_now = {
        ext4, ext3, ext2, buf_crc, play,
        drop_ovf, drop_seq, frames_bad, frames_ok, desc_crc, data_crc,
        fifo_fill, state,
        descs_consumed, consumed_bytes,
        flags_ext, dropped,
        expected_seq
    };

    // The payload goes out from a shift register: byte 0 is snap[7:0], and snap shifts right by 8 after each payload
    // byte. Not a variable part-select (snap[{idx - 6, 3'b000} +: 8], a 96-way byte multiplexer): GowinSynthesis (Tang,
    // GW5AST-138) builds that as zeros.
    reg [7:0] cur;
    always @* begin
        if (idx == 7'd0)       cur = 8'hA5;
        else if (idx == 7'd1)  cur = 8'h81;
        else if (idx == 7'd2)  cur = snap_seq[7:0];
        else if (idx == 7'd3)  cur = snap_seq[15:8];
        else if (idx == 7'd4)  cur = PLEN;
        else if (idx == 7'd5)  cur = 8'd0;
        else if (idx < PLEN + 6) cur = snap[7:0];
        else if (idx == PLEN + 6) cur = crc[7:0];
        else                   cur = crc[15:8];
    end

    wire timer_hit = (STATUS_PERIOD != 0) && (tmr >= STATUS_PERIOD - 1);
    wire req_now   = drop_ev | ping_ev | timer_hit | (EXT3 != 0 && ext3_ev);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dropped <= 1'b0; pending <= 1'b0; tmr <= 32'd0; active <= 1'b0; idx <= 6'd0;
            crc <= 16'hFFFF; snap_seq <= 16'd0; snap <= 832'd0; tx_data <= 8'd0; tx_send <= 1'b0;
        end else begin
            tx_send <= 1'b0;

            if (STATUS_PERIOD != 0) begin
                if (timer_hit) tmr <= 32'd0;
                else           tmr <= tmr + 1'b1;
            end

            if (!active && pending && go) begin
                snap     <= pl_now;
                snap_seq <= expected_seq;
                dropped  <= drop_ev;
                pending  <= req_now;
                active   <= 1'b1;
                idx      <= 7'd0;
                crc      <= 16'hFFFF;
            end else begin
                if (req_now) pending <= 1'b1;
                if (drop_ev) dropped <= 1'b1;
            end

            if (active && !tx_busy && !tx_send) begin
                tx_data <= cur;
                tx_send <= 1'b1;
                if (idx >= 7'd1 && idx <= PLEN + 5) crc <= crc16_byte(crc, cur);
                if (idx >= 7'd6 && idx <= PLEN + 5) snap <= {8'd0, snap[831:8]};
                if (idx == NB - 1) active <= 1'b0;
                else idx <= idx + 1'b1;
            end

            if (clear) begin
                dropped <= 1'b0;
                pending <= 1'b1;
            end
        end
    end
endmodule
