// SPDX-License-Identifier: BSD-3-Clause
// stream_samples_tx.v -- sends decoded output words to the PC as SAMPLES frames (type 0x83).
//
// Frame: A5 83 seq_lo seq_hi len_lo len_hi <word_index u32> <n words, 4 bytes each, little endian> crc_lo crc_hi
//        len = 4 + 4*n, n <= MAXW.  seq counts SAMPLES frames since the last RESET; word_index is the
//        index (since RESET) of the first word in the frame.  There is no retransmission: the PC checks
//        word_index continuity and the CRC, and any gap is reported as an uplink error.
// A frame is started when MINW words are waiting, or when something has been waiting for FLUSH clocks.
// Byte handshake as in stream_status_tx.v.  Starts only while `go` is high (arbiter grant).
module stream_samples_tx #(
    parameter SW    = 13,
    parameter MINW  = 64,
    parameter MAXW  = 128,
    parameter FLUSH = 25000
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          clear,
    input  wire [SW-1:0] count,
    output wire          sf_rd_en,
    input  wire [31:0]   sf_rd_data,
    input  wire          go,
    output wire          want,
    output wire          sending,
    output reg  [7:0]    tx_data,
    output reg           tx_send,
    input  wire          tx_busy
);
    function [15:0] crc16_byte;
        input [15:0] c; input [7:0] d; reg [15:0] x; integer i;
        begin
            x = c ^ {d, 8'h00};
            for (i = 0; i < 8; i = i + 1) x = x[15] ? ((x << 1) ^ 16'h1021) : (x << 1);
            crc16_byte = x;
        end
    endfunction

    localparam S_IDLE = 3'd0, S_HDR = 3'd1, S_FETCH = 3'd2, S_WORD = 3'd3, S_CRC = 3'd4;
    reg [2:0]  st;
    reg [3:0]  pos;
    reg [8:0]  k, n;
    reg [1:0]  bsel;
    reg [31:0] wi, wordidx;
    reg [15:0] seq, sq, crc;
    reg [31:0] tmr;

    wire [SW-1:0] maxw_c = MAXW;
    wire [SW-1:0] nn     = (count > maxw_c) ? maxw_c : count;
    wire ready = (count >= MINW) || (count != 0 && tmr >= FLUSH);
    assign want     = (st == S_IDLE) && ready;
    assign sending  = (st != S_IDLE);
    assign sf_rd_en = (st == S_FETCH);

    wire [15:0] len = {5'd0, n, 2'b00} + 16'd4;
    reg [7:0] cur;
    always @* begin
        case (st)
            S_HDR: case (pos)
                4'd0: cur = 8'hA5;      4'd1: cur = 8'h83;
                4'd2: cur = sq[7:0];    4'd3: cur = sq[15:8];
                4'd4: cur = len[7:0];   4'd5: cur = len[15:8];
                4'd6: cur = wi[7:0];    4'd7: cur = wi[15:8];
                4'd8: cur = wi[23:16];  default: cur = wi[31:24];
            endcase
            S_WORD: cur = sf_rd_data[{bsel, 3'b000} +: 8];
            default: cur = bsel[0] ? crc[15:8] : crc[7:0];
        endcase
    end

    wire can = !tx_busy && !tx_send;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; pos <= 0; k <= 0; n <= 0; bsel <= 0; wi <= 0; wordidx <= 0; seq <= 0; sq <= 0;
            crc <= 16'hFFFF; tmr <= 0; tx_data <= 0; tx_send <= 1'b0;
        end else begin
            tx_send <= 1'b0;
            // A RESET never cuts a frame in half: a frame already started is completed (its snapshot
            // registers are unaffected) and the PC discards everything before its RESET confirmation.
            if (clear) begin
                wordidx <= 0; seq <= 0; tmr <= 0;
            end
            begin
                if (st == S_IDLE) begin
                    if (count != 0) tmr <= tmr + 1'b1; else tmr <= 0;
                    if (go && ready && !clear) begin
                        n <= nn; wi <= wordidx; sq <= seq; wordidx <= wordidx + nn; seq <= seq + 1'b1;
                        pos <= 0; k <= 0; bsel <= 0; crc <= 16'hFFFF; tmr <= 0; st <= S_HDR;
                    end
                end else begin
                    case (st)
                        S_HDR: if (can) begin
                            tx_data <= cur; tx_send <= 1'b1;
                            if (pos != 0) crc <= crc16_byte(crc, cur);
                            if (pos == 4'd9) st <= S_FETCH; else pos <= pos + 1'b1;
                        end
                        S_FETCH: st <= S_WORD;
                        S_WORD: if (can) begin
                            tx_data <= cur; tx_send <= 1'b1; crc <= crc16_byte(crc, cur);
                            bsel <= bsel + 1'b1;
                            if (bsel == 2'd3) begin
                                k <= k + 1'b1;
                                st <= (k + 1'b1 == n) ? S_CRC : S_FETCH;
                            end
                        end
                        S_CRC: if (can) begin
                            tx_data <= cur; tx_send <= 1'b1;
                            bsel <= bsel + 1'b1;
                            if (bsel[0]) st <= S_IDLE;
                        end
                        default: st <= S_IDLE;
                    endcase
                end
            end
        end
    end
endmodule
