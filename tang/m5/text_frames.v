// SPDX-License-Identifier: BSD-3-Clause
// text_frames.v -- the Tang standalone player's screen text: follows the frame structure of the bytes the BL616
// sends (A5 | type | seq u16 | len u16 | payload | crc16, common/c/m2_proto.h) and passes the payload of TEXT frames (type 0x0A)
// on, a byte at a time, to text_term.v (printable ASCII and '\n'; the rest is dropped there). The CRC is not checked: a damaged
// frame shows as damaged text, and the length field (at most 2048) keeps the parser in step with the frames that follow.
// Bytes come at most one per clock (the UART bridge's rx_valid); a 64-byte FIFO waits for the terminal (it pauses 80 clocks to
// scroll). BSD, like common/.
module text_frames (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       in_valid,
    input  wire [7:0] in_data,
    output wire [7:0] ch,
    output wire       ch_valid,
    input  wire       ch_ready
);
    localparam [2:0] H = 3'd0, T = 3'd1, S0 = 3'd2, S1 = 3'd3, L0 = 3'd4, L1 = 3'd5, P = 3'd6, C = 3'd7;
    reg  [2:0]  st = H;
    reg         is_text = 1'b0;
    reg  [7:0]  len_lo = 8'd0;
    reg  [11:0] left = 12'd0;
    reg  [1:0]  crc_left = 2'd0;
    reg  [7:0]  f [0:63];
    reg  [6:0]  w = 7'd0, r = 7'd0;
    wire        full = (w - r) == 7'd64;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin st <= H; w <= 7'd0; end
        else if (in_valid) begin
            case (st)
                H:  if (in_data == 8'hA5) st <= T;
                T:  begin is_text <= (in_data == 8'h0A); st <= S0; end
                S0: st <= S1;
                S1: st <= L0;
                L0: begin len_lo <= in_data; st <= L1; end
                L1: begin
                    if ({in_data, len_lo} > 16'd2048) st <= H;
                    else begin left <= {in_data[3:0], len_lo}; crc_left <= 2'd2; st <= ({in_data, len_lo} == 16'd0) ? C : P; end
                end
                P:  begin
                    if (is_text && !full) begin f[w[5:0]] <= in_data; w <= w + 7'd1; end
                    left <= left - 12'd1;
                    if (left == 12'd1) st <= C;
                end
                default: begin crc_left <= crc_left - 2'd1; if (crc_left == 2'd1) st <= H; end
            endcase
        end
    end
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) r <= 7'd0;
        else if (ch_valid && ch_ready) r <= r + 7'd1;
    end
    assign ch = f[r[5:0]];
    assign ch_valid = (w != r);
endmodule
