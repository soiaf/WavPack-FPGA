// SPDX-License-Identifier: BSD-3-Clause
// cover_frames.v -- the Tang standalone player's album cover: IMAGE frames (type 0x0B, not sequenced) from the
// BL616 fill a 120 x 120 RGB565 picture in block RAM, shown doubled (240 x 240) at a fixed place on the 640 x 480 screen.
// Payload: 0x00 hide, 0x01 show, 0x02 row r: 1 byte r (0..119) then 120 pixels, 2 bytes each (RGB565, low byte first);
// 0x03 m: the HDMI output, m = 0 HDMI with audio (the default, also after a reset), 1 HDMI without audio, 2 DVI;
// 0x04 r: the screen's audio rates (bit 0 32, 1 44.1, 2 48, 3 88.2, 4 96, 5 176.4, 6 192 kHz; default 0x7F): the HDMI
// audio is halved / quartered (hdmi_dec.v) when the screen does not take the stream's rate.
// Like text_frames.v it follows the frame structure of the byte stream itself (the CRC is not checked: a damaged frame shows
// as damaged pixels). BSD, like common/.
module cover_frames #(
    parameter integer X0 = 384,             // the picture's top-left corner on the screen
    parameter integer Y0 = 48
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        in_valid,
    input  wire [7:0]  in_data,
    input  wire        clk_pix,
    input  wire [9:0]  x,
    input  wire [9:0]  y,
    output wire        on,                  // 3 clocks after x / y: this pixel is the picture's
    output wire [15:0] rgb,                 // and its colour (RGB565)
    output reg  [1:0]  hmode = 2'd0,        // (clk) HDMI output: 0 HDMI + audio, 1 HDMI without audio, 2 DVI (IMAGE command 3)
    output reg  [6:0]  hmask = 7'h7F        // (clk) the screen's audio rates, bit c-1 for hdmi_tx's rate code c (IMAGE command 4)
);
    // ---------------- writer (clk) ----------------
    localparam [2:0] H = 3'd0, T = 3'd1, S0 = 3'd2, S1 = 3'd3, L0 = 3'd4, L1 = 3'd5, P = 3'd6, C = 3'd7;
    reg  [2:0]  st = H;
    reg         is_img = 1'b0;
    reg  [7:0]  len_lo = 8'd0;
    reg  [11:0] left = 12'd0, pos = 12'd0;   // payload bytes left / taken
    reg  [1:0]  crc_left = 2'd0;
    reg  [7:0]  cmd = 8'd0, lo = 8'd0;
    reg  [13:0] wa = 14'd0;
    reg  [15:0] wd = 16'd0;
    reg         we = 1'b0;
    reg         show = 1'b0;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin st <= H; show <= 1'b0; we <= 1'b0; hmode <= 2'd0; hmask <= 7'h7F; end
        else begin
            we <= 1'b0;
            if (in_valid) begin
                case (st)
                    H:  if (in_data == 8'hA5) st <= T;
                    T:  begin is_img <= (in_data == 8'h0B); st <= S0; end
                    S0: st <= S1;
                    S1: st <= L0;
                    L0: begin len_lo <= in_data; st <= L1; end
                    L1: begin
                        if ({in_data, len_lo} > 16'd2048) st <= H;
                        else begin left <= {in_data[3:0], len_lo}; pos <= 12'd0; crc_left <= 2'd2; st <= ({in_data, len_lo} == 16'd0) ? C : P; end
                    end
                    P:  begin
                        if (is_img) begin
                            if (pos == 12'd0) begin
                                cmd <= in_data;
                                if (in_data == 8'h00) show <= 1'b0;
                                if (in_data == 8'h01) show <= 1'b1;
                            end else if (cmd == 8'h04 && pos == 12'd1) begin
                                hmask <= in_data[6:0];
                            end else if (cmd == 8'h03 && pos == 12'd1) begin
                                hmode <= (in_data > 8'd2) ? 2'd0 : in_data[1:0];
                            end else if (cmd == 8'h02 && pos == 12'd1) begin
                                wa <= (in_data > 8'd119 ? 14'd0 : {6'd0, in_data} * 14'd120) - 14'd1;   // the first pixel steps it to row * 120
                            end else if (cmd == 8'h02 && pos <= 12'd241) begin
                                if (!pos[0]) lo <= in_data;
                                else begin wd <= {in_data, lo}; wa <= wa + 14'd1; we <= 1'b1; end
                            end
                        end
                        pos <= pos + 12'd1;
                        left <= left - 12'd1;
                        if (left == 12'd1) st <= C;
                    end
                    default: begin crc_left <= crc_left - 2'd1; if (crc_left == 2'd1) st <= H; end
                endcase
            end
        end
    end
    reg [15:0] mem [0:14399];
    always @(posedge clk) if (we && wa < 14'd14400) mem[wa] <= wd;

    // ---------------- reader (clk_pix) ----------------
    (* ASYNC_REG = "TRUE" *) reg [1:0] show_s = 2'b00;
    reg  [9:0]  dx, dy;
    reg         in1 = 1'b0, in2 = 1'b0, in3 = 1'b0;
    reg  [13:0] ra = 14'd0;
    reg  [15:0] rd = 16'd0, rd3 = 16'd0;
    always @(posedge clk_pix) begin
        show_s <= {show_s[0], show};
        dx = x - X0; dy = y - Y0;
        in1 <= show_s[1] && x >= X0 && x < X0 + 240 && y >= Y0 && y < Y0 + 240;
        ra  <= {4'd0, dy[8:1]} * 14'd120 + {5'd0, dx[8:1]};
        rd  <= mem[ra];
        in2 <= in1;
        rd3 <= rd; in3 <= in2;
    end
    assign on  = in3;
    assign rgb = rd3;
endmodule
