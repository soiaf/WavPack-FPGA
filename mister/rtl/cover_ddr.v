// SPDX-License-Identifier: BSD-3-Clause
// cover_ddr.v -- the album cover for the MiSTer core, read from the HPS DDR3. BSD.
// The Linux program (mister/linux) decodes the cover to N x N RGB565 and writes it straight into the DDR3 at BASE: row r at
// BASE + r * 2^STRIDE_LOG2, pixel c at + 2c (little-endian: pixel 4k+i in bits [16i+15:16i] of the 64-bit word k). It is shown
// at its own size (no doubling, unlike the Tang's 120 x 120 block-RAM picture, tang/m5/cover_frames.v) at X0, Y0 on the
// 640 x 480 screen. Only the picture's display lines are held in the core: at the start of each screen line the next one's row
// is read (one burst of N / 4 words) into one half of a two-line buffer while the other half is shown.
// Shown / hidden by the same IMAGE frames as cover_frames.v (type 0x0B, payload 0x00 hide, 0x01 show); the Linux program
// hides the picture before writing a new one and shows it once written. Row frames (0x02) and the HDMI commands are ignored.
// A show takes effect at the next screen frame, so the first frame shown has all its lines read.
module cover_ddr #(
    parameter [31:0] BASE      = 32'h3820_0000,
    parameter integer STRIDE_LOG2 = 9,            // 512 bytes per row
    parameter integer N        = 240,             // multiple of 4, <= 256
    parameter integer X0       = 384,
    parameter integer Y0       = 48
) (
    input  wire        clk,                       // the link's clock (and the DDRAM port's)
    input  wire        rst_n,
    input  wire        in_valid,                  // the link's down bytes (frames)
    input  wire [7:0]  in_data,
    // DDRAM, reads only (through ddr_arb.v)
    input  wire        ddr_busy,
    output wire [7:0]  ddr_burstcnt,
    output reg  [28:0] ddr_addr = 29'd0,
    input  wire [63:0] ddr_dout,
    input  wire        ddr_dout_ready,
    output reg         ddr_rd = 1'b0,
    // the picture
    input  wire        clk_pix,
    input  wire [9:0]  x,
    input  wire [9:0]  y,
    output wire        on,                        // 3 clocks after x / y: this pixel is the picture's
    output wire [15:0] rgb                        // and its colour (RGB565)
);
    localparam integer W = N / 4;                 // words per row
    assign ddr_burstcnt = W[7:0];

    // ---------------- show / hide: IMAGE frames (clk) ----------------
    localparam [2:0] H = 3'd0, T = 3'd1, S0 = 3'd2, S1 = 3'd3, L0 = 3'd4, L1 = 3'd5, P = 3'd6, C = 3'd7;
    reg  [2:0]  st = H;
    reg         is_img = 1'b0, first = 1'b0, show = 1'b0;
    reg  [7:0]  len_lo = 8'd0;
    reg  [11:0] left = 12'd0;
    reg  [1:0]  crc_left = 2'd0;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin st <= H; show <= 1'b0; end
        else if (in_valid) begin
            case (st)
                H:  if (in_data == 8'hA5) st <= T;
                T:  begin is_img <= (in_data == 8'h0B); st <= S0; end
                S0: st <= S1;
                S1: st <= L0;
                L0: begin len_lo <= in_data; st <= L1; end
                L1: begin
                    if ({in_data, len_lo} > 16'd2048) st <= H;
                    else begin left <= {in_data[3:0], len_lo}; first <= 1'b1; crc_left <= 2'd2; st <= ({in_data, len_lo} == 16'd0) ? C : P; end
                end
                P:  begin
                    if (is_img && first) begin
                        if (in_data == 8'h00) show <= 1'b0;
                        if (in_data == 8'h01) show <= 1'b1;
                    end
                    first <= 1'b0;
                    left <= left - 12'd1;
                    if (left == 12'd1) st <= C;
                end
                default: begin crc_left <= crc_left - 2'd1; if (crc_left == 2'd1) st <= H; end
            endcase
        end
    end

    // ---------------- the line requests (clk_pix): at the start of each screen line, the picture's row for the next one ----------------
    (* ASYNC_REG = "TRUE" *) reg [1:0] show_s = 2'b00;
    reg         show_p = 1'b0;                     // shown in this screen frame
    reg  [9:0]  req_row = 10'd0;                   // stable for a whole line once requested
    reg         req_t = 1'b0;
    wire [9:0]  ny = (y == 10'd524) ? 10'd0 : y + 10'd1;
    always @(posedge clk_pix) begin
        show_s <= {show_s[0], show};
        if (!show_s[1]) show_p <= 1'b0;
        else if (x == 10'd0 && y == 10'd0) show_p <= 1'b1;
        if (x == 10'd0 && ny >= Y0 && ny < Y0 + N) begin req_row <= ny - Y0; req_t <= !req_t; end
    end

    // ---------------- the reader (clk) ----------------
    (* ASYNC_REG = "TRUE" *) reg [1:0] req_s = 2'b00;
    reg         ack_t = 1'b0;                      // the last request taken (a request is never lost while a burst is still
                                                   // arriving: review)
    reg  [63:0] lb [0:127];                        // two rows of 64 words
    reg         lb_we = 1'b0;
    reg  [6:0]  lb_wa = 7'd0;
    reg  [63:0] lb_wd = 64'd0;
    always @(posedge clk) if (lb_we) lb[lb_wa] <= lb_wd;
    reg  [1:0]  fs = 2'd0;                         // 0 idle, 1 asking, 2 data
    reg  [7:0]  cnt = 8'd0;
    reg         half = 1'b0;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin fs <= 2'd0; ddr_rd <= 1'b0; lb_we <= 1'b0; req_s <= 2'b00; ack_t <= 1'b0; end
        else begin
            req_s <= {req_s[0], req_t};
            lb_we <= 1'b0;
            case (fs)
                2'd0: if (req_s[1] != ack_t) begin
                          ack_t <= req_s[1];
                          if (show) begin
                              ddr_addr <= BASE[31:3] + ({19'd0, req_row} << (STRIDE_LOG2 - 3));
                              ddr_rd <= 1'b1; half <= req_row[0]; cnt <= 8'd0; fs <= 2'd1;
                          end
                      end
                2'd1: if (!ddr_busy) begin ddr_rd <= 1'b0; fs <= 2'd2; end
                default: if (ddr_dout_ready) begin
                          lb_we <= 1'b1; lb_wa <= {half, cnt[5:0]}; lb_wd <= ddr_dout;
                          cnt <= cnt + 8'd1;
                          if (cnt == W - 1) fs <= 2'd0;
                      end
            endcase
        end
    end

    // ---------------- the pixels (clk_pix) ----------------
    reg  [9:0]  dx, dy;
    reg         in1 = 1'b0, in2 = 1'b0, in3 = 1'b0;
    reg  [6:0]  ra = 7'd0;
    reg  [1:0]  sel1 = 2'd0, sel2 = 2'd0;
    reg  [63:0] q = 64'd0;
    reg  [15:0] rd3 = 16'd0;
    always @(posedge clk_pix) begin
        dx = x - X0; dy = y - Y0;
        in1  <= show_p && x >= X0 && x < X0 + N && y >= Y0 && y < Y0 + N;
        ra   <= {dy[0], dx[7:2]};
        sel1 <= dx[1:0];
        q    <= lb[ra]; sel2 <= sel1; in2 <= in1;
        rd3  <= q[16*sel2 +: 16]; in3 <= in2;
    end
    assign on  = in3;
    assign rgb = rd3;
endmodule
