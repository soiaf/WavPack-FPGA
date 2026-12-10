// SPDX-License-Identifier: BSD-3-Clause
// text_term.v -- an 80 x 30 character text terminal on 640 x 480 (8 x 16 font), for the BL616 link test. BSD, like common/.
// Writer side (clk_w): characters with valid / ready; printable ASCII 32-126 is written at the cursor, '\n' starts a new line
// ('\r' and other codes are ignored); at the end of a line it wraps; below the last line the screen scrolls by one line
// (a ring of 30 lines: the top line's index moves, and the new bottom line is cleared, 80 clocks with ready low).
// The player's menu: 0x01, row + 32, column + 32 moves the cursor there (screen row 0..29, column 0..79;
// nothing is cleared, nothing scrolls).
// Tags and names with accented letters: the characters are ISO 8859-1 (Latin-1): 0x20..0x7E and
// 0xA0..0xFF are printable (font8x16.v has both halves). Inverted text (background-coloured on the text colour: the selection
// bar) is not a bit of the character: 0x02 turns it on and 0x03 off for the characters written after it (it stays as set
// across cursor moves and new lines). The RAM holds 9 bits a character, bit 8 = inverted.
// Reader side (clk_pix): from dvi_timing's x / y gives the pixel 3 clocks later (character RAM, then font ROM).
module text_term (
    input  wire       clk_w,
    input  wire [7:0] ch,
    input  wire       ch_valid,
    output wire       ch_ready,
    input  wire       clk_pix,
    input  wire [9:0] x,
    input  wire [9:0] y,
    output wire       pix                    // 1 = text pixel (3 clocks after x / y)
);
    // ---------------- character RAM, 30 lines x 80 (address line * 80 + column), dual clock ----------------
    reg [8:0] ram [0:2399];
    integer k, kk;                           // (GowinSynthesis stops loops over 2000 iterations: two nested loops)
    initial for (k = 0; k < 30; k = k + 1) for (kk = 0; kk < 80; kk = kk + 1) ram[k * 80 + kk] = 9'h020;
    reg [11:0] wa;
    reg [8:0]  wd;
    reg        att = 1'b0;                   // inverted (0x02 on, 0x03 off)
    reg        we = 1'b0;
    always @(posedge clk_w) if (we) ram[wa] <= wd;

    // ---------------- writer ----------------
    reg [6:0] col = 7'd0;
    reg [4:0] row = 5'd0;                    // the cursor's line on the screen, 0..29
    reg [4:0] top = 5'd0;                    // the RAM line shown at the top
    reg       clr = 1'b0;                    // clearing a line
    reg [6:0] ccol = 7'd0;
    reg [4:0] cline = 5'd0;
    function [4:0] add30(input [4:0] a, input [4:0] b);
        reg [5:0] s; begin s = a + b; add30 = (s >= 6'd30) ? s - 6'd30 : s[4:0]; end
    endfunction
    function [11:0] lineaddr(input [4:0] l); lineaddr = {l, 6'd0} + {2'b00, l, 4'd0}; endfunction   // l * 80
    wire printable = (ch >= 8'h20 && ch < 8'h7F) || ch >= 8'hA0;   // ASCII and Latin-1
    reg  [1:0] esc = 2'd0;                   // 0x01 seen: 1 = the row comes next, 2 = the column
    reg  [4:0] esc_row = 5'd0;
    wire [7:0] chm = ch - 8'd32;

    // a character at the line end waits for the wrap; the bytes after 0x01 never wait (board, a row byte that came
    // when the line before was full, col 80, was held back but taken by the cursor move anyway, so it was used twice and the
    // column byte was then printed: rows landed in the wrong places)
    assign ch_ready = !clr && (esc != 2'd0 || !(printable && col == 7'd80));
    always @(posedge clk_w) begin
        we <= 1'b0;
        if (clr) begin
            we <= 1'b1; wa <= lineaddr(cline) + {5'd0, ccol}; wd <= 9'h020;
            if (ccol == 7'd79) clr <= 1'b0;
            ccol <= ccol + 7'd1;
        end else if (ch_valid && esc == 2'd1) begin
            esc_row <= (ch < 8'd32) ? 5'd0 : (chm > 8'd29) ? 5'd29 : chm[4:0];
            esc <= 2'd2;
        end else if (ch_valid && esc == 2'd2) begin
            row <= esc_row; col <= (ch < 8'd32) ? 7'd0 : (chm > 8'd79) ? 7'd79 : chm[6:0];
            esc <= 2'd0;
        end else if (ch_valid && ch == 8'h01) begin
            esc <= 2'd1;
        end else if (ch_valid && (ch == 8'h02 || ch == 8'h03)) begin
            att <= (ch == 8'h02);
        end else if (ch_valid) begin
            if (ch == 8'h0A || (printable && col == 7'd80)) begin      // new line (a printable one is written next time)
                if (row == 5'd29) begin
                    cline <= top; top <= add30(top, 5'd1); clr <= 1'b1; ccol <= 7'd0;   // scroll: old top line becomes the bottom
                end else row <= row + 5'd1;
                col <= 7'd0;
            end else if (printable) begin
                we <= 1'b1; wa <= lineaddr(add30(top, row)) + {5'd0, col}; wd <= {att, ch};
                col <= col + 7'd1;
            end
        end
    end

    // ---------------- reader ----------------
    (* ASYNC_REG = "TRUE" *) reg [4:0] top_s1 = 5'd0, top_s2 = 5'd0;    // quasi-static (a frame may show a half-scrolled state)
    always @(posedge clk_pix) begin top_s1 <= top; top_s2 <= top_s1; end
    reg  [11:0] ra;
    reg  [8:0]  rc;
    reg  [3:0]  fy;
    reg  [2:0]  fx0, fx1;
    always @(posedge clk_pix) begin
        ra  <= lineaddr(add30(top_s2, (y[8:4] < 5'd30) ? y[8:4] : 5'd0)) + {5'd0, x[9:3]};
        fy  <= y[3:0];
        fx0 <= x[2:0];
        fx1 <= fx0;
    end
    always @(posedge clk_pix) rc <= ram[ra];
    wire [7:0] frow;
    reg  [3:0] fy1;
    always @(posedge clk_pix) fy1 <= fy;
    font8x16 u_font (.clk(clk_pix), .addr({rc[7:0], fy1}), .data(frow));
    reg [2:0] fx2;
    reg       inv = 1'b0;
    always @(posedge clk_pix) begin fx2 <= fx1; inv <= rc[8]; end
    assign pix = frow[3'd7 - fx2] ^ inv;
endmodule
