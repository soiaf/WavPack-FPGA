// SPDX-License-Identifier: BSD-3-Clause
// tb_text_term.v -- text_term's cursor move (0x01 row col) and inverted characters (0x02 / 0x03,
// and Latin-1 characters 0xA0..0xFF); and that ordinary text and scrolling still work. iverilog -g2012 -o t sim/tb_text_term.v text_term.v font8x16.v && vvp -n t
`timescale 1ns/1ps
module tb_text_term;
    reg clk = 0; always #5 clk = ~clk;
    reg [7:0] ch = 0; reg v = 0; wire rdy;
    reg [9:0] x = 0, y = 0;
    wire pix;
    text_term u (.clk_w(clk), .ch(ch), .ch_valid(v), .ch_ready(rdy), .clk_pix(clk), .x(x), .y(y), .pix(pix));
    task put(input [7:0] c); begin ch = c; v = 1; @(posedge clk); while (!rdy) @(posedge clk); #1 v = 0; end endtask
    task puts(input [8*40-1:0] s, input integer n); integer i; begin for (i = n - 1; i >= 0; i = i - 1) put(s[8*i +: 8]); end endtask
    function [8:0] at(input integer r, input integer c); at = u.ram[((u.top + r) % 30) * 80 + c]; endfunction
    integer errors = 0, i, on;
    initial begin
        #20;
        puts("hello\n", 6);
        put(8'h01); put(32 + 5); put(32 + 10); puts("ABC", 3);
        put(8'h01); put(32 + 7); put(32 + 0); put(8'h02); put("H"); put(8'hE9); put(8'h03); put("x");   // inverted "H", e acute; then plain
        put(8'h01); put(32 + 8); put(32 + 0); put(8'hC9); put(8'h80); put(8'h9F); put("y");   // E acute plain; 0x80..0x9F ignored
        put(8'h01); put(32 + 99); put(32 + 200);                            // clamped: row 29, column 79
        put("Z");
        // a full row (80 characters: the cursor ends at column 80) and then a cursor move, as the player firmware draws its rows
        put(8'h01); put(32 + 10); put(32 + 0); for (i = 0; i < 80; i = i + 1) put("a" + i % 26);
        put(8'h01); put(32 + 11); put(32 + 0); for (i = 0; i < 80; i = i + 1) put("A" + i % 26);
        put(8'h01); put(32 + 12); put(32 + 5); put("!");
        repeat (5) @(posedge clk);
        if (at(10, 0) !== {1'b0, "a"} || at(10, 79) !== {1'b0, "b"} || at(11, 0) !== {1'b0, "A"} || at(11, 79) !== {1'b0, "B"} || at(12, 5) !== {1'b0, "!"} || at(12, 0) !== 9'h020)
            begin errors = errors + 1; $display("ERROR: full rows then cursor moves: %c %c %c %c %c", at(10, 0), at(10, 79), at(11, 0), at(11, 79), at(12, 5)); end
        if (u.top !== 5'd0) begin errors = errors + 1; $display("ERROR: full rows scrolled the screen"); end
        if (at(0, 0) !== 9'h068 || at(0, 4) !== 9'h06F) begin errors = errors + 1; $display("ERROR: hello"); end
        if (at(5, 10) !== 9'h041 || at(5, 12) !== 9'h043) begin errors = errors + 1; $display("ERROR: goto 5,10"); end
        if (at(7, 0) !== 9'h148 || at(7, 1) !== 9'h1E9 || at(7, 2) !== 9'h078) begin errors = errors + 1; $display("ERROR: inverted chars stored %h %h %h", at(7, 0), at(7, 1), at(7, 2)); end
        if (at(8, 0) !== 9'h0C9 || at(8, 1) !== 9'h079) begin errors = errors + 1; $display("ERROR: Latin-1 / ignored codes %h %h", at(8, 0), at(8, 1)); end
        if (at(29, 79) !== 9'h05A) begin errors = errors + 1; $display("ERROR: clamped goto"); end
        // the inverted cell: draw row 7, column 0 (y = 7*16+8, x 0..7) and count lit pixels: mostly lit ('H' inverted)
        on = 0;
        for (i = 0; i < 8; i = i + 1) begin y = 7 * 16 + 3; x = i; repeat (4) @(posedge clk); on = on + pix; end
        if (on < 6) begin errors = errors + 1; $display("ERROR: inverted cell has %0d of 8 pixels lit on a blank row of the glyph", on); end
        // the Latin-1 glyph: E acute (row 8, column 0) has its accent in the glyph's rows 0..2
        on = 0;
        for (i = 0; i < 24; i = i + 1) begin y = 8 * 16 + i / 8; x = i % 8; repeat (4) @(posedge clk); on = on + pix; end
        if (on == 0) begin errors = errors + 1; $display("ERROR: no accent drawn on E acute"); end
        // scrolling still works from the bottom line: a newline there scrolls
        put(8'h01); put(32 + 29); put(32 + 0); put(8'h0A); repeat (100) @(posedge clk);
        if (u.top !== 5'd1) begin errors = errors + 1; $display("ERROR: no scroll (top %0d)", u.top); end
        if (errors == 0) $display("ALL PASS"); else $display("SOME CHECKS FAILED (%0d)", errors);
        $finish;
    end
endmodule
