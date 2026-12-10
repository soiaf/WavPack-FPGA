// SPDX-License-Identifier: BSD-3-Clause
// tb_kbd_pad.v -- kbd_pad: each mapped key sets its bit while down; unmapped keys and the non-extended codes of the arrows
// (keypad 8 / 2 / 4 / 6) do nothing. iverilog -g2012 -o t sim/tb_kbd_pad.v rtl/kbd_pad.v && vvp -n t
`timescale 1ns/1ps
module tb;
    reg clk = 0; always #5 clk = ~clk;
    reg [10:0] k = 0; wire [9:0] b; integer errs = 0;
    kbd_pad dut (.clk(clk), .ps2_key(k), .btn(b));
    task ev(input pressed, input ext, input [7:0] code); begin k = {~k[10], pressed, ext, code}; repeat (3) @(posedge clk); end endtask
    task chk(input [8:0] code, input [9:0] want); begin
        ev(1, code[8], code[7:0]); if (b !== want) begin errs = errs + 1; $display("key %03x down: %03x, want %03x", code, b, want); end
        ev(0, code[8], code[7:0]); if (b !== 0) begin errs = errs + 1; $display("key %03x up: %03x", code, b); end
    end endtask
    initial begin
        repeat (3) @(posedge clk);
        chk(9'h175, 10'h001); chk(9'h172, 10'h002); chk(9'h16B, 10'h004); chk(9'h174, 10'h008);
        chk(9'h05A, 10'h010); chk(9'h01C, 10'h010); chk(9'h066, 10'h020); chk(9'h032, 10'h020);
        chk(9'h022, 10'h040); chk(9'h035, 10'h080); chk(9'h00D, 10'h100); chk(9'h029, 10'h200);
        chk(9'h075, 10'h000); chk(9'h007, 10'h000);           // keypad 8 (not extended), F12
        ev(1, 1, 8'h75); ev(1, 0, 8'h5A); if (b !== 10'h011) begin errs = errs + 1; $display("two keys: %03x", b); end
        if (errs) $display("FAIL"); else $display("ALL PASS"); $finish;
    end
endmodule
