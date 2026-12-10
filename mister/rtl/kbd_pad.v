// SPDX-License-Identifier: BSD-3-Clause
// kbd_pad.v -- MiSTer's keyboard (hps_io ps2_key) as the player's buttons, in the firmware's pad bit order (common/c/m2_proto.h
// M5_PAD_*), held while the key is down. BSD.
//   arrows: up / down / left / right    Enter or A: A    Backspace or B: B    X: X (the log)    Y: Y (stop)
//   Tab: SELECT    Space: START (pause)
// (F12 stays MiSTer's menu key.)
module kbd_pad (
    input  wire        clk,
    input  wire [10:0] ps2_key,          // [10] toggles with every event, [9] pressed, [8] extended, [7:0] scan code (set 2)
    output reg  [9:0]  btn = 10'd0
);
    reg tg = 1'b0;
    always @(posedge clk) begin
        tg <= ps2_key[10];
        if (ps2_key[10] != tg) begin
            case ({ps2_key[8], ps2_key[7:0]})
            9'h175: btn[0] <= ps2_key[9];                     // up
            9'h172: btn[1] <= ps2_key[9];                     // down
            9'h16B: btn[2] <= ps2_key[9];                     // left
            9'h174: btn[3] <= ps2_key[9];                     // right
            9'h05A, 9'h01C: btn[4] <= ps2_key[9];             // Enter, A
            9'h066, 9'h032: btn[5] <= ps2_key[9];             // Backspace, B
            9'h022: btn[6] <= ps2_key[9];                     // X
            9'h035: btn[7] <= ps2_key[9];                     // Y
            9'h00D: btn[8] <= ps2_key[9];                     // Tab
            9'h029: btn[9] <= ps2_key[9];                     // Space
            default: ;
            endcase
        end
    end
endmodule
