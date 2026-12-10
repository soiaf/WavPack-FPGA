// SPDX-License-Identifier: BSD-3-Clause
// video_640.v -- 640 x 480 timing for the core's picture (800 x 525 per frame; at 24.583 MHz, 58.5 Hz), as the Tang's dvi_timing
// but with active-high syncs and blanking flags for the MiSTer framework. BSD.
module video_640 (
    input  wire       clk,
    output reg  [9:0] x = 10'd0,
    output reg  [9:0] y = 10'd0,
    output wire       de,
    output wire       hblank,
    output wire       vblank,
    output wire       hs,                // active high
    output wire       vs                 // active high
);
    always @(posedge clk) begin
        if (x == 10'd799) begin x <= 10'd0; y <= (y == 10'd524) ? 10'd0 : y + 10'd1; end
        else x <= x + 10'd1;
    end
    assign hblank = (x >= 10'd640);
    assign vblank = (y >= 10'd480);
    assign de = !hblank && !vblank;
    assign hs = (x >= 10'd656) && (x < 10'd752);
    assign vs = (y >= 10'd490) && (y < 10'd492);
endmodule
