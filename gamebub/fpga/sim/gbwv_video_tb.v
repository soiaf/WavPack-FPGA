// SPDX-License-Identifier: CERN-OHL-S-2.0
// gbwv_video_tb.v: gbwv_video.v on its own (iverilog -g2012 gbwv_video_tb.v ../rtl/gbwv_video.v && vvp a.out). The frames are
// captured as the Game Bub platform does (HandheldTop: x / y counters reset on vblank, the next line on an hblank edge, a pixel
// on data enable) and checked: frame size, the cover at the top left (as written, through mid-frame writes too), the
// background elsewhere, everything background while the cover is hidden.
`timescale 1ns/1ps
module gbwv_video_tb;
    localparam W = 180, H = 120, C = 120, FC = 23000;
    reg clock = 0; always #30 clock = ~clock;
    reg rst_n = 0;
    reg wr_pix = 0; reg [13:0] pix_idx = 0; reg [14:0] pix_data = 0; reg show = 0; reg [14:0] bg = 15'h1234;
    wire [4:0] r, g, b; wire de, hb, vb;
    gbwv_video #(.VID_W(W), .VID_H(H), .COV(C), .FRAME_CLKS(FC)) dut (
        .clock(clock), .rst_n(rst_n), .wr_pix(wr_pix), .pix_idx(pix_idx), .pix_data(pix_data), .show(show), .bg(bg),
        .vid_r(r), .vid_g(g), .vid_b(b), .vid_de(de), .vid_hblank(hb), .vid_vblank(vb));

    function [14:0] pat(input integer i, input integer k); pat = (i * 37 + k * 1013 + (i >> 5)) & 15'h7FFF; endfunction

    // the platform's capture
    reg [14:0] fb [0:W*H-1];
    integer fx = 0, fy = 0, npix = 0, frames = 0, errors = 0;
    reg vb_q = 1, hb_q = 0;
    always @(posedge clock) begin
        vb_q <= vb; hb_q <= hb;
        if (vb && !vb_q) begin frames = frames + 1; end
        if (vb) begin fx = 0; fy = 0; end
        else if (hb) begin if (!hb_q) begin fx = 0; fy = fy + 1; end end
        else if (de) begin
            if (fx < W && fy < H) fb[fy * W + fx] = {r, g, b};
            else begin errors = errors + 1; if (errors < 5) $display("ERROR: pixel outside the frame at %0d,%0d", fx, fy); end
            fx = fx + 1; npix = npix + 1;
        end
    end

    task wait_frame; begin @(posedge vb); npix = 0; @(posedge vb); end endtask   // one whole frame between two vblank starts
    task check(input integer k, input integer showc); integer x, y; reg [14:0] want; begin
        if (npix != W * H) begin errors = errors + 1; $display("ERROR: %0d pixels in a frame (want %0d)", npix, W * H); end
        for (y = 0; y < H; y = y + 1) for (x = 0; x < W; x = x + 1) begin
            want = (showc && x < C && y < C) ? pat(y * C + x, k) : bg;
            if (fb[y * W + x] !== want) begin
                errors = errors + 1;
                if (errors < 8) $display("ERROR: pixel %0d,%0d = %h, want %h (cover %0d, shown %0d)", x, y, fb[y * W + x], want, k, showc);
            end
        end
    end endtask
    task write_cover(input integer k); integer i; begin
        for (i = 0; i < C * C; i = i + 1) begin
            @(negedge clock); wr_pix = 1; pix_idx = i; pix_data = pat(i, k);
        end
        @(negedge clock); wr_pix = 0;
        // out of range: ignored
        @(negedge clock); wr_pix = 1; pix_idx = C * C; pix_data = 15'h7FFF; @(negedge clock); wr_pix = 0;
    end endtask

    initial begin
        repeat (5) @(posedge clock); rst_n = 1;
        wait_frame; check(0, 0);                    // nothing shown: background
        write_cover(1); show = 1;
        wait_frame; check(1, 1);
        bg = 15'h5AA5; wait_frame; check(1, 1);     // a new background
        // a new cover written while frames are drawn, hidden meanwhile
        show = 0; write_cover(2); wait_frame; check(2, 0); show = 1; wait_frame; check(2, 1);
        $display("%0d frames, %0d errors", frames, errors);
        if (errors == 0) $display("GBWV VIDEO CHECKS PASSED");
        $finish;
    end
endmodule
