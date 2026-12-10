// SPDX-License-Identifier: CERN-OHL-S-2.0
// gbwv_video.v   Game Bub WavPack player: the core's video. A VID_W x VID_H picture,
// redrawn every frame (FRAME_CLKS system clocks, 60 Hz): the cover, COV x COV pixels at the top left, from its own block RAM,
// and a plain background colour elsewhere (and where the cover is hidden). The platform scales the picture by 4 (180 x 120 ->
// 720 x 480, the same area as the UI overlay), so the cover fills the left 480 x 480 of the panel; the UI leaves that part
// transparent where it should show.
//
// The MCU writes the cover with 16-bit host writes (RGB555: [14:10] red, [9:5] green, [4:0] blue), pixel i at byte offset 2 x i
// of the window (gbwv_core.v: 0x0003_0000), row by row; `show` is cleared while it writes, so a half-written cover is not seen.
// The display follows the core's frames (vblank), so the picture must keep coming: as the colour cycle before it did.
module gbwv_video #(
    parameter integer VID_W      = 180,
    parameter integer VID_H      = 120,
    parameter integer COV        = 120,      // the cover's side (COV <= VID_H, COV <= VID_W)
    parameter integer FRAME_CLKS = 279687
) (
    input  wire        clock,
    input  wire        rst_n,
    // cover memory and controls (from the host bus, same clock)
    input  wire        wr_pix,
    input  wire [13:0] pix_idx,
    input  wire [14:0] pix_data,
    input  wire        show,               // 1: draw the cover; 0: the background colour there too
    input  wire [14:0] bg,
    // video (VideoV0 of the Chisel wrapper)
    output reg  [4:0]  vid_r,
    output reg  [4:0]  vid_g,
    output reg  [4:0]  vid_b,
    output reg         vid_de,
    output reg         vid_hblank,
    output reg         vid_vblank
);
    localparam integer NPIX = COV * COV;

    // the cover: simple dual port block RAM (one write port from the host bus, one read port for the picture)
    reg [14:0] mem [0:NPIX-1];
    reg [14:0] q;
    reg [13:0] a_addr;
    always @(posedge clock) begin
        if (wr_pix && pix_idx < NPIX) mem[pix_idx] <= pix_data;
        q <= mem[a_addr];
    end

    // stage A: the raster (pixel, line end, frame end) and the cover address; stage B: the memory read; then the outputs
    reg [19:0] fclk;
    reg [7:0]  vx, vy;
    reg [13:0] caddr;
    reg        a_de, a_hb, a_vb, a_cov;
    reg        b_de, b_hb, b_vb, b_cov;
    always @(posedge clock) begin
        if (!rst_n) begin
            fclk <= 20'd0; vx <= 8'd0; vy <= 8'd0; caddr <= 14'd0; a_addr <= 14'd0;
            a_de <= 1'b0; a_hb <= 1'b0; a_vb <= 1'b1; a_cov <= 1'b0;
            b_de <= 1'b0; b_hb <= 1'b0; b_vb <= 1'b1; b_cov <= 1'b0;
            vid_de <= 1'b0; vid_hblank <= 1'b0; vid_vblank <= 1'b1; vid_r <= 5'd0; vid_g <= 5'd0; vid_b <= 5'd0;
        end else begin
            a_de <= 1'b0; a_hb <= 1'b0; a_vb <= 1'b0; a_cov <= 1'b0;
            fclk <= fclk + 20'd1;
            if (fclk == FRAME_CLKS - 1) begin
                fclk <= 20'd0; vx <= 8'd0; vy <= 8'd0; caddr <= 14'd0; a_vb <= 1'b1;
            end else if (vy == VID_H) begin
                a_vb <= 1'b1;
            end else if (vx == VID_W) begin
                a_hb <= 1'b1; vx <= 8'd0; vy <= vy + 8'd1;
            end else begin
                a_de <= 1'b1; vx <= vx + 8'd1;
                if (vx < COV && vy < COV) begin a_cov <= 1'b1; a_addr <= caddr; caddr <= caddr + 14'd1; end
            end
            b_de <= a_de; b_hb <= a_hb; b_vb <= a_vb; b_cov <= a_cov;
            vid_de <= b_de; vid_hblank <= b_hb; vid_vblank <= b_vb;
            if (b_cov && show) begin vid_r <= q[14:10]; vid_g <= q[9:5]; vid_b <= q[4:0]; end
            else               begin vid_r <= bg[14:10]; vid_g <= bg[9:5]; vid_b <= bg[4:0]; end
        end
    end
endmodule
