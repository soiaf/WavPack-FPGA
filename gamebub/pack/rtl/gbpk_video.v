// SPDX-License-Identifier: BSD-3-Clause
// gbpk_video.v   Game Bub pack core: the picture (system clock). BSD (as common/rtl).
// A VID_W x VID_H picture redrawn every frame (FRAME_CLKS clocks; the framework scales it by 3 onto the 720 x 480 panel), as
// gamebub/fpga/rtl/gbwv_video.v, but drawn by the core itself (there is no MCU screen over it in a drop-in core):
//   - a text layer of COLS x ROWS cells, 6 x 13 pixels each (gbpk_font.v, Latin-1), every cell {attr[1:0], code[7:0]}:
//     attr 0 normal, 1 selected (a bar), 2 a heading, 3 dim; written by the menu processor (txt_we, cell index row x COLS + col);
//   - the album cover, 120 x 120 RGB555, at (COV_X, COV_Y) over the text while `show`; its memory written by FileRead over the
//     host bus: 32-bit writes, two pixels each (pixel 2k in [15:0], 2k + 1 in [31:16]), byte address 4k (the second pixel is
//     stored a clock later: the bus takes at least two clocks per write).
module gbpk_video #(
    parameter integer VID_W      = 240,
    parameter integer VID_H      = 160,
    parameter integer COLS       = 40,      // 6-pixel cells
    parameter integer ROWS       = 12,      // 13-pixel cells: 156 lines, the last 4 lines background
    parameter integer COV        = 120,
    parameter integer COV_X      = 0,
    parameter integer COV_Y      = 20,      // the cover centred vertically
    parameter integer FRAME_CLKS = 279687
) (
    input  wire        clock,
    input  wire        rst_n,
    input  wire        cov_we,              // a 32-bit write into the cover's window
    input  wire [12:0] cov_wa,              // its word address (pixels 2 wa, 2 wa + 1)
    input  wire [31:0] cov_wd,
    input  wire        show,
    input  wire        txt_we,
    input  wire [9:0]  txt_wa,
    input  wire [9:0]  txt_wd,
    output reg  [4:0]  vid_r,
    output reg  [4:0]  vid_g,
    output reg  [4:0]  vid_b,
    output reg         vid_de,
    output reg         vid_hblank,
    output reg         vid_vblank
);
    localparam integer NPIX = COV * COV;
    // colours (RGB555)
    localparam [14:0] C_BG = {5'd2, 5'd3, 5'd5}, C_FG = {5'd25, 5'd25, 5'd25}, C_SELBG = {5'd5, 5'd10, 5'd19},
                      C_SELFG = {5'd31, 5'd31, 5'd31}, C_HEAD = {5'd31, 5'd26, 5'd10}, C_DIM = {5'd14, 5'd15, 5'd17};

    // ---------------- the cover's memory (simple dual port) ----------------
    // one write port (the two pixels' writes chosen before it) and one read port: Vivado then builds it from block RAM (with
    // two write statements it made it from LUTs: 9,000 of them, first Vivado build)
    (* ram_style = "block" *) reg [14:0] cmem [0:NPIX-1];
    reg [14:0] cq;
    reg [13:0] ca;
    reg        hi_pend;
    reg [13:0] hi_a;
    reg [14:0] hi_d;
    wire [13:0] lo_a = {cov_wa, 1'b0};
    wire        cw_en = cov_we ? (lo_a < NPIX) : (hi_pend && hi_a < NPIX);
    wire [13:0] cw_a  = cov_we ? lo_a : hi_a;
    wire [14:0] cw_d  = cov_we ? cov_wd[14:0] : hi_d;
    always @(posedge clock) begin
        if (cw_en) cmem[cw_a] <= cw_d;
        cq <= cmem[ca];
    end
    always @(posedge clock or negedge rst_n) begin
        if (!rst_n) begin hi_pend <= 1'b0; hi_a <= 14'd0; hi_d <= 15'd0; end
        else if (cov_we) begin hi_pend <= 1'b1; hi_a <= lo_a + 14'd1; hi_d <= cov_wd[30:16]; end
        else hi_pend <= 1'b0;
    end

    // ---------------- the text cells ----------------
    reg [9:0] tmem [0:1023];
    reg [9:0] tq;
    reg [9:0] ta;
    always @(posedge clock) begin
        if (txt_we) tmem[txt_wa] <= txt_wd;
        tq <= tmem[ta];
    end
    reg  [11:0] fa;
    wire [5:0]  fq;
    gbpk_font u_font (.clk(clock), .addr(fa), .data(fq));

    // ---------------- the raster: A (position, addresses) -> B (cell, cover read) -> C (font address) -> E (font read) -> the pixel ----------------
    localparam integer TXT_H = ROWS * 13;   // lines with text
    reg [19:0] fclk;
    reg [7:0]  vx, vy;
    reg [2:0]  cx;                          // pixel in the cell (0-5)
    reg [3:0]  ry;                          // line in the cell (0-12)
    reg [9:0]  tcell, rowbase;
    reg [13:0] caddr;
    reg        a_de, a_hb, a_vb, a_cov, a_txt;
    reg [2:0]  a_cx;
    reg [3:0]  a_ry;
    reg        b_de, b_hb, b_vb, b_cov, b_txt;
    reg [2:0]  b_cx;
    reg [3:0]  b_ry;
    reg        c_de, c_hb, c_vb, c_cov;
    reg [2:0]  c_cx;
    reg [1:0]  c_attr;
    reg [14:0] c_cq;
    reg        e_de, e_hb, e_vb, e_cov;     // E: waits for the font ROM's data
    reg [2:0]  e_cx;
    reg [1:0]  e_attr;
    reg [14:0] e_cq;
    always @(posedge clock) begin
        if (!rst_n) begin
            fclk <= 20'd0; vx <= 8'd0; vy <= 8'd0; cx <= 3'd0; ry <= 4'd0; tcell <= 10'd0; rowbase <= 10'd0; caddr <= 14'd0;
            ca <= 14'd0; ta <= 10'd0; fa <= 12'd0;
            a_de <= 1'b0; a_hb <= 1'b0; a_vb <= 1'b1; a_cov <= 1'b0; a_txt <= 1'b0; a_cx <= 3'd0; a_ry <= 4'd0;
            b_de <= 1'b0; b_hb <= 1'b0; b_vb <= 1'b1; b_cov <= 1'b0; b_txt <= 1'b0; b_cx <= 3'd0; b_ry <= 4'd0;
            c_de <= 1'b0; c_hb <= 1'b0; c_vb <= 1'b1; c_cov <= 1'b0; c_cx <= 3'd0; c_attr <= 2'd0; c_cq <= 15'd0;
            e_de <= 1'b0; e_hb <= 1'b0; e_vb <= 1'b1; e_cov <= 1'b0; e_cx <= 3'd0; e_attr <= 2'd0; e_cq <= 15'd0;
            vid_de <= 1'b0; vid_hblank <= 1'b0; vid_vblank <= 1'b1; vid_r <= 5'd0; vid_g <= 5'd0; vid_b <= 5'd0;
        end else begin
            // A
            a_de <= 1'b0; a_hb <= 1'b0; a_vb <= 1'b0; a_cov <= 1'b0; a_txt <= 1'b0;
            fclk <= fclk + 20'd1;
            if (fclk == FRAME_CLKS - 1) begin
                fclk <= 20'd0; vx <= 8'd0; vy <= 8'd0; cx <= 3'd0; ry <= 4'd0; tcell <= 10'd0; rowbase <= 10'd0; caddr <= 14'd0; a_vb <= 1'b1;
            end else if (vy == VID_H) begin
                a_vb <= 1'b1;
            end else if (vx == VID_W) begin
                a_hb <= 1'b1; vx <= 8'd0; vy <= vy + 8'd1; cx <= 3'd0;
                // the next line's first cell: the same text row unless this was its 13th line
                if (ry == 4'd12) begin ry <= 4'd0; rowbase <= rowbase + COLS[9:0]; tcell <= rowbase + COLS[9:0]; end
                else begin ry <= ry + 4'd1; tcell <= rowbase; end
            end else begin
                a_de <= 1'b1; vx <= vx + 8'd1;
                ta <= tcell; a_cx <= cx; a_ry <= ry; a_txt <= (vy < TXT_H);
                if (cx == 3'd5) begin cx <= 3'd0; tcell <= tcell + 10'd1; end else cx <= cx + 3'd1;
                if (vx >= COV_X && vx < COV_X + COV && vy >= COV_Y && vy < COV_Y + COV) begin
                    a_cov <= 1'b1; ca <= caddr; caddr <= caddr + 14'd1;
                end
            end
            // B: the cell and the cover pixel are read
            b_de <= a_de; b_hb <= a_hb; b_vb <= a_vb; b_cov <= a_cov; b_txt <= a_txt; b_cx <= a_cx; b_ry <= a_ry;
            // C: the glyph row is read (below the last text row: a blank cell)
            c_de <= b_de; c_hb <= b_hb; c_vb <= b_vb; c_cov <= b_cov; c_cx <= b_cx;
            fa <= b_txt ? {tq[7:0], b_ry} : 12'd0; c_attr <= b_txt ? tq[9:8] : 2'd0; c_cq <= cq;
            e_de <= c_de; e_hb <= c_hb; e_vb <= c_vb; e_cov <= c_cov; e_cx <= c_cx; e_attr <= c_attr; e_cq <= c_cq;
            // D: the pixel (the font's row has come)
            vid_de <= e_de; vid_hblank <= e_hb; vid_vblank <= e_vb;
            begin : px
                reg on; reg [14:0] col;
                on = fq[3'd5 - e_cx];
                case (e_attr)
                    2'd1:    col = on ? C_SELFG : C_SELBG;
                    2'd2:    col = on ? C_HEAD : C_BG;
                    2'd3:    col = on ? C_DIM : C_BG;
                    default: col = on ? C_FG : C_BG;
                endcase
                if (e_cov && show) col = e_cq;
                vid_r <= col[14:10]; vid_g <= col[9:5]; vid_b <= col[4:0];
            end
        end
    end
endmodule
