// SPDX-License-Identifier: BSD-3-Clause
// gp_screen.v -- Tang Console gamepad test (test 4): the status screen, drawn straight from the two USB ports' registers (no
// text RAM). BSD, like common/. Template ROM: 16 rows x 128 codes; a code < 0x80 is that character, a code >= 0x80 a field:
// bit 6 = port (0 = left / usb1, 1 = right / usb2), bits 5:0 = field (see fch below). Text pixels 3 clocks after x / y.
module gp_screen (
    input  wire        clk_pix,
    input  wire [9:0]  x, y,
    // per port, quasi-static (synchronised here): {port 1, port 0}
    input  wire [127:0] rep,          // the last HID report (8 bytes, byte 0 in bits 7:0)
    input  wire [63:0]  vidpid,       // {PID, VID}
    input  wire [31:0]  rcnt,         // reports received (16 bits each)
    input  wire [31:0]  ecnt,         // connection errors (16 bits each)
    input  wire [31:0]  rcnt2,        // re-enumerations (16 bits each)
    input  wire [3:0]   typ,          // 0 none, 1 keyboard, 2 mouse, 3 gamepad
    input  wire [1:0]   dp, dm,       // line levels
    input  wire [19:0]  btn,          // decoded: {T S Y X B A R L D U} per port
    input  wire [15:0]  secs,         // seconds since start
    output wire        txt_row,       // this pixel is on the text area
    output wire        txt_pix,       // a text pixel
    output wire        hi_pix         // a highlighted (pressed button) character
);
`include "gp_template.vh"
    (* ASYNC_REG = "TRUE" *) reg [127:0] rep1, rep2;
    (* ASYNC_REG = "TRUE" *) reg [63:0]  vp1, vp2;
    (* ASYNC_REG = "TRUE" *) reg [31:0]  rc1, rc2, ec1, ec2, rr1, rr2;
    (* ASYNC_REG = "TRUE" *) reg [3:0]   ty1, ty2;
    (* ASYNC_REG = "TRUE" *) reg [1:0]   dp1, dp2, dm1, dm2;
    (* ASYNC_REG = "TRUE" *) reg [19:0]  bt1, bt2;
    (* ASYNC_REG = "TRUE" *) reg [15:0]  sc1, sc2;
    always @(posedge clk_pix) begin
        rep1 <= rep; rep2 <= rep1; vp1 <= vidpid; vp2 <= vp1; rc1 <= rcnt; rc2 <= rc1; ec1 <= ecnt; ec2 <= ec1; rr1 <= rcnt2; rr2 <= rr1;
        ty1 <= typ; ty2 <= ty1; dp1 <= dp; dp2 <= dp1; dm1 <= dm; dm2 <= dm1; bt1 <= btn; bt2 <= bt1; sc1 <= secs; sc2 <= sc1;
    end
    function [7:0] hexc(input [3:0] v); hexc = (v < 4'd10) ? 8'h30 + {4'd0, v} : 8'h37 + {4'd0, v}; endfunction
    function [3:0] nib16(input [15:0] v, input [1:0] i); nib16 = v[15 - 4 * i -: 4]; endfunction   // i = 0: top nibble
    // the field's character
    reg [7:0] fch; reg hi;
    reg [63:0] r; reg [31:0] vpp; reg [15:0] rcc, ecc, rrc; reg [1:0] tyy; reg dpp, dmm; reg [9:0] bb;
    reg [5:0] f; reg p;
    function [7:0] tname(input [1:0] t, input [2:0] i);
        reg [63:0] s; begin
            case (t) 2'd1: s = "keyboard"; 2'd2: s = "mouse   "; 2'd3: s = "gamepad "; default: s = "none    "; endcase
            tname = s[63 - 8 * i -: 8];
        end
    endfunction
    function [7:0] bname(input [3:0] i);
        reg [79:0] s; begin s = "UDLRABXYST"; bname = s[79 - 8 * i -: 8]; end
    endfunction
    always @(*) begin
        fch = 8'h3F; hi = 1'b0;
        r   = p ? rep2[127:64] : rep2[63:0];
        vpp = p ? vp2[63:32] : vp2[31:0];
        rcc = p ? rc2[31:16] : rc2[15:0];
        ecc = p ? ec2[31:16] : ec2[15:0];
        rrc = p ? rr2[31:16] : rr2[15:0];
        tyy = p ? ty2[3:2] : ty2[1:0];
        dpp = p ? dp2[1] : dp2[0];
        dmm = p ? dm2[1] : dm2[0];
        bb  = p ? bt2[19:10] : bt2[9:0];
        if (f < 6'd16) fch = hexc(r[8 * f[5:1] + (f[0] ? 0 : 4) +: 4]);      // report byte f/2, high nibble first
        else if (f < 6'd20) fch = hexc(nib16(vpp[15:0], f[1:0]));            // VID
        else if (f < 6'd24) fch = hexc(nib16(vpp[31:16], f[1:0]));           // PID
        else if (f < 6'd28) fch = hexc(nib16(rcc, f[1:0]));
        else if (f < 6'd32) fch = hexc(nib16(ecc, f[1:0]));
        else if (f == 6'd32) fch = dpp ? 8'h31 : 8'h30;
        else if (f == 6'd33) fch = dmm ? 8'h31 : 8'h30;
        else if (f < 6'd42) fch = tname(tyy, f[2:0] - 3'd2);                 // 34..41
        else if (f < 6'd52) begin fch = bb[f - 6'd42] ? bname(f - 6'd42) : 8'h2D; hi = bb[f - 6'd42]; end
        else if (f < 6'd56) fch = hexc(nib16(sc2, f[1:0]));                  // seconds
        else if (f < 6'd60) fch = hexc(nib16(rrc, f[1:0]));                  // re-enumerations
    end
    wire        row_on = (y < 10'd256) && (x < 10'd640);
    reg  [7:0]  tc;
    reg  [7:0]  ch;
    reg  [3:0]  fy0 = 4'd0, fy1 = 4'd0;
    reg  [2:0]  fx0 = 3'd0, fx1 = 3'd0, fx2 = 3'd0;
    reg  [2:0]  on = 3'd0;
    reg  [1:0]  hh = 2'd0;
    always @(*) begin p = tc[6]; f = tc[5:0]; end
    always @(posedge clk_pix) begin
        tc  <= trom[{y[7:4], x[9:3]}];
        fy0 <= y[3:0]; fy1 <= fy0;
        fx0 <= x[2:0]; fx1 <= fx0; fx2 <= fx1;
        on  <= {on[1:0], row_on};
        ch  <= tc[7] ? fch : tc;
        hh  <= {hh[0], tc[7] & hi};
    end
    wire [7:0] frow;
    font8x16 u_font (.clk(clk_pix), .addr({1'b0, ch[6:0], fy1}), .data(frow));
    assign txt_row = on[2];
    assign txt_pix = frow[3'd7 - fx2];
    assign hi_pix  = hh[1];
endmodule
