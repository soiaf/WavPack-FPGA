// SPDX-License-Identifier: BSD-3-Clause
// ha_screen.v -- HDMI audio test: the status screen, drawn from a template ROM (ha_template.vh, make_template.py) and a few
// values. BSD, like common/. A code < 0x80 is that character, a code >= 0x80 a field (see fch). Text pixels 3 clocks after x / y.
module ha_screen (
    input  wire        clk_pix,
    input  wire [9:0]  x, y,
    input  wire        fam,              // the rate sent (board clock; quasi-static): family, multiplier
    input  wire [1:0]  mult,
    input  wire [2:0]  m_rate,           // hdmi_tx's measurements (pixel clock)
    input  wire [19:0] m_cts,
    input  wire [15:0] m_ovf,
    input  wire [15:0] diag,             // lock drops (board clock, quasi-static): {audio 44.1, audio 48, video, 4'd0} 4 bits each
    input  wire [7:0]  n_rate,           // rate changes hdmi_tx saw (pixel clock)
    input  wire        dac_on,           // the Pmod outputs are driven (board clock)
    output wire        txt_row,
    output wire        txt_pix
);
`include "ha_template.vh"
    (* ASYNC_REG = "TRUE" *) reg [2:0] s1 = 3'd0, s2 = 3'd0;
    (* ASYNC_REG = "TRUE" *) reg [16:0] g1 = 17'd0, g2 = 17'd0;
    always @(posedge clk_pix) begin s1 <= {fam, mult}; s2 <= s1; g1 <= {dac_on, diag}; g2 <= g1; end
    wire [2:0] sent = s2[2] ? ((s2[1:0] == 2'd2) ? 3'd7 : (s2[1:0] == 2'd1) ? 3'd5 : 3'd3)
                            : ((s2[1:0] == 2'd2) ? 3'd6 : (s2[1:0] == 2'd1) ? 3'd4 : 3'd2);
    // the values shown, taken once a frame; CTS to decimal (double dabble, one bit a clock)
    reg [2:0]  rate_q = 3'd0;
    reg [15:0] ovf_q = 16'd0;
    reg [7:0]  nr_q = 8'd0;
    reg [19:0] bin = 20'd0;
    reg [19:0] bcd = 20'd0, bcd_q = 20'd0;   // 5 digits
    reg [4:0]  nb = 5'd0;
    function [19:0] dab(input [19:0] v);
        integer k; begin dab = v; for (k = 0; k < 5; k = k + 1) if (dab[4 * k +: 4] >= 4'd5) dab[4 * k +: 4] = dab[4 * k +: 4] + 4'd3; end
    endfunction
    wire [19:0] bd = dab(bcd);
    always @(posedge clk_pix) begin
        if (x == 10'd0 && y == 10'd480) begin nr_q <= n_rate; rate_q <= m_rate; ovf_q <= m_ovf; bin <= m_cts; bcd <= 20'd0; nb <= 5'd20; end
        else if (nb != 5'd0) begin
            bcd <= {bd[18:0], bin[19]}; bin <= {bin[18:0], 1'b0}; nb <= nb - 5'd1;
            if (nb == 5'd1) bcd_q <= {bd[18:0], bin[19]};
        end
    end
    function [7:0] rtxt(input [2:0] r, input [2:0] i);
        reg [63:0] s; begin
            case (r) 3'd1: s = "32 kHz  "; 3'd2: s = "44.1 kHz"; 3'd3: s = "48 kHz  "; 3'd4: s = "88.2 kHz"; 3'd5: s = "96 kHz  ";
                     3'd6: s = "176.4kHz"; 3'd7: s = "192 kHz "; default: s = "none    "; endcase
            rtxt = s[63 - 8 * i -: 8];
        end
    endfunction
    function [7:0] ntxt(input [2:0] r, input [2:0] i);
        reg [39:0] s; begin
            case (r) 3'd1: s = " 4096"; 3'd2: s = " 6272"; 3'd3: s = " 6144"; 3'd4: s = "12544"; 3'd5: s = "12288";
                     3'd6: s = "25088"; 3'd7: s = "24576"; default: s = "    -"; endcase
            ntxt = s[39 - 8 * i -: 8];
        end
    endfunction
    function [7:0] mtxt(input [1:0] m, input [3:0] i);
        reg [111:0] s; begin
            case (m) 2'd0: s = "HDMI + audio  "; 2'd1: s = "HDMI, no audio"; default: s = "DVI           "; endcase
            mtxt = s[111 - 8 * i -: 8];
        end
    endfunction
    function [7:0] hexc(input [3:0] v); hexc = (v < 4'd10) ? 8'h30 + {4'd0, v} : 8'h37 + {4'd0, v}; endfunction
    reg [7:0] fch;
    reg [5:0] f;
    always @(*) begin
        fch = 8'h3F;
        if (f < 6'd8) fch = rtxt(sent, f[2:0]);
        else if (f < 6'd16) fch = rtxt(rate_q, f[2:0]);
        else if (f < 6'd21) fch = ntxt(rate_q, f - 6'd16);
        else if (f < 6'd26) fch = 8'h30 + {4'd0, bcd_q[4 * (25 - f) +: 4]};
        else if (f < 6'd30) fch = hexc(ovf_q[4 * (29 - f) +: 4]);
        else if (f < 6'd33) fch = hexc(g2[4 * (33 - f) +: 4]);          // 30 audio 44.1, 31 audio 48, 32 video
        else if (f < 6'd35) fch = hexc(nr_q[4 * (34 - f) +: 4]);        // rate changes
        else if (f >= 6'd38 && f < 6'd52) fch = mtxt(g2[1:0], f - 6'd38);
        else if (f < 6'd38) fch = g2[16] ? ((f == 6'd35) ? "o" : (f == 6'd36) ? "n" : " ") : ((f == 6'd35) ? "o" : "f");
    end
    wire        row_on = (y < 10'd256) && (x < 10'd640);
    reg  [7:0]  tc = 8'h20, ch = 8'h20;
    reg  [3:0]  fy0 = 4'd0, fy1 = 4'd0;
    reg  [2:0]  fx0 = 3'd0, fx1 = 3'd0, fx2 = 3'd0;
    reg  [2:0]  on = 3'd0;
    always @(*) f = tc[5:0];
    always @(posedge clk_pix) begin
        tc  <= trom[{y[7:4], x[9:3]}];
        fy0 <= y[3:0]; fy1 <= fy0;
        fx0 <= x[2:0]; fx1 <= fx0; fx2 <= fx1;
        on  <= {on[1:0], row_on};
        ch  <= tc[7] ? fch : tc;
    end
    wire [7:0] frow;
    font8x16 u_font (.clk(clk_pix), .addr({1'b0, ch[6:0], fy1}), .data(frow));
    assign txt_row = on[2];
    assign txt_pix = frow[3'd7 - fx2];
endmodule
