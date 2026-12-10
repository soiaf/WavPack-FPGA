// SPDX-License-Identifier: BSD-3-Clause
// hdmi_dec.v -- HDMI audio rate halving for screens that do not take the stream's rate (Tang standalone player). BSD,
// like common/. In the audio clock domain, between i2s_rx and hdmi_tx; the DAC is not affected.
//   hdmi_dec: measures the stream's rate (audio clocks per frame: 1024 / 512 / 256 = x1 / x2 / x4 of the family's base, 1536 =
//             32 kHz in the 48 kHz family), and with the screen's rates (mask from the firmware, out of the EDID: bit c-1 for
//             hdmi_tx's rate code c = 1 32, 2 44.1, 3 48, 4 88.2, 5 96, 6 176.4, 7 192 kHz; the default 0x7F passes everything)
//             chooses the divider: none if the screen takes the rate, else / 2 (88.2 -> 44.1, 96 -> 48, 176.4 -> 88.2,
//             192 -> 96), else / 4 (176.4 -> 44.1, 192 -> 48), else none (the screen mutes it).
//   hb_dec2:  one 2:1 stage: a 127-tap half-band low-pass (Kaiser, beta 10; -0.1 dB at 0.233 fs in, -86 dB from 0.28 fs in; 18-bit
//             coefficients, the even taps zero but the centre's 0.5), the two channels in parallel, 3 clocks per coefficient pair
//             (about 100 clocks an output, at least 256 between inputs). Its first 64 outputs after a start are silence.
// hdmi_tx measures the rate it gets, so N, CTS and the channel status follow the divided rate by themselves.

module hb_dec2 (
    input  wire        clk,
    input  wire        en,               // 0: bypass (and the next start begins afresh)
    input  wire [47:0] in_lr,            // {left, right}, 24-bit each
    input  wire        in_stb,
    output reg  [47:0] out_lr = 48'd0,
    output reg         out_stb = 1'b0
);
    function signed [17:0] hb_coef(input [4:0] k);
        case (k)
            5'd0: hb_coef = 18'sd41672;
            5'd1: hb_coef = -18'sd13758;
            5'd2: hb_coef = 18'sd8098;
            5'd3: hb_coef = -18'sd5620;
            5'd4: hb_coef = 18'sd4206;
            5'd5: hb_coef = -18'sd3279;
            5'd6: hb_coef = 18'sd2617;
            5'd7: hb_coef = -18'sd2118;
            5'd8: hb_coef = 18'sd1727;
            5'd9: hb_coef = -18'sd1413;
            5'd10: hb_coef = 18'sd1156;
            5'd11: hb_coef = -18'sd944;
            5'd12: hb_coef = 18'sd767;
            5'd13: hb_coef = -18'sd620;
            5'd14: hb_coef = 18'sd498;
            5'd15: hb_coef = -18'sd396;
            5'd16: hb_coef = 18'sd312;
            5'd17: hb_coef = -18'sd243;
            5'd18: hb_coef = 18'sd187;
            5'd19: hb_coef = -18'sd142;
            5'd20: hb_coef = 18'sd106;
            5'd21: hb_coef = -18'sd77;
            5'd22: hb_coef = 18'sd55;
            5'd23: hb_coef = -18'sd39;
            5'd24: hb_coef = 18'sd26;
            5'd25: hb_coef = -18'sd17;
            5'd26: hb_coef = 18'sd11;
            5'd27: hb_coef = -18'sd7;
            5'd28: hb_coef = 18'sd4;
            5'd29: hb_coef = -18'sd2;
            5'd30: hb_coef = 18'sd1;
            5'd31: hb_coef = 18'sd0;
        endcase
    endfunction
    reg  [47:0] mem [0:127];
    reg  [6:0]  wp = 7'd0;                // the next write address
    reg  [6:0]  ra = 7'd0;
    reg  [47:0] rd = 48'd0;
    always @(posedge clk) begin rd <= mem[ra]; if (en && in_stb) mem[wp] <= in_lr; end
    reg         ph = 1'b0;                // every second input gives an output
    reg  [6:0]  newest = 7'd0;
    reg  [3:0]  st = 4'd0;                // 0 idle; 1..3 a pair; 4..6 the centre; 7 output
    reg  [4:0]  k = 5'd0;
    reg  [47:0] d1 = 48'd0;
    reg  signed [47:0] accl = 48'sd0, accr = 48'sd0;
    reg  [6:0]  warm = 7'd0;              // outputs since the start (silence until 64)
    wire signed [24:0] sl = $signed({d1[47], d1[47:24]}) + $signed({rd[47], rd[47:24]});
    wire signed [24:0] sr = $signed({d1[23], d1[23:0]}) + $signed({rd[23], rd[23:0]});
    wire signed [17:0] c = hb_coef(k);
    function [23:0] sat(input signed [47:0] a);
        reg signed [47:0] r; begin
            r = (a + 48'sd65536) >>> 17;
            sat = (r > 48'sd8388607) ? 24'h7FFFFF : (r < -48'sd8388608) ? 24'h800000 : r[23:0];
        end
    endfunction
    always @(posedge clk) begin
        out_stb <= 1'b0;
        if (!en) begin
            ph <= 1'b0; st <= 4'd0; warm <= 7'd0;
            if (in_stb) begin out_lr <= in_lr; out_stb <= 1'b1; end
        end else begin
            if (in_stb) begin
                wp <= wp + 7'd1; ph <= ~ph;
                if (ph) begin newest <= wp; st <= 4'd1; k <= 5'd0; accl <= 48'sd0; accr <= 48'sd0; end
            end
            case (st)
            4'd1: begin ra <= newest - 7'd62 + {1'b0, k, 1'b0}; st <= 4'd2; end            // x[62 - 2k]
            4'd2: begin ra <= newest - 7'd64 - {1'b0, k, 1'b0}; st <= 4'd3; end            // x[64 + 2k] (its data next clock)
            4'd3: begin d1 <= rd; st <= 4'd8; end
            4'd8: begin                                                                    // rd = x[64 + 2k]
                accl <= accl + sl * c; accr <= accr + sr * c;
                if (k == 5'd31) st <= 4'd4; else begin k <= k + 5'd1; st <= 4'd1; end
            end
            4'd4: begin ra <= newest - 7'd63; st <= 4'd5; end                              // the centre x[63], times 0.5
            4'd5: st <= 4'd6;
            4'd6: begin
                accl <= accl + ($signed({{24{rd[47]}}, rd[47:24]}) <<< 16);
                accr <= accr + ($signed({{24{rd[23]}}, rd[23:0]}) <<< 16);
                st <= 4'd7;
            end
            4'd7: begin
                out_lr <= (warm[6]) ? {sat(accl), sat(accr)} : 48'd0; out_stb <= 1'b1;
                if (!warm[6]) warm <= warm + 7'd1;
                st <= 4'd0;
            end
            default: ;
            endcase
        end
    end
endmodule

module hdmi_dec (
    input  wire        clk,              // the audio clock
    input  wire        fam,              // (quasi-static) the 48 kHz family
    input  wire [6:0]  mask,             // (quasi-static) the screen's rates, bit c-1 for rate code c
    input  wire [47:0] in_lr,            // from i2s_rx
    input  wire        in_tgl,
    output wire [47:0] out_lr,           // to hdmi_tx
    output reg         out_tgl = 1'b0,
    output reg  [1:0]  div = 2'd0        // 0 none, 1 / 2, 2 / 4
);
    reg        tg_d = 1'b0;
    always @(posedge clk) tg_d <= in_tgl;
    wire       stb = in_tgl ^ tg_d;      // (lr is already steady: it changed with the toggle)
    // the rate: audio clocks per frame, taken when 16 frames in a row agree
    reg  [11:0] pc = 12'd0, p_last = 12'd0;
    reg  [3:0]  same = 4'd0;
    reg  [2:0]  code = 3'd0;
    function [2:0] cls(input [11:0] p, input f);
        cls = (p > 12'd1300) ? (f ? 3'd1 : 3'd0) : (p > 12'd768) ? (f ? 3'd3 : 3'd2) : (p > 12'd384) ? (f ? 3'd5 : 3'd4) :
              (p > 12'd192) ? (f ? 3'd7 : 3'd6) : 3'd0;
    endfunction
    wire [2:0] c_now = cls(p_last, fam);
    function inm(input [6:0] m, input [2:0] c); inm = (c != 3'd0) && m[c - 3'd1]; endfunction
    wire [1:0] d_want = (c_now == 3'd0 || inm(mask, c_now)) ? 2'd0 : (c_now >= 3'd4 && inm(mask, c_now - 3'd2)) ? 2'd1 :
                        (c_now >= 3'd6 && inm(mask, c_now - 3'd4)) ? 2'd2 : 2'd0;
    always @(posedge clk) begin
        if (pc != 12'hFFF) pc <= pc + 12'd1;
        if (stb) begin
            pc <= 12'd1; p_last <= pc;
            if (cls(pc, fam) == c_now) begin if (same != 4'hF) same <= same + 4'd1; end else same <= 4'd0;
            if (same == 4'hF) div <= d_want;
        end
    end
    wire [47:0] l1, l2;
    wire        s1, s2;
    hb_dec2 u1 (.clk(clk), .en(div != 2'd0), .in_lr(in_lr), .in_stb(stb), .out_lr(l1), .out_stb(s1));
    hb_dec2 u2 (.clk(clk), .en(div == 2'd2), .in_lr(l1),    .in_stb(s1),  .out_lr(l2), .out_stb(s2));
    assign out_lr = l2;
    always @(posedge clk) if (s2) out_tgl <= ~out_tgl;
endmodule
