// SPDX-License-Identifier: BSD-3-Clause
// audio_jack.v   (audio clock domain)
//
// Drives the ULX3S 3.5 mm jack: a 4-bit resistor DAC per channel (audio_l[3:0], audio_r[3:0]; bit 3 = largest weight).
// A 4-bit DAC alone is far too coarse, so each channel gets a 2nd-order error-feedback sigma-delta modulator that switches the
// 4-bit code at clk/TICK_DIV (OSR = 128 at 44.1 kHz on the 22.58 MHz clock); the headphone's own inductance and the ear average it.
//
//   sample (16 MSBs of the left-justified 32-bit I2S word) -> volume (3 dB steps, vol 0..23) -> + DC ramp -> modulator -> 4-bit code
//
//   * volume: gain = 2^-(vol>>1) * (vol odd ? 181/256 : 1).  vol 0 = full scale (0..3.3 V swing, LOUD), 23 = -69 dB.
//   * DC ramp: the jack is unipolar (0..3.3 V), silence is 1.65 V.  When nothing plays the outputs sit at 0 V (no DC through the
//     headphones); when `active` rises the DC level ramps up to mid-scale over about 2^15*RAMP_TICKS ticks, and the audio is held
//     at zero until the ramp is complete (so playback starts silently, without a click).  `active` falling ramps it back down.
//   * tone_en: replaces the audio by a 1 kHz sine (half scale before the volume), for checking the jack without any file.
//   * zero-order hold between samples (images at multiples of Fs are ultrasonic for CD-rate material).
//   * JACK_BITS = 1 (Edge Artix-7 board: one RC-filtered pin per channel): a 1-bit 2nd-order CIFB modulator (MOD2, NTF (1-z^-1)^2)
//     replaces the 4-bit error-feedback one; the output bit is dac_l[0] / dac_r[0] (bits 3:1 are 0). Audio is scaled by 15/16 so
//     the loop never sees more than 0.94 FS; the DC ramp still runs from -FS (pin held low = 0 V) to mid-supply.
//     Bit-exact model: edge_a7/sdm1_model.py (about 100 dB in-band SNR for a 1 kHz tone at 12.3 MHz ticks).
module audio_jack #(
    parameter integer FAMILY     = 44,
    parameter integer JACK_BITS  = 4,      // 4 = ULX3S resistor ladder, 1 = single filtered pin per channel
    parameter integer TICK_DIV   = 4,      // modulator update every TICK_DIV clocks (must be >= 4: the step is pipelined over 4 clocks)
    parameter integer RAMP_TICKS = 8
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        sample_req,
    input  wire [31:0] left,
    input  wire [31:0] right,
    input  wire [4:0]  vol,
    input  wire        tone_en,
    input  wire        active,
    output reg  [3:0]  dac_l,
    output reg  [3:0]  dac_r
);
    localparam [31:0] KSTEP = 32'd89478485;

    (* ASYNC_REG = "TRUE" *) reg [1:0] tone_s, act_s;
    (* ASYNC_REG = "TRUE" *) reg [4:0] vol_a, vol_b;
    // vol is a 5-bit bus from the main domain: its bits may be caught on different clocks while it changes, so a value is used only
    // when two successive synchronised samples agree (then it is the settled value; vol changes rarely). CDC review.
    reg [4:0] vol_c, vol_q = 5'd0;
    always @(posedge clk) begin
        tone_s <= {tone_s[0], tone_en};
        act_s  <= {act_s[0], active};
        vol_a  <= vol;  vol_b <= vol_a;  vol_c <= vol_b;
        if (vol_b == vol_c) vol_q <= vol_c;
    end
    wire tone = tone_s[1];
    wire act  = act_s[1] | tone_s[1];

    // ---------------- 1 kHz tone ----------------
    reg [31:0] phase;
    reg [14:0] sinq;
    wire [7:0] qi = phase[29:22];
    wire [7:0] qx = phase[30] ? ~qi : qi;
    always @* begin
        case (qx)
            8'd0: sinq = 15'd50;
            8'd1: sinq = 15'd151;
            8'd2: sinq = 15'd251;
            8'd3: sinq = 15'd352;
            8'd4: sinq = 15'd452;
            8'd5: sinq = 15'd553;
            8'd6: sinq = 15'd653;
            8'd7: sinq = 15'd754;
            8'd8: sinq = 15'd854;
            8'd9: sinq = 15'd955;
            8'd10: sinq = 15'd1055;
            8'd11: sinq = 15'd1155;
            8'd12: sinq = 15'd1255;
            8'd13: sinq = 15'd1356;
            8'd14: sinq = 15'd1456;
            8'd15: sinq = 15'd1556;
            8'd16: sinq = 15'd1656;
            8'd17: sinq = 15'd1756;
            8'd18: sinq = 15'd1856;
            8'd19: sinq = 15'd1956;
            8'd20: sinq = 15'd2055;
            8'd21: sinq = 15'd2155;
            8'd22: sinq = 15'd2255;
            8'd23: sinq = 15'd2354;
            8'd24: sinq = 15'd2454;
            8'd25: sinq = 15'd2553;
            8'd26: sinq = 15'd2652;
            8'd27: sinq = 15'd2752;
            8'd28: sinq = 15'd2851;
            8'd29: sinq = 15'd2949;
            8'd30: sinq = 15'd3048;
            8'd31: sinq = 15'd3147;
            8'd32: sinq = 15'd3246;
            8'd33: sinq = 15'd3344;
            8'd34: sinq = 15'd3442;
            8'd35: sinq = 15'd3541;
            8'd36: sinq = 15'd3639;
            8'd37: sinq = 15'd3737;
            8'd38: sinq = 15'd3835;
            8'd39: sinq = 15'd3932;
            8'd40: sinq = 15'd4030;
            8'd41: sinq = 15'd4127;
            8'd42: sinq = 15'd4224;
            8'd43: sinq = 15'd4321;
            8'd44: sinq = 15'd4418;
            8'd45: sinq = 15'd4515;
            8'd46: sinq = 15'd4612;
            8'd47: sinq = 15'd4708;
            8'd48: sinq = 15'd4804;
            8'd49: sinq = 15'd4900;
            8'd50: sinq = 15'd4996;
            8'd51: sinq = 15'd5092;
            8'd52: sinq = 15'd5187;
            8'd53: sinq = 15'd5282;
            8'd54: sinq = 15'd5377;
            8'd55: sinq = 15'd5472;
            8'd56: sinq = 15'd5567;
            8'd57: sinq = 15'd5661;
            8'd58: sinq = 15'd5756;
            8'd59: sinq = 15'd5850;
            8'd60: sinq = 15'd5943;
            8'd61: sinq = 15'd6037;
            8'd62: sinq = 15'd6130;
            8'd63: sinq = 15'd6223;
            8'd64: sinq = 15'd6316;
            8'd65: sinq = 15'd6409;
            8'd66: sinq = 15'd6501;
            8'd67: sinq = 15'd6593;
            8'd68: sinq = 15'd6685;
            8'd69: sinq = 15'd6777;
            8'd70: sinq = 15'd6868;
            8'd71: sinq = 15'd6960;
            8'd72: sinq = 15'd7050;
            8'd73: sinq = 15'd7141;
            8'd74: sinq = 15'd7231;
            8'd75: sinq = 15'd7321;
            8'd76: sinq = 15'd7411;
            8'd77: sinq = 15'd7501;
            8'd78: sinq = 15'd7590;
            8'd79: sinq = 15'd7679;
            8'd80: sinq = 15'd7768;
            8'd81: sinq = 15'd7856;
            8'd82: sinq = 15'd7944;
            8'd83: sinq = 15'd8032;
            8'd84: sinq = 15'd8119;
            8'd85: sinq = 15'd8207;
            8'd86: sinq = 15'd8293;
            8'd87: sinq = 15'd8380;
            8'd88: sinq = 15'd8466;
            8'd89: sinq = 15'd8552;
            8'd90: sinq = 15'd8638;
            8'd91: sinq = 15'd8723;
            8'd92: sinq = 15'd8808;
            8'd93: sinq = 15'd8892;
            8'd94: sinq = 15'd8977;
            8'd95: sinq = 15'd9061;
            8'd96: sinq = 15'd9144;
            8'd97: sinq = 15'd9227;
            8'd98: sinq = 15'd9310;
            8'd99: sinq = 15'd9393;
            8'd100: sinq = 15'd9475;
            8'd101: sinq = 15'd9557;
            8'd102: sinq = 15'd9638;
            8'd103: sinq = 15'd9720;
            8'd104: sinq = 15'd9800;
            8'd105: sinq = 15'd9881;
            8'd106: sinq = 15'd9961;
            8'd107: sinq = 15'd10040;
            8'd108: sinq = 15'd10120;
            8'd109: sinq = 15'd10198;
            8'd110: sinq = 15'd10277;
            8'd111: sinq = 15'd10355;
            8'd112: sinq = 15'd10433;
            8'd113: sinq = 15'd10510;
            8'd114: sinq = 15'd10587;
            8'd115: sinq = 15'd10663;
            8'd116: sinq = 15'd10740;
            8'd117: sinq = 15'd10815;
            8'd118: sinq = 15'd10891;
            8'd119: sinq = 15'd10966;
            8'd120: sinq = 15'd11040;
            8'd121: sinq = 15'd11114;
            8'd122: sinq = 15'd11188;
            8'd123: sinq = 15'd11261;
            8'd124: sinq = 15'd11334;
            8'd125: sinq = 15'd11406;
            8'd126: sinq = 15'd11478;
            8'd127: sinq = 15'd11550;
            8'd128: sinq = 15'd11621;
            8'd129: sinq = 15'd11691;
            8'd130: sinq = 15'd11762;
            8'd131: sinq = 15'd11831;
            8'd132: sinq = 15'd11901;
            8'd133: sinq = 15'd11970;
            8'd134: sinq = 15'd12038;
            8'd135: sinq = 15'd12106;
            8'd136: sinq = 15'd12173;
            8'd137: sinq = 15'd12240;
            8'd138: sinq = 15'd12307;
            8'd139: sinq = 15'd12373;
            8'd140: sinq = 15'd12439;
            8'd141: sinq = 15'd12504;
            8'd142: sinq = 15'd12569;
            8'd143: sinq = 15'd12633;
            8'd144: sinq = 15'd12697;
            8'd145: sinq = 15'd12760;
            8'd146: sinq = 15'd12823;
            8'd147: sinq = 15'd12885;
            8'd148: sinq = 15'd12947;
            8'd149: sinq = 15'd13008;
            8'd150: sinq = 15'd13069;
            8'd151: sinq = 15'd13130;
            8'd152: sinq = 15'd13190;
            8'd153: sinq = 15'd13249;
            8'd154: sinq = 15'd13308;
            8'd155: sinq = 15'd13366;
            8'd156: sinq = 15'd13424;
            8'd157: sinq = 15'd13482;
            8'd158: sinq = 15'd13538;
            8'd159: sinq = 15'd13595;
            8'd160: sinq = 15'd13651;
            8'd161: sinq = 15'd13706;
            8'd162: sinq = 15'd13761;
            8'd163: sinq = 15'd13815;
            8'd164: sinq = 15'd13869;
            8'd165: sinq = 15'd13922;
            8'd166: sinq = 15'd13975;
            8'd167: sinq = 15'd14027;
            8'd168: sinq = 15'd14079;
            8'd169: sinq = 15'd14130;
            8'd170: sinq = 15'd14181;
            8'd171: sinq = 15'd14231;
            8'd172: sinq = 15'd14280;
            8'd173: sinq = 15'd14329;
            8'd174: sinq = 15'd14378;
            8'd175: sinq = 15'd14426;
            8'd176: sinq = 15'd14473;
            8'd177: sinq = 15'd14520;
            8'd178: sinq = 15'd14566;
            8'd179: sinq = 15'd14612;
            8'd180: sinq = 15'd14657;
            8'd181: sinq = 15'd14702;
            8'd182: sinq = 15'd14746;
            8'd183: sinq = 15'd14789;
            8'd184: sinq = 15'd14832;
            8'd185: sinq = 15'd14875;
            8'd186: sinq = 15'd14917;
            8'd187: sinq = 15'd14958;
            8'd188: sinq = 15'd14999;
            8'd189: sinq = 15'd15039;
            8'd190: sinq = 15'd15078;
            8'd191: sinq = 15'd15118;
            8'd192: sinq = 15'd15156;
            8'd193: sinq = 15'd15194;
            8'd194: sinq = 15'd15231;
            8'd195: sinq = 15'd15268;
            8'd196: sinq = 15'd15304;
            8'd197: sinq = 15'd15340;
            8'd198: sinq = 15'd15375;
            8'd199: sinq = 15'd15409;
            8'd200: sinq = 15'd15443;
            8'd201: sinq = 15'd15476;
            8'd202: sinq = 15'd15509;
            8'd203: sinq = 15'd15541;
            8'd204: sinq = 15'd15573;
            8'd205: sinq = 15'd15604;
            8'd206: sinq = 15'd15634;
            8'd207: sinq = 15'd15664;
            8'd208: sinq = 15'd15693;
            8'd209: sinq = 15'd15722;
            8'd210: sinq = 15'd15750;
            8'd211: sinq = 15'd15777;
            8'd212: sinq = 15'd15804;
            8'd213: sinq = 15'd15830;
            8'd214: sinq = 15'd15856;
            8'd215: sinq = 15'd15881;
            8'd216: sinq = 15'd15905;
            8'd217: sinq = 15'd15929;
            8'd218: sinq = 15'd15952;
            8'd219: sinq = 15'd15975;
            8'd220: sinq = 15'd15997;
            8'd221: sinq = 15'd16018;
            8'd222: sinq = 15'd16039;
            8'd223: sinq = 15'd16059;
            8'd224: sinq = 15'd16079;
            8'd225: sinq = 15'd16098;
            8'd226: sinq = 15'd16116;
            8'd227: sinq = 15'd16134;
            8'd228: sinq = 15'd16151;
            8'd229: sinq = 15'd16168;
            8'd230: sinq = 15'd16184;
            8'd231: sinq = 15'd16199;
            8'd232: sinq = 15'd16214;
            8'd233: sinq = 15'd16228;
            8'd234: sinq = 15'd16242;
            8'd235: sinq = 15'd16255;
            8'd236: sinq = 15'd16267;
            8'd237: sinq = 15'd16279;
            8'd238: sinq = 15'd16290;
            8'd239: sinq = 15'd16300;
            8'd240: sinq = 15'd16310;
            8'd241: sinq = 15'd16319;
            8'd242: sinq = 15'd16328;
            8'd243: sinq = 15'd16336;
            8'd244: sinq = 15'd16343;
            8'd245: sinq = 15'd16350;
            8'd246: sinq = 15'd16356;
            8'd247: sinq = 15'd16362;
            8'd248: sinq = 15'd16367;
            8'd249: sinq = 15'd16371;
            8'd250: sinq = 15'd16375;
            8'd251: sinq = 15'd16378;
            8'd252: sinq = 15'd16380;
            8'd253: sinq = 15'd16382;
            8'd254: sinq = 15'd16383;
            8'd255: sinq = 15'd16384;
            default: sinq = 15'd0;
        endcase
    end
    wire signed [15:0] sine = phase[31] ? -$signed({1'b0, sinq}) : $signed({1'b0, sinq});

    // ---------------- sample capture, gain (multiply and shift in separate clocks: timing at 49 MHz) ----------------
    reg signed [15:0] sl_q, sr_q;
    reg               gv, gv2;
    reg signed [15:0] x_l, x_r;
    reg signed [24:0] pl_q, pr_q;
    wire [3:0] att = vol_q[4:1];
    wire [8:0] g   = vol_q[0] ? 9'd181 : 9'd256;
    reg  [16:0] ramp;
    wire        audible = (ramp == 17'd32768);

    always @(posedge clk) begin
        if (!rst_n) begin
            phase <= 32'd0; gv <= 1'b0; gv2 <= 1'b0; x_l <= 16'sd0; x_r <= 16'sd0; sl_q <= 16'sd0; sr_q <= 16'sd0; pl_q <= 25'sd0; pr_q <= 25'sd0;
        end else begin
            gv <= 1'b0; gv2 <= gv;
            if (sample_req) begin
                if (tone) begin sl_q <= sine; sr_q <= sine; phase <= phase + KSTEP; end
                else      begin sl_q <= audible ? left[31:16] : 16'sd0; sr_q <= audible ? right[31:16] : 16'sd0; end
                gv <= 1'b1;
            end
            if (gv) begin
                pl_q <= $signed(sl_q) * $signed({1'b0, g});
                pr_q <= $signed(sr_q) * $signed({1'b0, g});
            end
            if (gv2) begin
                x_l <= pl_q >>> (8 + att);
                x_r <= pr_q >>> (8 + att);
            end
        end
    end

    // ---------------- modulator: one step per tick, spread over 4 clocks (phase 0..3) ----------------
    reg [7:0] tdiv;
    wire tick = (tdiv == TICK_DIV - 1);
    reg [7:0] rdiv;

    reg signed [19:0] e1l, e2l, e1r, e2r;
    reg signed [20:0] xin_l, xin_r, w_l, w_r;
    reg        [3:0]  c_l, c_r;
    wire signed [20:0] u_l = w_l + 21'sd32768;
    wire signed [20:0] u_r = w_r + 21'sd32768;
    wire [3:0] cn_l = u_l[20] ? 4'd0 : (u_l[19:16] != 4'd0) ? 4'd15 : u_l[15:12];
    wire [3:0] cn_r = u_r[20] ? 4'd0 : (u_r[19:16] != 4'd0) ? 4'd15 : u_r[15:12];
    wire signed [20:0] y_l = $signed({5'd0, c_l, 12'd0}) - 21'sd30720;
    wire signed [20:0] y_r = $signed({5'd0, c_r, 12'd0}) - 21'sd30720;
    wire signed [20:0] en_l = y_l - w_l;
    wire signed [20:0] en_r = y_r - w_r;
    function signed [19:0] clampe; input signed [20:0] v;
        begin clampe = (v > 21'sd16384) ? 20'sd16384 : (v < -21'sd16384) ? -20'sd16384 : v[19:0]; end
    endfunction

    // 1-bit path (JACK_BITS == 1): integrators saturate at 22 bits (the model shows |i1| < 2^18 in normal use, i2 may touch the
    // limit only while the DC ramp sits within a few LSB of -FS, where saturation keeps the density right).
    localparam signed [21:0] SAT_P = 22'sd2097151;
    localparam signed [21:0] SAT_N = -22'sd2097152;
    reg signed [21:0] i1l, i2l, i1r, i2r;
    reg               bl, br;
    wire signed [21:0] vl  = bl ? 22'sd32768 : -22'sd32768;
    wire signed [21:0] vr  = br ? 22'sd32768 : -22'sd32768;
    wire signed [23:0] i1l_n = $signed({{2{i1l[21]}}, i1l}) + $signed({{3{xin_l[20]}}, xin_l}) - $signed({{2{vl[21]}}, vl});
    wire signed [23:0] i1r_n = $signed({{2{i1r[21]}}, i1r}) + $signed({{3{xin_r[20]}}, xin_r}) - $signed({{2{vr[21]}}, vr});
    wire signed [23:0] i2l_n = $signed({{2{i2l[21]}}, i2l}) + $signed({{2{i1l[21]}}, i1l}) - $signed({vl[21], vl, 1'b0});
    wire signed [23:0] i2r_n = $signed({{2{i2r[21]}}, i2r}) + $signed({{2{i1r[21]}}, i1r}) - $signed({vr[21], vr, 1'b0});
    function signed [21:0] sat22; input signed [23:0] v;
        begin sat22 = (v > $signed({{2{SAT_P[21]}}, SAT_P})) ? SAT_P : (v < $signed({{2{SAT_N[21]}}, SAT_N})) ? SAT_N : v[21:0]; end
    endfunction
    wire signed [20:0] xs_l = $signed({{5{x_l[15]}}, x_l}) - $signed({{9{x_l[15]}}, x_l[15:4]});   // x * 15/16
    wire signed [20:0] xs_r = $signed({{5{x_r[15]}}, x_r}) - $signed({{9{x_r[15]}}, x_r[15:4]});

    always @(posedge clk) begin
        if (!rst_n) begin
            tdiv <= 8'd0; rdiv <= 8'd0; ramp <= 17'd0;
            e1l <= 20'sd0; e2l <= 20'sd0; e1r <= 20'sd0; e2r <= 20'sd0; dac_l <= 4'd0; dac_r <= 4'd0;
            xin_l <= 21'sd0; xin_r <= 21'sd0; w_l <= 21'sd0; w_r <= 21'sd0; c_l <= 4'd0; c_r <= 4'd0;
            i1l <= 22'sd0; i2l <= 22'sd0; i1r <= 22'sd0; i2r <= 22'sd0; bl <= 1'b0; br <= 1'b0;
        end else begin
            tdiv <= tick ? 8'd0 : tdiv + 8'd1;
            if (tdiv == 8'd0) begin
                if (JACK_BITS == 1) begin
                    xin_l <= xs_l + $signed({4'd0, ramp}) - 21'sd32768;
                    xin_r <= xs_r + $signed({4'd0, ramp}) - 21'sd32768;
                end else begin
                    xin_l <= $signed({{5{x_l[15]}}, x_l}) + $signed({4'd0, ramp}) - 21'sd32768;
                    xin_r <= $signed({{5{x_r[15]}}, x_r}) + $signed({4'd0, ramp}) - 21'sd32768;
                end
            end
            if (tdiv == 8'd1) begin
                if (JACK_BITS == 1) begin
                    i1l <= sat22(i1l_n); i1r <= sat22(i1r_n);
                end else begin
                    w_l <= xin_l - {e1l, 1'b0} + {e2l[19], e2l};
                    w_r <= xin_r - {e1r, 1'b0} + {e2r[19], e2r};
                end
            end
            if (tdiv == 8'd2) begin
                if (JACK_BITS == 1) begin
                    i2l <= sat22(i2l_n); i2r <= sat22(i2r_n);
                end else begin
                    c_l <= cn_l; c_r <= cn_r;
                end
            end
            if (tick) begin
                if (JACK_BITS == 1) begin
                    bl <= !i2l[21]; br <= !i2r[21];
                    dac_l <= {3'd0, !i2l[21]}; dac_r <= {3'd0, !i2r[21]};
                end else begin
                    e2l <= e1l; e1l <= clampe(en_l); e2r <= e1r; e1r <= clampe(en_r);
                    dac_l <= c_l; dac_r <= c_r;
                end
                rdiv <= (rdiv == RAMP_TICKS - 1) ? 8'd0 : rdiv + 8'd1;
                if (rdiv == RAMP_TICKS - 1) begin
                    if (act && ramp != 17'd32768) ramp <= ramp + 17'd1;
                    else if (!act && ramp != 17'd0) ramp <= ramp - 17'd1;
                end
            end
        end
    end
endmodule
