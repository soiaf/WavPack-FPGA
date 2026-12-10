// SPDX-License-Identifier: BSD-3-Clause
// tone_gen.v -- test signals for the Tang Console DAC bring-up (tang_tone_top.v). One instance per audio clock family.
//
// left / right are 32-bit I2S words (24-bit sample in [31:8]), held between sample_req pulses and replaced by the next sample on
// the clock where sample_req is high (i2s_tx_ce.v captures the current value on that same edge).
// MODE (quasi-static, synchronised to clk by the caller):
//   0, 1  1 kHz sine, both channels, -12 dBFS (1 is used on the 48 kHz instance)
//   2     1 kHz sine, 0.5 s on / 0.5 s off
//   3     digital silence (all clocks running): for idle crackle / hiss
//   4     440 Hz in the left channel for 1 s, then in the right channel for 1 s
// Every change of level (on / off, left / right, mode) is a linear fade over 256 samples (5.8 ms at 44.1 kHz), so the signal
// itself never clicks: a click or crackle heard comes from the clocks, the wiring or the DAC.
module tone_gen #(
    parameter integer FS       = 44100,    // sample rate of this instance
    parameter integer HALF_SEC = FS / 2    // samples in 0.5 s (shorter in simulation)
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        sample_req,
    input  wire [2:0]  mode,
    output reg  [31:0] left,
    output reg  [31:0] right
);
    localparam [31:0] STEP_1K  = (64'd1000 * 64'd4294967296 + FS / 2) / FS;    // f x 2^32 / FS
    localparam [31:0] STEP_440 = (64'd440  * 64'd4294967296 + FS / 2) / FS;

    function [22:0] sine_q(input [7:0] i);
        reg [22:0] q;
        begin
        case (i)
            8'd0: q = 23'd6434;
            8'd1: q = 23'd19302;
            8'd2: q = 23'd32169;
            8'd3: q = 23'd45034;
            8'd4: q = 23'd57898;
            8'd5: q = 23'd70760;
            8'd6: q = 23'd83620;
            8'd7: q = 23'd96476;
            8'd8: q = 23'd109328;
            8'd9: q = 23'd122176;
            8'd10: q = 23'd135020;
            8'd11: q = 23'd147859;
            8'd12: q = 23'd160692;
            8'd13: q = 23'd173519;
            8'd14: q = 23'd186339;
            8'd15: q = 23'd199153;
            8'd16: q = 23'd211959;
            8'd17: q = 23'd224757;
            8'd18: q = 23'd237546;
            8'd19: q = 23'd250327;
            8'd20: q = 23'd263098;
            8'd21: q = 23'd275859;
            8'd22: q = 23'd288610;
            8'd23: q = 23'd301350;
            8'd24: q = 23'd314079;
            8'd25: q = 23'd326796;
            8'd26: q = 23'd339500;
            8'd27: q = 23'd352192;
            8'd28: q = 23'd364871;
            8'd29: q = 23'd377535;
            8'd30: q = 23'd390186;
            8'd31: q = 23'd402822;
            8'd32: q = 23'd415442;
            8'd33: q = 23'd428048;
            8'd34: q = 23'd440636;
            8'd35: q = 23'd453209;
            8'd36: q = 23'd465764;
            8'd37: q = 23'd478302;
            8'd38: q = 23'd490822;
            8'd39: q = 23'd503323;
            8'd40: q = 23'd515805;
            8'd41: q = 23'd528268;
            8'd42: q = 23'd540711;
            8'd43: q = 23'd553134;
            8'd44: q = 23'd565535;
            8'd45: q = 23'd577916;
            8'd46: q = 23'd590275;
            8'd47: q = 23'd602611;
            8'd48: q = 23'd614925;
            8'd49: q = 23'd627216;
            8'd50: q = 23'd639483;
            8'd51: q = 23'd651726;
            8'd52: q = 23'd663944;
            8'd53: q = 23'd676138;
            8'd54: q = 23'd688306;
            8'd55: q = 23'd700448;
            8'd56: q = 23'd712564;
            8'd57: q = 23'd724653;
            8'd58: q = 23'd736714;
            8'd59: q = 23'd748748;
            8'd60: q = 23'd760754;
            8'd61: q = 23'd772731;
            8'd62: q = 23'd784679;
            8'd63: q = 23'd796597;
            8'd64: q = 23'd808486;
            8'd65: q = 23'd820344;
            8'd66: q = 23'd832171;
            8'd67: q = 23'd843967;
            8'd68: q = 23'd855731;
            8'd69: q = 23'd867462;
            8'd70: q = 23'd879162;
            8'd71: q = 23'd890828;
            8'd72: q = 23'd902460;
            8'd73: q = 23'd914059;
            8'd74: q = 23'd925623;
            8'd75: q = 23'd937152;
            8'd76: q = 23'd948646;
            8'd77: q = 23'd960104;
            8'd78: q = 23'd971526;
            8'd79: q = 23'd982912;
            8'd80: q = 23'd994260;
            8'd81: q = 23'd1005571;
            8'd82: q = 23'd1016845;
            8'd83: q = 23'd1028079;
            8'd84: q = 23'd1039276;
            8'd85: q = 23'd1050433;
            8'd86: q = 23'd1061550;
            8'd87: q = 23'd1072628;
            8'd88: q = 23'd1083665;
            8'd89: q = 23'd1094662;
            8'd90: q = 23'd1105617;
            8'd91: q = 23'd1116530;
            8'd92: q = 23'd1127402;
            8'd93: q = 23'd1138231;
            8'd94: q = 23'd1149017;
            8'd95: q = 23'd1159760;
            8'd96: q = 23'd1170459;
            8'd97: q = 23'd1181115;
            8'd98: q = 23'd1191725;
            8'd99: q = 23'd1202291;
            8'd100: q = 23'd1212812;
            8'd101: q = 23'd1223287;
            8'd102: q = 23'd1233716;
            8'd103: q = 23'd1244098;
            8'd104: q = 23'd1254434;
            8'd105: q = 23'd1264722;
            8'd106: q = 23'd1274963;
            8'd107: q = 23'd1285156;
            8'd108: q = 23'd1295300;
            8'd109: q = 23'd1305396;
            8'd110: q = 23'd1315442;
            8'd111: q = 23'd1325439;
            8'd112: q = 23'd1335386;
            8'd113: q = 23'd1345283;
            8'd114: q = 23'd1355129;
            8'd115: q = 23'd1364924;
            8'd116: q = 23'd1374668;
            8'd117: q = 23'd1384360;
            8'd118: q = 23'd1394000;
            8'd119: q = 23'd1403587;
            8'd120: q = 23'd1413122;
            8'd121: q = 23'd1422603;
            8'd122: q = 23'd1432031;
            8'd123: q = 23'd1441405;
            8'd124: q = 23'd1450724;
            8'd125: q = 23'd1459989;
            8'd126: q = 23'd1469199;
            8'd127: q = 23'd1478354;
            8'd128: q = 23'd1487453;
            8'd129: q = 23'd1496496;
            8'd130: q = 23'd1505483;
            8'd131: q = 23'd1514413;
            8'd132: q = 23'd1523286;
            8'd133: q = 23'd1532101;
            8'd134: q = 23'd1540859;
            8'd135: q = 23'd1549559;
            8'd136: q = 23'd1558201;
            8'd137: q = 23'd1566784;
            8'd138: q = 23'd1575307;
            8'd139: q = 23'd1583772;
            8'd140: q = 23'd1592177;
            8'd141: q = 23'd1600522;
            8'd142: q = 23'd1608807;
            8'd143: q = 23'd1617031;
            8'd144: q = 23'd1625194;
            8'd145: q = 23'd1633297;
            8'd146: q = 23'd1641337;
            8'd147: q = 23'd1649316;
            8'd148: q = 23'd1657233;
            8'd149: q = 23'd1665087;
            8'd150: q = 23'd1672879;
            8'd151: q = 23'd1680608;
            8'd152: q = 23'd1688273;
            8'd153: q = 23'd1695875;
            8'd154: q = 23'd1703413;
            8'd155: q = 23'd1710887;
            8'd156: q = 23'd1718296;
            8'd157: q = 23'd1725641;
            8'd158: q = 23'd1732921;
            8'd159: q = 23'd1740135;
            8'd160: q = 23'd1747284;
            8'd161: q = 23'd1754368;
            8'd162: q = 23'd1761385;
            8'd163: q = 23'd1768336;
            8'd164: q = 23'd1775220;
            8'd165: q = 23'd1782038;
            8'd166: q = 23'd1788788;
            8'd167: q = 23'd1795471;
            8'd168: q = 23'd1802087;
            8'd169: q = 23'd1808634;
            8'd170: q = 23'd1815114;
            8'd171: q = 23'd1821525;
            8'd172: q = 23'd1827867;
            8'd173: q = 23'd1834141;
            8'd174: q = 23'd1840346;
            8'd175: q = 23'd1846481;
            8'd176: q = 23'd1852547;
            8'd177: q = 23'd1858543;
            8'd178: q = 23'd1864470;
            8'd179: q = 23'd1870326;
            8'd180: q = 23'd1876111;
            8'd181: q = 23'd1881826;
            8'd182: q = 23'd1887470;
            8'd183: q = 23'd1893043;
            8'd184: q = 23'd1898545;
            8'd185: q = 23'd1903975;
            8'd186: q = 23'd1909334;
            8'd187: q = 23'd1914620;
            8'd188: q = 23'd1919835;
            8'd189: q = 23'd1924977;
            8'd190: q = 23'd1930047;
            8'd191: q = 23'd1935045;
            8'd192: q = 23'd1939969;
            8'd193: q = 23'd1944820;
            8'd194: q = 23'd1949598;
            8'd195: q = 23'd1954303;
            8'd196: q = 23'd1958934;
            8'd197: q = 23'd1963491;
            8'd198: q = 23'd1967975;
            8'd199: q = 23'd1972384;
            8'd200: q = 23'd1976719;
            8'd201: q = 23'd1980980;
            8'd202: q = 23'd1985166;
            8'd203: q = 23'd1989277;
            8'd204: q = 23'd1993314;
            8'd205: q = 23'd1997275;
            8'd206: q = 23'd2001161;
            8'd207: q = 23'd2004972;
            8'd208: q = 23'd2008708;
            8'd209: q = 23'd2012367;
            8'd210: q = 23'd2015951;
            8'd211: q = 23'd2019459;
            8'd212: q = 23'd2022891;
            8'd213: q = 23'd2026247;
            8'd214: q = 23'd2029527;
            8'd215: q = 23'd2032730;
            8'd216: q = 23'd2035857;
            8'd217: q = 23'd2038907;
            8'd218: q = 23'd2041880;
            8'd219: q = 23'd2044776;
            8'd220: q = 23'd2047596;
            8'd221: q = 23'd2050338;
            8'd222: q = 23'd2053003;
            8'd223: q = 23'd2055591;
            8'd224: q = 23'd2058101;
            8'd225: q = 23'd2060534;
            8'd226: q = 23'd2062890;
            8'd227: q = 23'd2065167;
            8'd228: q = 23'd2067367;
            8'd229: q = 23'd2069489;
            8'd230: q = 23'd2071533;
            8'd231: q = 23'd2073500;
            8'd232: q = 23'd2075388;
            8'd233: q = 23'd2077198;
            8'd234: q = 23'd2078930;
            8'd235: q = 23'd2080583;
            8'd236: q = 23'd2082158;
            8'd237: q = 23'd2083655;
            8'd238: q = 23'd2085073;
            8'd239: q = 23'd2086413;
            8'd240: q = 23'd2087674;
            8'd241: q = 23'd2088857;
            8'd242: q = 23'd2089961;
            8'd243: q = 23'd2090987;
            8'd244: q = 23'd2091933;
            8'd245: q = 23'd2092801;
            8'd246: q = 23'd2093590;
            8'd247: q = 23'd2094300;
            8'd248: q = 23'd2094932;
            8'd249: q = 23'd2095484;
            8'd250: q = 23'd2095958;
            8'd251: q = 23'd2096353;
            8'd252: q = 23'd2096668;
            8'd253: q = 23'd2096905;
            8'd254: q = 23'd2097063;
            8'd255: q = 23'd2097142;
            default: q = 23'd0;
        endcase
            sine_q = q;
        end
    endfunction

    function signed [23:0] sine24(input [31:0] ph);     // from the top 10 phase bits
        reg [7:0]  idx;
        reg [22:0] m;
        begin
            idx    = ph[30] ? ~ph[29:22] : ph[29:22];
            m      = sine_q(idx);
            sine24 = ph[31] ? -$signed({1'b0, m}) : $signed({1'b0, m});
        end
    endfunction

    function [31:0] scaled(input signed [23:0] v, input [8:0] env);   // v x env / 256, as an I2S word
        reg signed [33:0] p;
        begin
            p      = v * $signed({1'b0, env});
            scaled = {p[31:8], 8'd0};
        end
    endfunction

    reg [31:0] phase;
    reg [31:0] tcount;      // samples into the current half second
    reg [1:0]  halves;      // half-second count (mod 4)
    reg [8:0]  env_l, env_r;

    wire [31:0] step = (mode == 3'd4) ? STEP_440 : STEP_1K;
    wire signed [23:0] s = sine24(phase);

    reg [8:0] tgt_l, tgt_r;
    always @(*) begin
        case (mode)
            3'd2:    begin tgt_l = halves[0] ? 9'd0 : 9'd256; tgt_r = tgt_l; end
            3'd3:    begin tgt_l = 9'd0; tgt_r = 9'd0; end
            3'd4:    begin tgt_l = halves[1] ? 9'd0 : 9'd256; tgt_r = halves[1] ? 9'd256 : 9'd0; end
            default: begin tgt_l = 9'd256; tgt_r = 9'd256; end
        endcase
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            phase <= 32'd0; tcount <= 32'd0; halves <= 2'd0; env_l <= 9'd0; env_r <= 9'd0; left <= 32'd0; right <= 32'd0;
        end else if (sample_req) begin
            phase <= phase + step;
            if (tcount == HALF_SEC - 1) begin tcount <= 32'd0; halves <= halves + 2'd1; end
            else tcount <= tcount + 32'd1;
            if (env_l < tgt_l) env_l <= env_l + 9'd1; else if (env_l > tgt_l) env_l <= env_l - 9'd1;
            if (env_r < tgt_r) env_r <= env_r + 9'd1; else if (env_r > tgt_r) env_r <= env_r - 9'd1;
            left  <= scaled(s, env_l);
            right <= scaled(s, env_r);
        end
    end
endmodule
