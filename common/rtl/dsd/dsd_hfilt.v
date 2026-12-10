// SPDX-License-Identifier: BSD-3-Clause
// dsd_hfilt.v   one channel's prediction filter for WavPack DSD "high" mode (mode 3)
//
// The per-bit update of unpack_dsd.c's decode_high, split over two clocks so it meets timing at 37.5 MHz:
//   stage 1 (s1_en, with the decoded bit f0): factor, byte, filter1 .. filter4
//   stage 2 (the next clock, automatically): filter5, filter6
//   stage 3 (the clock after): the new value = f1 - f5 + (f6 * factor) >> 2 (75 MHz, stage 2 and 3 were one clock,
//   f4 -> f5n -> f6n -> multiply -> value, 14.4 ns in Vivado)
// `busy` is high while stage 2 or 3 is pending; the next bit of this channel must not read `value` until it drops (in stereo the
// other channel's bit runs in between, so there is no wait; mono waits one clock more per bit than before).
// fe_en: end of frame, factor -= (factor + 512) >> 10.   hv_en: start of frame, value = f1 - f5 + (f6 * factor) >> 2.
// ld_en / ld_sel 0..6 / ld_byte: the block header bytes (filter1 .. filter5 = byte << 12, then factor low, factor high).
//
// for 75 MHz timing: filter1 .. filter4's next values are computed every clock for both values of the decoded bit (f*c0 / f*c1,
// registered), and stage 1 only selects with f0: the late-arriving bit does not feed the f2 -> f3 -> f4 adder chain. The candidates
// are current because filter1 .. filter4 change only at ld_en and s1_en, and a channel's next s1_en comes at least two clocks after
// either (stage 2 in between; the header loads come well before the first bit); a simulation check enforces this.
// Widths: filter1 .. filter5 stay within 0 .. 2^20 and filter6 within +-2^16, factor within +-32776 (proved in the stage-2 notes),
// so filter6 and factor are 18-bit registers and their product is exact; value is 32 bits. Everything else is WavPack's int32
// arithmetic, so the low 32 bits of the product are used, as C does.

module dsd_hfilt (
    input  wire               clk,
    input  wire               ld_en,
    input  wire [2:0]         ld_sel,
    input  wire [7:0]         ld_byte,
    input  wire               s1_en,
    input  wire               f0,          // 1 = the coder decided "value <= split" (WavPack filter0 = -1)
    input  wire               fe_en,
    input  wire               hv_en,
    output wire signed [31:0] value,
    output wire signed [31:0] value_n,     // value after this clock (the register's input), for a registered table read
    output wire [7:0]         byte_o,
    output wire               busy
);
    reg signed [31:0] f1, f2, f3, f4, f5, val;
    reg signed [17:0] f6, fac;
    reg [7:0]         byt;
    reg               s2p = 1'b0;
    reg               s3p = 1'b0;

    assign value  = val;
    assign byte_o = byt;
    assign busy   = s2p | s3p;

    // ---- stage 1 (combinational from the current state and f0)
    wire signed [31:0] f6w  = {{14{f6[17]}}, f6};
    wire signed [31:0] v1   = val + (f6w <<< 3);
    wire signed [31:0] tt   = v1 - (f6w <<< 4);
    wire               sgn  = v1[31] ^ f0;            // sign of (value ^ filter0)
    wire               msk  = v1[31] ^ tt[31];
    wire signed [17:0] inc  = msk ? (sgn ? -18'sd1 : 18'sd1) : 18'sd0;
    wire signed [31:0] tv   = f0 ? 32'sd1048576 : 32'sd0;   // filter0 & VALUE_ONE
    wire signed [31:0] f1n  = f1 + ((tv - f1) >>> 6);
    wire signed [31:0] f2n  = f2 + ((tv - f2) >>> 4);
    wire signed [31:0] f3n  = f3 + ((f2n - f3) >>> 4);
    wire signed [31:0] f4n  = f4 + ((f3n - f4) >>> 4);

    // candidates for f0 = 0 (tv = 0) and f0 = 1 (tv = VALUE_ONE), from the registers only. Re-associated so the adder chain is 4 deep
    // instead of 6 (same integers, mod 2^32): f2n - f3 = (f2 - f3) + a2, f3n - f4 = (f3 - f4) + ((f2n - f3) >>> 4).
    wire signed [31:0] d23   = f2 - f3;
    wire signed [31:0] d34   = f3 - f4;
    wire signed [31:0] a2_0  = (32'sd0 - f2) >>> 4;
    wire signed [31:0] a2_1  = (32'sd1048576 - f2) >>> 4;
    wire signed [31:0] c0_f2 = f2 + a2_0;
    wire signed [31:0] c1_f2 = f2 + a2_1;
    wire signed [31:0] t3_0  = d23 + a2_0;                 // = c0_f2 - f3
    wire signed [31:0] t3_1  = d23 + a2_1;
    wire signed [31:0] c0_f3 = f3 + (t3_0 >>> 4);
    wire signed [31:0] c1_f3 = f3 + (t3_1 >>> 4);
    wire signed [31:0] t4_0  = d34 + (t3_0 >>> 4);         // = c0_f3 - f4
    wire signed [31:0] t4_1  = d34 + (t3_1 >>> 4);
    reg  signed [31:0] f1c0, f1c1, f2c0, f2c1, f3c0, f3c1, f4c0, f4c1;
    always @(posedge clk) begin
        f1c0 <= f1 + ((32'sd0 - f1) >>> 6);
        f1c1 <= f1 + ((32'sd1048576 - f1) >>> 6);
        f2c0 <= c0_f2;
        f2c1 <= c1_f2;
        f3c0 <= c0_f3;
        f3c1 <= c1_f3;
        f4c0 <= f4 + (t4_0 >>> 4);
        f4c1 <= f4 + (t4_1 >>> 4);
    end

    // ---- stage 2 (combinational from the registers written by stage 1)
    wire signed [31:0] tmp  = (f4 - f5) >>> 4;
    wire signed [31:0] f5n  = f5 + tmp;
    wire signed [31:0] f6n_w = f6w + ((tmp - f6w) >>> 3);
    wire signed [17:0] f6n  = f6n_w[17:0];

    // one multiplier, from registers only: stage 3 (after stage 2 wrote filter6) and hv use the current filter6
    wire signed [35:0] prod = f6 * fac;
    wire signed [31:0] pq   = $signed(prod[31:0]) >>> 2;

    // the value register's next value, the same priority as below
    wire signed [31:0] vnew = f1 - f5 + pq;
    assign value_n = ld_en ? ((ld_sel == 3'd4) ? 32'sd0 : val)
                   : (s1_en || s2p) ? val
                   : s3p ? vnew
                   : fe_en ? val
                   : hv_en ? vnew : val;

    always @(posedge clk) begin
        if (ld_en) begin
            case (ld_sel)
                3'd0: f1 <= {12'd0, ld_byte, 12'd0};
                3'd1: f2 <= {12'd0, ld_byte, 12'd0};
                3'd2: f3 <= {12'd0, ld_byte, 12'd0};
                3'd3: f4 <= {12'd0, ld_byte, 12'd0};
                3'd4: begin f5 <= {12'd0, ld_byte, 12'd0}; f6 <= 18'sd0; byt <= 8'd0; val <= 32'sd0; s2p <= 1'b0; s3p <= 1'b0; end
                3'd5: fac[7:0] <= ld_byte;
                default: fac[17:8] <= {{2{ld_byte[7]}}, ld_byte};
            endcase
        end else if (s1_en) begin
            fac <= fac + inc;
            byt <= {byt[6:0], f0};
            f1  <= f0 ? f1c1 : f1c0;
            f2  <= f0 ? f2c1 : f2c0;
            f3  <= f0 ? f3c1 : f3c0;
            f4  <= f0 ? f4c1 : f4c0;
            s2p <= 1'b1;
        end else if (s2p) begin
            f5  <= f5n;
            f6  <= f6n;
            s2p <= 1'b0;
            s3p <= 1'b1;
        end else if (s3p) begin
            val <= vnew;
            s3p <= 1'b0;
        end else if (fe_en) begin
            fac <= fac - ((fac + 18'sd512) >>> 10);
        end else if (hv_en) begin
            val <= vnew;
        end
    end

`ifndef SYNTHESIS
    // the candidates must be from the current filter1 .. filter4 whenever stage 1 uses them
    reg f_chg = 1'b0;
    always @(posedge clk) begin
        f_chg <= (ld_en && ld_sel <= 3'd3) || (s1_en && !ld_en);
        if (s1_en && !ld_en && (f_chg || f1c0 !== f1n && !f0 || f1c1 !== f1n && f0 || f4c0 !== f4n && !f0 || f4c1 !== f4n && f0)) begin
            $display("ERROR: dsd_hfilt: stage-1 candidates stale (t=%0t)", $time); $finish;
        end
    end
`endif
endmodule
