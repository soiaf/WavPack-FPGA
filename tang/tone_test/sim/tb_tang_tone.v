// SPDX-License-Identifier: BSD-3-Clause
// tb_tang_tone.v -- tang_tone_top: decodes the I2S stream on the PMOD pins and checks every test mode and both pin layouts.
// Run: python tang/tone_test/sim/run_sim.py
`timescale 1ps/1ps
module tb_tang_tone;
    reg sys_clk = 0;
    always #10000 sys_clk = ~sys_clk;           // 50 MHz
    reg key0 = 1, key1 = 1;                      // released = high (pull-ups)
    wire [7:0] pmod0, pmod1;
    pulldown pd0[7:0] (pmod0);
    pulldown pd1[7:0] (pmod1);

    tang_tone_top #(.HALF_SEC_44(2205), .HALF_SEC_48(2400), .DEBOUNCE(200)) dut (
        .sys_clk(sys_clk), .key0(key0), .key1(key1), .pmod0(pmod0), .pmod1(pmod1));

    integer errors = 0;
    task fail(input [8*80-1:0] msg); begin $display("ERROR %0t: %0s", $time, msg); errors = errors + 1; end endtask

    // ---- pin roles for the current layout ----
    reg lay_b = 0;
    wire mclk = pmod0[0];
    wire lrck = lay_b ? pmod0[1] : pmod0[2];
    wire bck  = lay_b ? pmod0[2] : pmod0[4];
    wire din  = lay_b ? pmod0[3] : pmod0[6];

    // ---- I2S decoder: MSB one BCK after the LRCK change ----
    reg        ws_prev = 0;
    reg [31:0] sr = 0;
    reg signed [23:0] last_l = 0, last_r = 0;
    integer    nl = 0, nr = 0;
    always @(posedge bck) begin
        sr = {sr[30:0], din};
        if (lrck != ws_prev) begin
            if (ws_prev == 1'b0) begin last_l = sr[31:8]; nl = nl + 1; end
            else                 begin last_r = sr[31:8]; nr = nr + 1; end
            ws_prev = lrck;
        end
    end

    // ---- MCLK periods per LRCK period, and the LRCK period ----
    integer mcnt = 0, mper = 0, bad_ratio = 0, frames = 0;
    reg     chk = 0;                             // check the ratio only inside measure() (switches glitch by design)
    time    t_lr = 0, lr_per = 0;
    always @(posedge mclk) mcnt = mcnt + 1;
    always @(posedge lrck) begin
        if (chk && mcnt != 256) bad_ratio = bad_ratio + 1;
        mper = mcnt; mcnt = 0; frames = frames + 1;
        lr_per = $time - t_lr; t_lr = $time;
    end

    // ---- measure n left / right samples: peak, positive zero crossings, nonzero count ----
    integer pk_l, pk_r, zc_l, zc_r, nz_l, nz_r;
    reg signed [23:0] pl, pr;
    task measure(input integer n);
        integer k0;
        begin
            pk_l = 0; pk_r = 0; zc_l = 0; zc_r = 0; nz_l = 0; nz_r = 0; pl = 0; pr = 0;
            k0 = nr; @(posedge lrck); chk = 1;
            while (nr < k0 + n) begin
                @(nr);
                if (last_l > pk_l) pk_l = last_l;
                if (last_r > pk_r) pk_r = last_r;
                if (pl < 0 && last_l >= 0) zc_l = zc_l + 1;
                if (pr < 0 && last_r >= 0) zc_r = zc_r + 1;
                if (last_l != 0) nz_l = nz_l + 1;
                if (last_r != 0) nz_r = nz_r + 1;
                pl = last_l; pr = last_r;
            end
            chk = 0;
        end
    endtask

    task wait_samples(input integer n); integer k; begin k = nr; while (nr < k + n) @(nr); end endtask
    task press0; begin key0 = 0; #(10_000_000); key0 = 1; #(10_000_000); end endtask   // 10 us each way (debounce 4 us)
    task press1; begin key1 = 0; #(10_000_000); key1 = 1; #(10_000_000); end endtask

    localparam integer FULL = 2097152;          // 0.25 x 2^23: the -12 dBFS peak
    initial begin
        #(20_000_000);
        // mode 0: 1 kHz at 44.1 kHz
        wait_samples(300);                       // fade-in (256 samples) done
        measure(441);                            // 10 ms
        $display("mode 0: LRCK %0d ns, MCLK/LRCK %0d, peak L %0d R %0d, crossings %0d / %0d in 10 ms", lr_per / 1000, mper, pk_l, pk_r, zc_l, zc_r);
        if (lr_per / 1000 < 22670 || lr_per / 1000 > 22680) fail("mode 0 LRCK period");
        if (pk_l < FULL * 99 / 100 || pk_l > FULL) fail("mode 0 peak");
        if (zc_l < 9 || zc_l > 11 || zc_r < 9 || zc_r > 11) fail("mode 0 frequency");
        if (pmod0 !== pmod1) fail("PMOD1 differs from PMOD0");
        if (pmod0[1] !== 1'b0 || pmod0[3] !== 1'b0 || pmod0[5] !== 1'b0 || pmod0[7] !== 1'b0) fail("layout A: odd pins not floating (pulled low)");
        if (dut.en[1] || dut.en[3] || dut.en[5] || dut.en[7]) fail("layout A drives an odd pin");

        // mode 1: 48 kHz
        press0;
        ws_prev = lrck; wait_samples(400);
        measure(480);
        $display("mode 1: LRCK %0d ns, MCLK/LRCK %0d, peak L %0d, crossings %0d in 10 ms", lr_per / 1000, mper, pk_l, zc_l);
        if (lr_per / 1000 < 20830 || lr_per / 1000 > 20836) fail("mode 1 LRCK period");
        if (zc_l < 9 || zc_l > 11 || pk_l < FULL * 99 / 100) fail("mode 1 tone");

        // mode 2: on / off (0.05 s halves in this simulation)
        press0;
        ws_prev = lrck; wait_samples(300);
        measure(4410);                           // 0.1 s: one on and one off half
        $display("mode 2: peak %0d, nonzero samples %0d of 4410", pk_l, nz_l);
        if (nz_l < 1500 || nz_l > 2900 || pk_l < FULL * 99 / 100) fail("mode 2 on / off");

        // mode 3: silence
        press0;
        wait_samples(300);
        measure(441);
        $display("mode 3: nonzero samples L %0d R %0d", nz_l, nz_r);
        if (nz_l || nz_r) fail("mode 3 not silent");

        // mode 4: 440 Hz left for 1 s, then right (0.1 s each in this simulation): measure inside each side
        press0;
        wait (dut.u_tone44.halves == 2'd3); wait (dut.u_tone44.halves == 2'd0);   // the left side starts
        wait_samples(300);
        measure(1500);
        $display("mode 4, left side:  peak L %0d R %0d, crossings L %0d in 34 ms", pk_l, pk_r, zc_l);
        if (pk_l < FULL * 99 / 100 || zc_l < 13 || zc_l > 16) fail("mode 4 left 440 Hz");
        if (pk_r != 0) fail("mode 4 right not silent while left plays");
        wait (dut.u_tone44.halves == 2'd2);
        wait_samples(300);
        measure(1500);
        $display("mode 4, right side: peak L %0d R %0d, crossings R %0d", pk_l, pk_r, zc_r);
        if (pk_r < FULL * 99 / 100 || zc_r < 13 || zc_r > 16 || pk_l != 0) fail("mode 4 right");

        // back to mode 0, then layout B
        press0;
        if (dut.mode != 0) fail("mode does not wrap to 0");
        press1;
        lay_b = 1; ws_prev = lrck;
        wait_samples(50);
        measure(441);
        $display("layout B: peak L %0d, crossings %0d, MCLK/LRCK %0d", pk_l, zc_l, mper);
        if (pk_l < FULL * 99 / 100 || zc_l < 9 || zc_l > 11) fail("layout B tone");
        if (pmod0[4] !== 1'b0 || pmod0[6] !== 1'b0 || pmod0[7] !== 1'b0) fail("layout B: IO4..7 not floating");
        if (dut.en[7]) fail("IO7 driven");

        if (bad_ratio) fail("MCLK / LRCK ratio not 256");
        $display("MCLK / LRCK = 256 in every measured frame: %0s", bad_ratio ? "NO" : "yes");
        if (errors == 0) $display("ALL PASS"); else $display("FAILED: %0d errors", errors);
        $finish;
    end
endmodule
