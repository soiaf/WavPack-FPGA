// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// sd_ref_unit_tb.v -- sd_ref.v's reference executor alone with sd_card_model.v (37.5 MHz, SPI 9.4 MHz): four references
// (inside one sector, a whole sector, the last byte of a sector, across 6 sectors) and the bytes it writes against the image.
// +sd_fail=N: the card model fails its Nth data token (the executor must initialise the card again and resume).
//   iverilog -g2005 -Wno-timescale -o u common/sim/sd_ref_unit_tb.v common/rtl/sd_ref.v common/rtl/sd_spi.v common/sim/sd_card_model.v && vvp -n u
module sd_ref_unit_tb;
    reg clk = 0; always #13.333 clk = ~clk;
    reg rst_n = 0;
    reg ref_ev = 0; reg [7:0] ref_fifo = 1; reg [31:0] ref_lba = 0, ref_len = 0; reg [15:0] ref_skip = 0;
    wire ref_space, f1_wr, f2_wr, f1_c, f2_c; wire [7:0] wd;
    wire sck, mosi, cs, miso;
    reg [7:0] got [0:200000]; integer ng = 0;
    always @(posedge clk) if (f1_wr) begin got[ng] = wd; ng = ng + 1; end
    sd_ref #(.SLOW_HALF(8'd47), .FAST_HALF(8'd2), .RETRY(32'd3750)) dut (.clk(clk), .rst_n(rst_n), .clear(1'b0),
        .ref_ev(ref_ev), .ref_fifo(ref_fifo), .ref_lba(ref_lba), .ref_skip(ref_skip), .ref_len(ref_len), .ref_space(ref_space),
        .sread_ev(1'b0), .sread_lba(32'd0), .sread_n(8'd0), .f1_wr_en(f1_wr), .f2_wr_en(f2_wr), .f_wr_data(wd), .f1_commit(f1_c), .f2_commit(f2_c),
        .f1_free(17'd100), .f2_free(17'd100), .go(1'b0), .want(), .sending(), .tx_data(), .tx_send(), .tx_busy(1'b0),
        .sd_sck(sck), .sd_mosi(mosi), .sd_cs(cs), .sd_miso(miso), .card_ready(), .refs_done(), .ref_bytes(), .card_errors(), .last_error());
    sd_card_model #(.DISK_BYTES(65536)) card (.sck(sck), .mosi(mosi), .cs(cs), .miso(miso));
    integer i, k, bad, exp_n = 0; reg [31:0] el [0:10]; reg [31:0] es [0:10]; reg [31:0] en [0:10];
    initial begin
        for (i = 0; i < 65536; i = i + 1) card.disk[i] = i ^ (i >> 8);
        #100 rst_n = 1;
        el[0] = 3; es[0] = 100; en[0] = 700;
        el[1] = 10; es[1] = 0; en[1] = 512;
        el[2] = 20; es[2] = 511; en[2] = 1;
        el[3] = 30; es[3] = 5; en[3] = 3000;
        for (k = 0; k < 4; k = k + 1) begin
            @(posedge clk); ref_ev <= 1; ref_lba <= el[k]; ref_skip <= es[k]; ref_len <= en[k]; @(posedge clk); ref_ev <= 0;
        end
        wait (dut.refs_done == 4); #1000;
        bad = 0; i = 0;
        for (k = 0; k < 4; k = k + 1) begin : chk
            integer j; for (j = 0; j < en[k]; j = j + 1) begin
                if (got[i] !== card.disk[el[k] * 512 + es[k] + j]) begin if (bad < 5) $display("ref %0d byte %0d: got %02x want %02x", k, j, got[i], card.disk[el[k]*512+es[k]+j]); bad = bad + 1; end
                i = i + 1; end
        end
        $display("bytes %0d (expected %0d), bad %0d; card errors %0d (injected %0d), initialisations %0d: %s", ng, i, bad,
                 dut.card_errors, card.errors_sent, card.inits, (bad == 0 && ng == i && dut.card_errors == card.errors_sent) ? "PASS" : "FAIL");
        $finish;
    end
    initial begin #50000000; $display("FAIL: timeout ng=%0d refs=%0d a=%0d", ng, dut.refs_done, dut.a); $finish; end
endmodule
