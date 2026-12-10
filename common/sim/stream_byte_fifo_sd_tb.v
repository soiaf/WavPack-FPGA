// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// Module test of stream_byte_fifo_sd with the real sdram_ctrl.v and the behavioural SDRAM model: random frames (some aborted) in, the decoder side
// peeks windows and advances by random amounts, a CLEAR in the middle, a small ring so it wraps and fills up. Every byte must come out in order.
module stream_byte_fifo_sd_tb;
    reg clk = 0, rst_n = 0;
    always #13.333 clk = ~clk;
    wire sd_clk_w;
    reg wr_en = 0, wr_commit = 0, wr_abort = 0, clear = 0; reg [7:0] wr_data = 0;
    wire [16:0] free, fill; wire [31:0] fill_all; wire empty;
    reg [11:0] rd_off = 0; wire [7:0] rd_data; reg adv_en = 0; reg [12:0] adv_n = 0;
    wire phys_req, phys_wr_en; wire [22:0] phys_addr; wire [15:0] phys_wr_data; wire [1:0] phys_wr_mask; wire phys_ready, phys_rd_valid; wire [15:0] phys_rd_data;
    wire [15:0] sd_data; wire [12:0] sd_addr; wire [1:0] sd_dqm, sd_ba; wire sd_cs, sd_we, sd_ras, sd_cas, sd_cke;
    parameter RING_AW = 7;
    stream_byte_fifo_sd #(.AW(16), .RING_AW(RING_AW)) dut (.clk(clk), .rst_n(rst_n), .clear(clear), .wr_en(wr_en), .wr_data(wr_data), .wr_commit(wr_commit), .wr_abort(wr_abort),
        .free(free), .rd_off(rd_off), .rd_data(rd_data), .adv_en(adv_en), .adv_n(adv_n), .fill(fill), .fill_all(fill_all), .empty(empty),
        .phys_req(phys_req), .phys_wr_en(phys_wr_en), .phys_addr(phys_addr), .phys_wr_data(phys_wr_data), .phys_wr_mask(phys_wr_mask),
        .phys_ready(phys_ready), .phys_rd_valid(phys_rd_valid), .phys_rd_data(phys_rd_data));
    sdram_ctrl #(.CLK_FREQ_HZ(37_500_000), .INIT_WAIT_CYCLES(200)) ctl (.clk(clk), .rst_n(rst_n),
        .sd_data(sd_data), .sd_addr(sd_addr), .sd_dqm(sd_dqm), .sd_ba(sd_ba), .sd_cs(sd_cs), .sd_we(sd_we), .sd_ras(sd_ras), .sd_cas(sd_cas), .sd_cke(sd_cke), .sd_clk(sd_clk_w),
        .ch0_req(1'b0), .ch0_wr_en(1'b0), .ch0_addr(23'd0), .ch0_wr_data(16'd0), .ch0_wr_mask(2'b00), .ch0_ready(), .ch0_rd_valid(), .ch0_rd_data(),
        .ch1_req(phys_req), .ch1_wr_en(phys_wr_en), .ch1_addr(phys_addr), .ch1_wr_data(phys_wr_data), .ch1_wr_mask(phys_wr_mask),
        .ch1_ready(phys_ready), .ch1_rd_valid(phys_rd_valid), .ch1_rd_data(phys_rd_data));
    sdram_model mdl (.sd_clk(sd_clk_w), .sd_cs(sd_cs), .sd_ras(sd_ras), .sd_cas(sd_cas), .sd_we(sd_we), .sd_ba(sd_ba), .sd_addr(sd_addr), .sd_dqm(sd_dqm), .sd_data(sd_data));

    // reference: byte sequence of all committed bytes since the last clear
    reg [7:0] ref [0:262143]; integer nref = 0, nconsumed = 0, errors = 0;
    integer seed = 12345, i, f, flen, total_in = 0, phase;
    reg [7:0] b;
    reg [7:0] tmp [0:1023];

    task send_frame; input integer len; input integer do_abort; integer k;
        begin
            // wait for room in the stage (the real receiver checks free >= len)
            while (free < len) @(posedge clk);
            for (k = 0; k < len; k = k + 1) begin
                b = $random(seed); tmp[k] = b;
                wr_en <= 1; wr_data <= b; @(posedge clk);
            end
            wr_en <= 0;
            if (do_abort) begin wr_abort <= 1; @(posedge clk); wr_abort <= 0; end
            else begin
                wr_commit <= 1; @(posedge clk); wr_commit <= 0;
                for (k = 0; k < len; k = k + 1) begin ref[nref] = tmp[k]; nref = nref + 1; end
            end
            repeat (2 + ($random(seed) & 7)) @(posedge clk);       // (the real receiver has many clocks between frames: the commit must be visible in `free`)
        end
    endtask

    // consumer: when `fill` allows, peek a window, compare, advance a random amount
    integer want, k2, adv, nwin;
    reg consumer_on = 0;
    always @(posedge clk) begin
        if (consumer_on && rst_n) begin : cons
            adv_en <= 0;
            if (fill >= 8 && !adv_en) begin
                nwin = (fill > 64) ? 64 : fill;
                for (k2 = 0; k2 < nwin; k2 = k2 + 1) begin
                    rd_off <= k2; repeat (2) @(posedge clk);
                    if (rd_data !== ref[nconsumed + k2]) begin errors = errors + 1; if (errors < 10) $display("MISMATCH at %0d+%0d got %02x exp %02x", nconsumed, k2, rd_data, ref[nconsumed + k2]); end
                end
                adv = 1 + ($random(seed) & 31); if (adv > nwin) adv = nwin;
                adv_en <= 1; adv_n <= adv; nconsumed = nconsumed + adv;
            end
        end
    end

    initial begin
        #200 rst_n = 1;
        repeat (400) @(posedge clk);
        consumer_on = 1;
        for (f = 0; f < 120; f = f + 1) begin
            flen = 1 + ($random(seed) & 255);
            send_frame(flen, (f % 7) == 3);
        end
        // wait until everything has drained
        while (nconsumed + 0 < nref - 8 && ($time < 200000000)) @(posedge clk);
        repeat (2000) @(posedge clk);
        $display("phase 1: sent %0d bytes, consumed %0d, fill_all=%0d, ring wraps ok, model errs %0d, sdram writes %0d reads %0d", nref, nconsumed, fill_all, mdl.errs, mdl.n_wr, mdl.n_rd);
        // CLEAR in the middle: stop the consumer, fill up, clear, then send fresh data
        consumer_on = 0; repeat (20) @(posedge clk);
        for (f = 0; f < 30; f = f + 1) send_frame(200, 0);
        repeat (50) @(posedge clk);
        if (fill_all == 0) begin errors = errors + 1; $display("ERROR: nothing buffered before clear"); end
        $display("before clear: fill_all=%0d (stage+ring+front)", fill_all);
        clear <= 1; @(posedge clk); clear <= 0;
        nref = 0; nconsumed = 0;
        repeat (50) @(posedge clk);
        if (fill_all != 0) begin errors = errors + 1; $display("ERROR: fill_all %0d after clear", fill_all); end
        repeat (200) @(posedge clk);
        consumer_on = 1;
        for (f = 0; f < 40; f = f + 1) send_frame(1 + ($random(seed) & 127), 0);
        while (nconsumed + 0 < nref - 8 && ($time < 400000000)) @(posedge clk);
        repeat (2000) @(posedge clk);
        $display("phase 2 (after clear): sent %0d, consumed %0d, errors %0d, model errs %0d", nref, nconsumed, errors, mdl.errs);
        if (nconsumed < nref - 8) begin errors = errors + 1; $display("ERROR: stuck, consumed %0d of %0d", nconsumed, nref); end
        if (mdl.errs != 0) errors = errors + 1;
        if (errors == 0) $display("ALL SD FIFO CHECKS PASSED"); else $display("SD FIFO CHECKS FAILED (%0d)", errors);
        $finish;
    end
endmodule
