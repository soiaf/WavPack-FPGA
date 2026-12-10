// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// common/sim/fifo_sd_thr_tb.v (BSD, like common/): throughput of stream_byte_fifo_sd at 75 MHz (verification_baseline.md section 14).
//   iverilog -g2012 -P fifo_sd_thr_tb.WGAP=0 -o t common/sim/fifo_sd_thr_tb.v common/rtl/stream_byte_fifo_sd.v common/rtl/stream_byte_fifo3.v common/rtl/sdram_ctrl.v common/sim/sdram_model.v && vvp -n t
// throughput of stream_byte_fifo_sd (stage -> SDRAM ring -> front) with the Edge's 75 MHz sdram_ctrl settings
module fifo_sd_thr_tb;
    parameter WGAP = 62;          // writer: one byte every WGAP clocks (62 = 12 Mbaud link at 75 MHz; 0 = as fast as the stage takes)
    reg clk = 0, rst_n = 0; always #6.6667 clk = ~clk;
    wire sd_clk_w;
    reg wr_en = 0, wr_commit = 0, wr_abort = 0, clear = 0; reg [7:0] wr_data = 0;
    wire [16:0] free, fill; wire [31:0] fill_all; wire empty;
    reg [11:0] rd_off = 0; wire [7:0] rd_data; reg adv_en = 0; reg [12:0] adv_n = 0;
    wire phys_req, phys_wr_en; wire [22:0] phys_addr; wire [15:0] phys_wr_data; wire [1:0] phys_wr_mask; wire phys_ready, phys_rd_valid; wire [15:0] phys_rd_data;
    wire [15:0] sd_data; wire [12:0] sd_addr; wire [1:0] sd_dqm, sd_ba; wire sd_cs, sd_we, sd_ras, sd_cas, sd_cke;
    stream_byte_fifo_sd #(.AW(16), .RING_AW(18)) dut (.clk(clk), .rst_n(rst_n), .clear(clear), .wr_en(wr_en), .wr_data(wr_data), .wr_commit(wr_commit), .wr_abort(wr_abort),
        .free(free), .rd_off(rd_off), .rd_data(rd_data), .adv_en(adv_en), .adv_n(adv_n), .fill(fill), .fill_all(fill_all), .empty(empty),
        .phys_req(phys_req), .phys_wr_en(phys_wr_en), .phys_addr(phys_addr), .phys_wr_data(phys_wr_data), .phys_wr_mask(phys_wr_mask),
        .phys_ready(phys_ready), .phys_rd_valid(phys_rd_valid), .phys_rd_data(phys_rd_data));
    sdram_ctrl #(.CLK_FREQ_HZ(75_000_000), .CAS_WAIT_TOTAL(3), .INIT_WAIT_CYCLES(2000), .REFRESH_CYCLES(6)) ctl (.clk(clk), .rst_n(rst_n),
        .sd_data(sd_data), .sd_addr(sd_addr), .sd_dqm(sd_dqm), .sd_ba(sd_ba), .sd_cs(sd_cs), .sd_we(sd_we), .sd_ras(sd_ras), .sd_cas(sd_cas), .sd_cke(sd_cke), .sd_clk(sd_clk_w),
        .ch0_req(1'b0), .ch0_wr_en(1'b0), .ch0_addr(23'd0), .ch0_wr_data(16'd0), .ch0_wr_mask(2'b00), .ch0_ready(), .ch0_rd_valid(), .ch0_rd_data(),
        .ch1_req(phys_req), .ch1_wr_en(phys_wr_en), .ch1_addr(phys_addr), .ch1_wr_data(phys_wr_data), .ch1_wr_mask(phys_wr_mask),
        .ch1_ready(phys_ready), .ch1_rd_valid(phys_rd_valid), .ch1_rd_data(phys_rd_data));
    sdram_model mdl (.sd_clk(sd_clk_w), .sd_cs(sd_cs), .sd_ras(sd_ras), .sd_cas(sd_cas), .sd_we(sd_we), .sd_ba(sd_ba), .sd_addr(sd_addr), .sd_dqm(sd_dqm), .sd_data(sd_data));
    integer cyc = 0, written = 0, read = 0, gap = 0, fl = 0, t0, r0, w0, reading = 0;
    always @(posedge clk) cyc <= cyc + 1;
    // writer: frames of 1024 bytes, committed
    always @(posedge clk) begin
        wr_en <= 0; wr_commit <= 0;
        if (rst_n && cyc > 3000) begin
            if (fl == 1024) begin wr_commit <= 1; fl <= 0; end
            else if (gap > 0) gap <= gap - 1;
            else if (free > 1100) begin wr_en <= 1; wr_data <= written; written <= written + 1; fl <= fl + 1; gap <= WGAP; end
        end
    end
    // reader: once 40 KB are buffered, advance everything the front holds, every clock (a decoder that is never the limit)
    always @(posedge clk) begin
        adv_en <= 0;
        if (!reading && fill_all > 40000) begin reading <= 1; t0 = cyc; r0 = read; w0 = written; end
        if (reading && fill > 0 && !adv_en) begin adv_en <= 1; adv_n <= (fill > 512) ? 512 : fill[12:0]; read <= read + ((fill > 512) ? 512 : fill); end
    end
    initial begin
        repeat (10) @(posedge clk); rst_n <= 1;
        wait (reading); repeat (300000) @(posedge clk);
        $display("WGAP %0d: read %0.2f MB/s, written %0.2f MB/s while reading (4 ms at 75 MHz), backlog %0d bytes", WGAP,
                 (read - r0) / ((cyc - t0) / 75.0e6) / 1e6, (written - w0) / ((cyc - t0) / 75.0e6) / 1e6, fill_all);
        $finish;
    end
endmodule
