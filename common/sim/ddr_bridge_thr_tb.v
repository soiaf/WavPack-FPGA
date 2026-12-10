// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// ddr_bridge_thr_tb.v (BSD, like common/): throughput of stream_byte_fifo_sd through ddr_phys_bridge and ddr3_ui_model,
// main clock 37.5 MHz, DDR user clock 100 MHz (the Tang Console 138K's DDR3 buffer). From fifo_sd_thr_tb.v.
//   iverilog -g2012 -P ddr_bridge_thr_tb.WGAP=0 -o t common/sim/ddr_bridge_thr_tb.v common/sim/ddr3_ui_model.v common/rtl/ddr_phys_bridge.v common/rtl/stream_byte_fifo_sd.v common/rtl/stream_byte_fifo3.v && vvp -n t
module ddr_bridge_thr_tb;
    parameter RD_MIN = 12;        // DDR read latency (model: RD_MIN .. RD_MIN + 31 user clocks)
    parameter STALL = 1;
    parameter WGAP = 36;          // writer: one byte every WGAP clocks (36 = 1.04 MB/s at 37.5 MHz, above the USB link's 0.88; 0 = as fast as the stage takes)
    reg clk = 0, rst_n = 0; always #13.333 clk = ~clk;   // 37.5 MHz
    reg clk_ddr = 0; always #5 clk_ddr = ~clk_ddr;      // 100 MHz
        reg wr_en = 0, wr_commit = 0, wr_abort = 0, clear = 0; reg [7:0] wr_data = 0;
    wire [16:0] free, fill; wire [31:0] fill_all; wire empty;
    reg [11:0] rd_off = 0; wire [7:0] rd_data; reg adv_en = 0; reg [12:0] adv_n = 0;
    wire phys_req, phys_wr_en; wire [22:0] phys_addr; wire [15:0] phys_wr_data; wire [1:0] phys_wr_mask; wire phys_ready, phys_rd_valid; wire [15:0] phys_rd_data;
    stream_byte_fifo_sd #(.AW(16), .RING_AW(18)) dut (.clk(clk), .rst_n(rst_n), .clear(clear), .wr_en(wr_en), .wr_data(wr_data), .wr_commit(wr_commit), .wr_abort(wr_abort),
        .free(free), .rd_off(rd_off), .rd_data(rd_data), .adv_en(adv_en), .adv_n(adv_n), .fill(fill), .fill_all(fill_all), .empty(empty),
        .phys_req(phys_req), .phys_wr_en(phys_wr_en), .phys_addr(phys_addr), .phys_wr_data(phys_wr_data), .phys_wr_mask(phys_wr_mask),
        .phys_ready(phys_ready), .phys_rd_valid(phys_rd_valid), .phys_rd_data(phys_rd_data));
    wire calib, cmd_ready, cmd_en, wr_rdy, d_wr_en, rd_valid; wire [2:0] cmd; wire [28:0] addr;
    wire [255:0] d_wr_data, d_rd_data; wire [31:0] d_wr_mask;
    ddr_phys_bridge br (.clk(clk), .rst_n(rst_n),
        .ch0_req(1'b0), .ch0_wr_en(1'b0), .ch0_addr(23'd0), .ch0_wr_data(16'd0), .ch0_wr_mask(2'b00), .ch0_ready(), .ch0_rd_valid(), .ch0_rd_data(),
        .ch1_req(phys_req), .ch1_wr_en(phys_wr_en), .ch1_addr(phys_addr), .ch1_wr_data(phys_wr_data), .ch1_wr_mask(phys_wr_mask),
        .ch1_ready(phys_ready), .ch1_rd_valid(phys_rd_valid), .ch1_rd_data(phys_rd_data), .n_trans(), .n_miss(),
        .clk_ddr(clk_ddr), .calib(calib), .cmd_ready(cmd_ready), .cmd(cmd), .cmd_en(cmd_en), .addr(addr),
        .wr_rdy(wr_rdy), .wr_data(d_wr_data), .wr_en(d_wr_en), .wr_mask(d_wr_mask), .rd_data(d_rd_data), .rd_valid(rd_valid));
    ddr3_ui_model #(.IDX_BITS(14), .HI_BIT(17), .RD_MIN(RD_MIN), .STALL(STALL)) mdl (.clk(clk_ddr), .calib(calib), .cmd_ready(cmd_ready), .cmd(cmd), .cmd_en(cmd_en),
        .addr(addr), .wr_rdy(wr_rdy), .wr_data(d_wr_data), .wr_en(d_wr_en), .wr_mask(d_wr_mask), .rd_data(d_rd_data), .rd_valid(rd_valid));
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
        $display("RD_MIN %0d STALL %0d WGAP %0d: read %0.2f MB/s, written %0.2f MB/s while reading (8 ms at 37.5 MHz), backlog %0d bytes", RD_MIN, STALL, WGAP,
                 (read - r0) / ((cyc - t0) / 37.5e6) / 1e6, (written - w0) / ((cyc - t0) / 37.5e6) / 1e6, fill_all);
        $finish;
    end
endmodule
