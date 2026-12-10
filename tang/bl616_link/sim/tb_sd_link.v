// SPDX-License-Identifier: BSD-3-Clause
// tb_sd_link.v -- sd_link_top with an SD card stand-in in SPI mode and a BL616 stand-in on the UART (10 Mbit/s).
// The card: SDHC (CMD8 echo, ACMD41 busy for a few tries, CMD58 OCR C0FF8000), blocks whose bytes are a function of
// (block, offset), a data token delay, CMD17 / CMD18 + CMD12 (with busy). The BL616 stand-in sends text, then 'I', 'R' of
// 3 sectors from 1000, 'T' of 8 sectors from 1000 and 't' of 4 more, and checks every answer against its own CRC-32.
//   iverilog -g2005 -DSIM_DVI -o s sim/tb_sd_link.v sim/pll_sim.v sd_link_top.v ../../common/rtl/sd_spi.v text_term.v font8x16.v dvi_tx.v uart_rt.v && vvp -n s
`timescale 1ps/1ps
module tb_sd_link;
    reg sys_clk = 0; always #10000 sys_clk = ~sys_clk;
    reg  rxd = 1'b1;
    wire txd;
    wire cp, cn; wire [2:0] dp, dn;
    wire sck, mosi, cs;
    reg  miso = 1'b1;
    sd_link_top dut (.sys_clk(sys_clk), .uart_rx(rxd), .uart_tx(txd), .tmds_clk_p(cp), .tmds_clk_n(cn), .tmds_d_p(dp),
                     .tmds_d_n(dn), .sd_clk(sck), .sd_cmd(mosi), .sd_d0(miso), .sd_d3(cs));

    // ---------------- the card ----------------
    function [7:0] pat(input [31:0] blk, input [8:0] off);
        reg [31:0] h; begin h = blk * 32'h9E3779B1 + {23'd0, off} * 32'h85EBCA77; pat = h[31:24] ^ h[7:0]; end
    endfunction
    reg [7:0]  inb; integer bits = 0;
    reg [47:0] cmd; integer nb = 0;
    reg [7:0]  q [0:1023]; integer qh = 0, qt = 0;      // bytes to send
    reg [7:0]  ob = 8'hFF; integer obit = 8;
    integer acmd_left = 3, app = 0, streaming = 0, sblk = 0, soff = 0, stop_req = 0;
    task push(input [7:0] v); begin q[qt % 1024] = v; qt = qt + 1; end endtask
    task push_block(input integer blk);
        integer k; begin push(8'hFF); push(8'hFF); push(8'hFE); for (k = 0; k < 512; k = k + 1) push(pat(blk, k)); push(8'h12); push(8'h34); end
    endtask
    always @(posedge sck) if (!cs) begin
        inb = {inb[6:0], mosi}; bits = bits + 1;
        if (bits == 8) begin
            bits = 0;
            if (nb != 0 || inb[7:6] == 2'b01) begin
                cmd = {cmd[39:0], inb}; nb = nb + 1;
                if (nb == 6) begin
                    nb = 0;
                    case (cmd[45:40])
                        6'd0:  begin qh = qt; push(8'hFF); push(8'h01); end
                        6'd8:  begin push(8'hFF); push(8'h01); push(8'h00); push(8'h00); push(8'h01); push(cmd[15:8]); end
                        6'd55: begin push(8'hFF); push(8'h01); app = 1; end
                        6'd41: begin push(8'hFF); if (acmd_left > 0) begin acmd_left = acmd_left - 1; push(8'h01); end else push(8'h00); app = 0; end
                        6'd58: begin push(8'hFF); push(8'h00); push(8'hC0); push(8'hFF); push(8'h80); push(8'h00); end
                        6'd17: begin push(8'hFF); push(8'h00); push_block(cmd[39:8]); end
                        6'd18: begin push(8'hFF); push(8'h00); streaming = 1; sblk = cmd[39:8]; push_block(sblk); sblk = sblk + 1; end
                        6'd12: begin streaming = 0; qh = qt; push(8'h00); push(8'h7F); push(8'h00); push(8'h00); push(8'h00); end   // junk, R1, busy
                        default: begin push(8'hFF); push(8'h04); end
                    endcase
                end
            end
        end
    end
    always @(negedge sck) if (!cs) begin
        if (obit == 8) begin
            if (qh != qt) begin ob = q[qh % 1024]; qh = qh + 1; end
            else if (streaming) begin push_block(sblk); sblk = sblk + 1; ob = q[qh % 1024]; qh = qh + 1; end
            else ob = 8'hFF;
            obit = 0;
        end
        miso <= #5000 ob[7 - obit]; obit = obit + 1;
    end
    // a byte's first bit is out from the previous byte's last falling edge (or from CS going low), as a card does
    always @(negedge cs) begin bits = 0; if (qh != qt) begin ob = q[qh % 1024]; qh = qh + 1; end else ob = 8'hFF; miso <= ob[7]; obit = 1; end
    always @(posedge cs) begin bits = 0; nb = 0; miso <= 1'b1; end

    // ---------------- the BL616 ----------------
    real bit_ps = 100000.0;               // 10 Mbit/s
    task send_byte(input [7:0] b);
        integer i; begin rxd = 0; #(bit_ps); for (i = 0; i < 8; i = i + 1) begin rxd = b[i]; #(bit_ps); end rxd = 1; #(bit_ps); end
    endtask
    task send_cmd(input [7:0] op, input [31:0] lba, input [31:0] n);
        begin send_byte(8'h13); send_byte(op); send_byte(lba[7:0]); send_byte(lba[15:8]); send_byte(lba[23:16]); send_byte(lba[31:24]);
              send_byte(n[7:0]); send_byte(n[15:8]); send_byte(n[23:16]); send_byte(n[31:24]); end
    endtask
    reg [7:0] rbuf [0:8191]; integer rn = 0; reg [7:0] rb; integer i;
    always @(negedge txd) begin
        #(bit_ps * 1.5);
        for (i = 0; i < 8; i = i + 1) begin rb[i] = txd; #(bit_ps); end
        rbuf[rn] = rb; rn = rn + 1;
    end
    function [31:0] crc8b(input [31:0] c0, input [7:0] d);
        integer k; reg [31:0] c;
        begin c = c0 ^ {24'd0, d}; for (k = 0; k < 8; k = k + 1) c = c[0] ? ((c >> 1) ^ 32'hEDB88320) : (c >> 1); crc8b = c; end
    endfunction
    function [31:0] le32(input integer at); le32 = {rbuf[at + 3], rbuf[at + 2], rbuf[at + 1], rbuf[at]}; endfunction
    integer errors = 0, k, b0;
    reg [31:0] c;
    initial begin
        #2_000_000_000;
        send_byte("h"); send_byte("i"); send_byte(8'h0A);
        // init
        rn = 0; send_cmd("I", 0, 0);
        wait (rn == 9); #1_000_000;
        $display("I: %h %s status %0d ocr %h hc %0d r1 %h", rbuf[0], rbuf[1], rbuf[2], le32(3), rbuf[7], rbuf[8]);
        if (rbuf[0] !== 8'hA5 || rbuf[2] !== 0 || le32(3) !== 32'hC0FF8000 || rbuf[7] !== 1) errors = errors + 1;
        // read 3 sectors to the BL616
        rn = 0; send_cmd("R", 1000, 3);
        wait (rn == 3 * 512 + 7); #1_000_000;
        c = 32'hFFFFFFFF; b0 = 0;
        for (k = 0; k < 3 * 512; k = k + 1) begin
            if (rbuf[2 + k] !== pat(1000 + k / 512, k % 512)) b0 = b0 + 1;
            c = crc8b(c, rbuf[2 + k]);
        end
        $display("R: %h %s, %0d wrong bytes, status %0d, crc %h (own %h)", rbuf[0], rbuf[1], b0, rbuf[2 + 1536], le32(3 + 1536), ~c);
        if (rbuf[0] !== 8'hA5 || b0 != 0 || rbuf[2 + 1536] !== 0 || le32(3 + 1536) !== ~c) errors = errors + 1;
        // speed: 8 sectors, then 4 more with the CRC continued
        rn = 0; send_cmd("T", 2000, 8);
        wait (rn == 15); #1_000_000;
        c = 32'hFFFFFFFF; for (k = 0; k < 8 * 512; k = k + 1) c = crc8b(c, pat(2000 + k / 512, k % 512));
        $display("T: status %0d crc %h (own %h) clocks %0d bytes %0d", rbuf[2], le32(3), ~c, le32(7), le32(11));
        if (rbuf[2] !== 0 || le32(3) !== ~c || le32(11) !== 4096) errors = errors + 1;
        rn = 0; send_cmd("t", 2008, 4);
        wait (rn == 15); #1_000_000;
        for (k = 0; k < 4 * 512; k = k + 1) c = crc8b(c, pat(2008 + k / 512, k % 512));
        $display("t: status %0d crc %h (own %h) clocks %0d bytes %0d", rbuf[2], le32(3), ~c, le32(7), le32(11));
        if (rbuf[2] !== 0 || le32(3) !== ~c || le32(11) !== 2048) errors = errors + 1;
        // one sector with CMD17
        rn = 0; send_cmd("R", 7, 1);
        wait (rn == 512 + 7); #1_000_000;
        b0 = 0; for (k = 0; k < 512; k = k + 1) if (rbuf[2 + k] !== pat(7, k)) b0 = b0 + 1;
        $display("R1: %0d wrong bytes, status %0d", b0, rbuf[514]);
        if (b0 != 0 || rbuf[514] !== 0) errors = errors + 1;
        for (b0 = 0; b0 < 2; b0 = b0 + 1) begin
            $write("screen %0d: |", b0); for (k = 0; k < 80; k = k + 1) $write("%s", dut.u_term.ram[b0 * 80 + k]); $display("|");
        end
        if (dut.u_term.ram[80] !== "h" || dut.u_term.ram[0] !== "F") errors = errors + 1;
        $display("%s (%0d errors)", errors ? "FAIL" : "PASS", errors);
        $finish;
    end
    initial begin #400_000_000_000; $display("FAIL: timeout (rn %0d, state %0d / %0d)", rn, dut.as, dut.u_sd.s); $finish; end
endmodule
