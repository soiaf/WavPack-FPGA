// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// sd_card_model.v -- a microSD card in SPI mode for simulation (sd_spi.v / sd_ref.v tests). BSD, like common/.
// SDHC (block addresses): CMD0, CMD8 (echo), CMD55 + ACMD41 (busy for INIT_BUSY tries), CMD58 (OCR C0FF8000), CMD17, CMD18 +
// CMD12 (a junk byte, R1, busy bytes). Data blocks come from a disk image (+disk=FILE: one byte per line, hex, from sector 0;
// sectors past it read as zero), after 0..TOKEN_WAIT FF bytes (pseudo-random) before the data token.
// Fault injection: +sd_fail=N: the Nth data token actually sent (counting from 1; blocks queued ahead and cut short by CMD12
// do not count) is replaced by an error token (0x08: out of range) and the read stops there, once; the controller must
// initialise the card again and carry on. Counters for the testbench: blocks (tokens sent), errors_sent, inits.
// MISO changes on SCK falling edges (and when CS falls), as a card does; MISO is high while CS is high.
module sd_card_model #(
    parameter integer DISK_BYTES = 4194304,
    parameter integer INIT_BUSY  = 3,
    parameter integer TOKEN_WAIT = 12
) (
    input  wire sck,
    input  wire mosi,
    input  wire cs,
    output reg  miso
);
    reg [7:0]  disk [0:DISK_BYTES-1];
    reg [8*512-1:0] fn;
    integer    fail_at = 0, blocks = 0, errors_sent = 0, inits = 0, seed = 7;
    integer    k0;
    initial begin
        miso = 1'b1;
        for (k0 = 0; k0 < DISK_BYTES; k0 = k0 + 1) disk[k0] = 8'h00;
        if ($value$plusargs("disk=%s", fn)) $readmemh(fn, disk);
        if (!$value$plusargs("sd_fail=%d", fail_at)) fail_at = 0;
    end
    reg [7:0]  inb = 8'hFF; integer bits = 0;
    reg [47:0] cmd = 0; integer nb = 0;
    reg [7:0]  q [0:4095]; reg qtok [0:4095]; integer qh = 0, qt = 0;    // qtok: this byte is a data token
    reg [7:0]  ob = 8'hFF; integer obit = 8;
    integer    acmd_left = INIT_BUSY, streaming = 0, sblk = 0, k, w;
    task push(input [7:0] v); begin q[qt % 4096] = v; qtok[qt % 4096] = 1'b0; qt = qt + 1; end endtask
    task push_block(input integer blk);
        begin
            w = $unsigned($random(seed)) % (TOKEN_WAIT + 1);
            for (k = 0; k < w; k = k + 1) push(8'hFF);
            push(8'hFE); qtok[(qt - 1) % 4096] = 1'b1;
            for (k = 0; k < 512; k = k + 1) push((blk * 512 + k < DISK_BYTES) ? disk[blk * 512 + k] : 8'h00);
            push(8'h5A); push(8'hA5);                                  // CRC (not checked in SPI mode)
        end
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
                        6'd0:  begin qh = qt; streaming = 0; push(8'hFF); push(8'h01); acmd_left = INIT_BUSY; inits = inits + 1; end
                        6'd8:  begin push(8'hFF); push(8'h01); push(8'h00); push(8'h00); push(8'h01); push(cmd[15:8]); end
                        6'd55: begin push(8'hFF); push(8'h01); end
                        6'd41: begin push(8'hFF); if (acmd_left > 0) begin acmd_left = acmd_left - 1; push(8'h01); end else push(8'h00); end
                        6'd58: begin push(8'hFF); push(8'h00); push(8'hC0); push(8'hFF); push(8'h80); push(8'h00); end
                        6'd17: begin push(8'hFF); push(8'h00); push_block(cmd[39:8]); end
                        6'd18: begin push(8'hFF); push(8'h00); streaming = 1; sblk = cmd[39:8]; push_block(sblk); sblk = sblk + 1; end
                        6'd12: begin streaming = 0; qh = qt; push(8'hC3); push(8'h00); push(8'h00); push(8'h00); push(8'hFF); end
                        default: begin push(8'hFF); push(8'h04); end
                    endcase
                end
            end
        end
    end
    task next_byte;
        begin
            if (qh == qt && streaming) begin push_block(sblk); sblk = sblk + 1; end
            if (qh != qt) begin
                ob = q[qh % 4096];
                if (qtok[qh % 4096]) begin
                    blocks = blocks + 1;
                    if (blocks == fail_at) begin ob = 8'h08; errors_sent = errors_sent + 1; streaming = 0; qt = qh + 1; end
                end
                qh = qh + 1;
            end else ob = 8'hFF;
        end
    endtask
    always @(negedge sck) if (!cs) begin
        if (obit == 8) begin next_byte; obit = 0; end
        miso <= #3 ob[7 - obit]; obit = obit + 1;
    end
    always @(negedge cs) begin bits = 0; nb = 0; next_byte; miso <= ob[7]; obit = 1; end
    always @(posedge cs) begin bits = 0; nb = 0; streaming = 0; qh = qt; miso <= 1'b1; end
endmodule
