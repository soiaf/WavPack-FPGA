// SPDX-License-Identifier: BSD-3-Clause
// sd_spi.v -- microSD card reader in SPI mode for the FPGA (the Tang Console, where the card stays on the FPGA's side of its
// switch whatever the BL616 does: tang/bl616_link/README.md, tests 3 and 3b; sd_ref.v uses it in the player). Read only.
// BSD, like common/.
// SPI mode 0: CS = D3, SCK = CLK, MOSI = CMD, MISO = D0. SD v1 (byte addresses) and v2 SDSC / SDHC / SDXC (block addresses).
//  * op 0 (init): 80 clocks with CS high at ~400 kHz, CMD0, CMD8, ACMD41 until ready (up to ~2.9 s), CMD58 (OCR, card
//    capacity), CMD16 512 for v1 cards; then the fast clock.
//  * op 1 (read): `count` 512-byte blocks from block `lba` (CMD17 for one, CMD18 + CMD12 for more). The bytes come out on
//    dout / dvalid; the reader waits (with the clock stopped between bytes, as SPI allows) while dready is low, so any
//    consumer speed works. The 2 CRC bytes after each block are dropped.
// status at done: 0 ok; 1 CMD0 no idle answer; 2 CMD8 echo wrong; 3 ACMD41 timeout; 4 CMD58 failed; 5 CMD16 failed;
// 6 read command refused (R1 in r1); 7 data error token; 8 no data token (timeout); 9 CMD12 / busy timeout; 10 not initialised.
// After an error the card should be initialised again.
module sd_spi #(
    parameter [7:0] SLOW_HALF = 8'd150,    // clocks per half SCK period while initialising (120 MHz: 400 kHz)
    parameter [7:0] FAST_HALF = 8'd4       // ... afterwards (120 MHz: 15 MHz)
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        go,                 // one clock, when !busy
    input  wire        op,                 // 0 init, 1 read
    input  wire [31:0] lba,
    input  wire [31:0] count,              // read: blocks (>= 1)
    output wire        busy,
    output reg         done = 1'b0,        // one clock
    output reg  [3:0]  status = 4'd0,
    output reg  [7:0]  r1 = 8'hFF,         // the last command's R1
    output reg  [31:0] ocr = 32'd0,
    output reg         ready = 1'b0,       // initialised
    output reg         hc = 1'b0,          // block addressing (SDHC / SDXC)
    output reg         v2 = 1'b0,
    output reg  [7:0]  dout = 8'd0,
    output reg         dvalid = 1'b0,
    input  wire        dready,
    output reg         sd_sck = 1'b0,
    output reg         sd_mosi = 1'b1,
    output reg         sd_cs = 1'b1,
    input  wire        sd_miso
);
    (* ASYNC_REG = "TRUE" *) reg [1:0] ms = 2'b11;
    always @(posedge clk) ms <= {ms[0], sd_miso};
    wire miso = ms[1];

    // ---------------- byte engine ----------------
    // MOSI changes with SCK falling; MISO is sampled as SCK falls (its synchronised copy shows the line ~2 clocks earlier,
    // late in the high half: the card changes it only after the falling edge).
    reg  [7:0] half = SLOW_HALF;
    reg  [7:0] hc_n = 8'd0;
    reg  [3:0] bn = 4'd0;                  // bits left (0: idle)
    reg  [7:0] tx = 8'hFF, rx = 8'hFF;
    reg        bgo = 1'b0;
    reg  [7:0] bval = 8'hFF;
    wire       bidle = (bn == 4'd0) && !bgo;
    always @(posedge clk) begin
        if (rst) begin bn <= 4'd0; sd_sck <= 1'b0; end
        else if (bgo) begin tx <= {bval[6:0], 1'b1}; sd_mosi <= bval[7]; bn <= 4'd8; hc_n <= half; sd_sck <= 1'b0; end
        else if (bn != 4'd0) begin
            if (hc_n != 8'd1) hc_n <= hc_n - 8'd1;
            else begin
                hc_n <= half;
                if (!sd_sck) sd_sck <= 1'b1;
                else begin
                    sd_sck <= 1'b0; rx <= {rx[6:0], miso}; bn <= bn - 4'd1;
                    if (bn != 4'd1) begin sd_mosi <= tx[7]; tx <= {tx[6:0], 1'b1}; end
                end
            end
        end
    end

    // ---------------- command sequencer ----------------
    localparam [4:0] S_IDLE = 5'd0, S_WAKE = 5'd1, S_CMD = 5'd2, S_R1 = 5'd3, S_RX = 5'd4, S_NEXT = 5'd5, S_R1C = 5'd6,
                     S_TOK = 5'd7, S_DATA = 5'd8, S_OUT = 5'd9, S_CRC = 5'd10, S_STOP = 5'd11, S_BUSY = 5'd12,
                     S_END = 5'd13, S_WAIT = 5'd14, S_CSUP = 5'd15;
    reg  [4:0]  s = S_IDLE;
    reg  [4:0]  wret = S_IDLE;             // where S_WAIT goes once the byte is done
    reg  [4:0]  cret = S_IDLE;             // where a command goes once its answer is in
    reg  [3:0]  step = 4'd0;               // which command of the sequence
    reg  [5:0]  cidx = 6'd0;
    reg  [31:0] carg = 32'd0;
    reg  [7:0]  ccrc = 8'h01;
    reg  [2:0]  cb = 3'd0;                 // command byte 0..5
    reg  [3:0]  poll = 4'd0;
    reg  [2:0]  nx = 3'd0, nxl = 3'd0;     // extra R3 / R7 bytes to collect
    reg  [31:0] xr = 32'd0;
    reg  [19:0] tmo = 20'd0;
    reg  [12:0] tries = 13'd0;
    reg  [9:0]  bc = 10'd0;                // byte within the block
    reg  [31:0] left = 32'd0;
    reg         multi = 1'b0;
    assign busy = (s != S_IDLE) || go;
    // a command (index, argument, CRC byte, extra answer bytes); then cret after its R1 (and the extra bytes, in xr)
    task cmd(input [5:0] i, input [31:0] a, input [7:0] c, input [2:0] n, input [4:0] ret);
        begin cidx <= i; carg <= a; ccrc <= c; nxl <= n; cb <= 3'd0; cret <= ret; s <= S_CMD; end
    endtask
    task byte_out(input [7:0] v, input [4:0] next); begin bval <= v; bgo <= 1'b1; wret <= next; s <= S_WAIT; end endtask
    task finish(input [3:0] st); begin status <= st; s <= S_END; end endtask

    always @(posedge clk) begin
        bgo <= 1'b0; done <= 1'b0;
        if (rst) begin s <= S_IDLE; sd_cs <= 1'b1; dvalid <= 1'b0; ready <= 1'b0; half <= SLOW_HALF; end
        else case (s)
            S_IDLE: if (go) begin
                if (!op) begin
                    ready <= 1'b0; half <= SLOW_HALF; sd_cs <= 1'b1; poll <= 4'd0;
                    byte_out(8'hFF, S_WAKE);
                end else if (!ready) begin status <= 4'd10; done <= 1'b1; end
                else begin
                    left <= count; multi <= (count != 32'd1); step <= 4'd8; sd_cs <= 1'b0;
                    cmd((count != 32'd1) ? 6'd18 : 6'd17, hc ? lba : {lba[22:0], 9'd0}, 8'hFF, 3'd0, S_NEXT);
                end
            end
            S_WAIT: if (!bgo && bn == 4'd0) s <= wret;
            // 10 bytes of FF with CS high (80 clocks), then CMD0
            S_WAKE: if (poll == 4'd9) begin tries <= 13'd0; step <= 4'd0; sd_cs <= 1'b0; cmd(6'd0, 32'd0, 8'h95, 3'd0, S_NEXT); end
                    else begin poll <= poll + 4'd1; byte_out(8'hFF, S_WAKE); end
            S_CMD: begin
                case (cb)
                    3'd0: bval <= {2'b01, cidx};
                    3'd1: bval <= carg[31:24];
                    3'd2: bval <= carg[23:16];
                    3'd3: bval <= carg[15:8];
                    3'd4: bval <= carg[7:0];
                    default: bval <= ccrc;
                endcase
                bgo <= 1'b1; s <= S_WAIT; poll <= 4'd0;
                if (cb == 3'd5) begin cb <= 3'd0; wret <= (cidx == 6'd12) ? S_STOP : S_R1; end
                else begin cb <= cb + 3'd1; wret <= S_CMD; end
            end
            S_STOP: byte_out(8'hFF, S_R1);                           // CMD12's stuff byte
            S_R1: byte_out(8'hFF, S_R1C);
            S_R1C: begin
                if (!rx[7]) begin r1 <= rx; xr <= 32'd0; nx <= nxl; if (nxl != 3'd0) byte_out(8'hFF, S_RX); else s <= cret; end
                else if (poll == 4'd9) begin r1 <= 8'hFF; s <= cret; end      // no answer: R1 = FF
                else begin poll <= poll + 4'd1; s <= S_R1; end
            end
            S_RX: begin xr <= {xr[23:0], rx}; nx <= nx - 3'd1; if (nx == 3'd1) s <= cret; else byte_out(8'hFF, S_RX); end
            S_CSUP: begin sd_cs <= 1'b1; step <= step + 4'd1; byte_out(8'hFF, S_NEXT); end   // CS high + 8 clocks between commands
            // ---- what to do after each command (step) ----
            S_NEXT: case (step)
                4'd0: if (r1 != 8'h01) begin
                          if (tries == 13'd9) finish(4'd1);
                          else begin tries <= tries + 13'd1; sd_cs <= 1'b0; cmd(6'd0, 32'd0, 8'h95, 3'd0, S_NEXT); end
                      end else s <= S_CSUP;                                           // -> step 1
                4'd1: begin sd_cs <= 1'b0; step <= 4'd2; cmd(6'd8, 32'h000001AA, 8'h87, 3'd4, S_NEXT); end
                4'd2: begin
                    tries <= 13'd0;
                    if (r1 == 8'h01) begin if (xr[11:0] != 12'h1AA) finish(4'd2); else begin v2 <= 1'b1; s <= S_CSUP; end end
                    else begin v2 <= 1'b0; s <= S_CSUP; end                          // illegal command: SD v1; -> step 3
                end
                4'd3: begin sd_cs <= 1'b0; step <= 4'd4; cmd(6'd55, 32'd0, 8'h65, 3'd0, S_NEXT); end
                4'd4: begin step <= 4'd5; cmd(6'd41, v2 ? 32'h40000000 : 32'd0, 8'h77, 3'd0, S_NEXT); end
                4'd5: if (r1 == 8'h00) s <= S_CSUP;                                   // -> step 6
                      else if (tries == 13'd8000) finish(4'd3);          // ~2.9 s (a card just powered can need over 1 s)
                      else begin tries <= tries + 13'd1; step <= 4'd3; sd_cs <= 1'b1; byte_out(8'hFF, S_NEXT); end
                4'd6: begin
                    sd_cs <= 1'b0; step <= 4'd7;
                    if (v2) cmd(6'd58, 32'd0, 8'hFD, 3'd4, S_NEXT); else cmd(6'd16, 32'd512, 8'h15, 3'd0, S_NEXT);
                end
                4'd7: begin
                    if (r1 != 8'h00) finish(v2 ? 4'd4 : 4'd5);
                    else begin ocr <= v2 ? xr : 32'd0; hc <= v2 && xr[30]; ready <= 1'b1; half <= FAST_HALF; finish(4'd0); end
                end
                // ---- read: after CMD17 / CMD18 ----
                4'd8: if (r1 != 8'h00) begin ready <= 1'b0; finish(4'd6); end
                      else begin tmo <= 20'd0; byte_out(8'hFF, S_TOK); end
                default: finish(4'd0);
            endcase
            S_TOK: begin                                              // wait for the data token (FE)
                if (rx == 8'hFE) begin bc <= 10'd0; byte_out(8'hFF, S_DATA); end
                else if (rx != 8'hFF) begin ready <= 1'b0; finish(4'd7); end
                else if (tmo == 20'd200000) begin ready <= 1'b0; finish(4'd8); end
                else begin tmo <= tmo + 20'd1; byte_out(8'hFF, S_TOK); end
            end
            S_DATA: begin dout <= rx; dvalid <= 1'b1; s <= S_OUT; end
            S_OUT: if (dready) begin
                dvalid <= 1'b0;
                if (bc == 10'd511) begin bc <= 10'd0; byte_out(8'hFF, S_CRC); end
                else begin bc <= bc + 10'd1; byte_out(8'hFF, S_DATA); end
            end
            S_CRC: begin                                              // the second CRC byte, then the next block or the end
                if (bc == 10'd0) begin bc <= 10'd1; byte_out(8'hFF, S_CRC); end
                else if (left != 32'd1) begin left <= left - 32'd1; tmo <= 20'd0; byte_out(8'hFF, S_TOK); end
                else if (multi) begin tmo <= 20'd0; cmd(6'd12, 32'd0, 8'h61, 3'd0, S_BUSY); end
                else begin sd_cs <= 1'b1; status <= 4'd0; byte_out(8'hFF, S_END); end
            end
            S_BUSY: begin                                             // after CMD12: until the card stops holding MISO low
                if (tmo != 20'd0 && rx == 8'hFF) begin sd_cs <= 1'b1; status <= 4'd0; byte_out(8'hFF, S_END); end
                else if (tmo == 20'd200000) begin ready <= 1'b0; sd_cs <= 1'b1; finish(4'd9); end
                else begin tmo <= tmo + 20'd1; byte_out(8'hFF, S_BUSY); end
            end
            S_END: begin sd_cs <= 1'b1; done <= 1'b1; s <= S_IDLE; end
            default: s <= S_IDLE;
        endcase
    end
endmodule
