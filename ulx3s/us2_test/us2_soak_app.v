// SPDX-License-Identifier: BSD-3-Clause
// us2_soak_app.v -- the board side of the US2 link test (ulx3s/us2_test/us2_soak.c is the PC side).
//
// Byte stream from the USB core (host -> board, "out") and to it (board -> host, "in"), both valid / ready, one clock domain.
// Commands are 8 bytes: 'U' '2' CMD 0 LEN[4] (little-endian byte count). Bytes outside a command are dropped until 'U' '2'.
//   'I'  identify: replies 16 bytes  "US2SOAK1", version (4 bytes), 0 (4 bytes)
//   'D'  downlink: receives LEN bytes and checks them against the test sequence, then replies 16 bytes
//        'U' '2' 'R' 'D', bytes received, bytes wrong, clocks (48 MHz) from the first byte to the last (all little-endian)
//   'U'  uplink:   sends LEN bytes of the test sequence
//   'E'  echo:     sends back each of the next LEN bytes
// Test sequence: x = SEED; for every byte: x = xorshift32(x) (<<13, >>17, <<5); byte = x[7:0]. Restarted by every 'D' / 'U'.
module us2_soak_app #(
    parameter [31:0] SEED    = 32'h2545F491,
    parameter [31:0] VERSION = 32'd1
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] out_data,     // from the host
    input  wire       out_valid,
    output reg        out_ready,
    output reg  [7:0] in_data,      // to the host
    output reg        in_valid,
    input  wire       in_ready,
    output reg        err_sticky,   // a 'D' command saw a wrong byte (cleared by the next 'D')
    output wire       activity,     // toggles every 65,536 data bytes
    output wire       idle          // waiting for a command
);
    localparam S_CMD = 3'd0, S_DOWN = 3'd1, S_UP = 3'd2, S_ECHO = 3'd3, S_REPLY = 3'd4;
    reg [2:0]   st;
    reg [55:0]  cmdb;               // the first 7 command bytes, byte 0 in [7:0]
    reg [2:0]   ci;                 // command bytes collected
    reg [31:0]  left, cnt, errs, clks;
    reg         clk_run;
    reg [31:0]  x;
    reg [127:0] rep;                // reply, byte 0 in [7:0]
    reg [4:0]   ri;
    reg [7:0]   eb;
    reg         ev;
    reg [16:0]  act;

    function [31:0] xs(input [31:0] v);
        reg [31:0] t;
        begin t = v ^ (v << 13); t = t ^ (t >> 17); xs = t ^ (t << 5); end
    endfunction
    wire [31:0] xn = xs(x);

    assign activity = act[16];
    assign idle     = (st == S_CMD);

    wire [63:0] cmd_full = {out_data, cmdb};
    wire [7:0]  cmd_op   = cmd_full[23:16];
    wire [31:0] cmd_len  = cmd_full[63:32];

    always @(*) begin
        out_ready = 1'b0; in_valid = 1'b0; in_data = 8'd0;
        case (st)
            S_CMD:   out_ready = 1'b1;
            S_DOWN:  out_ready = 1'b1;
            S_UP:    begin in_valid = 1'b1; in_data = xn[7:0]; end
            S_ECHO:  begin out_ready = !ev; in_valid = ev; in_data = eb; end
            S_REPLY: begin in_valid = 1'b1; in_data = rep[7:0]; end
            default: ;
        endcase
    end

    wire take = out_valid & out_ready;
    wire give = in_valid & in_ready;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_CMD; cmdb <= 56'd0; ci <= 3'd0; left <= 32'd0; cnt <= 32'd0; errs <= 32'd0; clks <= 32'd0; clk_run <= 1'b0;
            x <= SEED; rep <= 128'd0; ri <= 5'd0; eb <= 8'd0; ev <= 1'b0; act <= 17'd0; err_sticky <= 1'b0;
        end else begin
            if ((take && st != S_CMD) || (give && st != S_REPLY)) act <= act + 1'b1;
            case (st)
                S_CMD: if (take) begin
                    if (ci == 3'd0) begin
                        if (out_data == "U") begin cmdb[7:0] <= out_data; ci <= 3'd1; end
                    end else if (ci == 3'd1) begin
                        if (out_data == "2") begin cmdb[15:8] <= out_data; ci <= 3'd2; end
                        else if (out_data != "U") ci <= 3'd0;
                    end else if (ci != 3'd7) begin
                        cmdb[8*ci +: 8] <= out_data; ci <= ci + 1'b1;
                    end else begin
                        ci <= 3'd0;
                        case (cmd_op)
                            "I": begin rep <= {32'd0, VERSION, "1KAOS2SU"}; ri <= 5'd16; st <= S_REPLY; end
                            "D": begin
                                left <= cmd_len; cnt <= 32'd0; errs <= 32'd0; clks <= 32'd0; clk_run <= 1'b0; x <= SEED;
                                err_sticky <= 1'b0;
                                if (cmd_len == 32'd0) begin rep <= {32'd0, 32'd0, 32'd0, "DR2U"}; ri <= 5'd16; st <= S_REPLY; end
                                else st <= S_DOWN;
                            end
                            "U": begin left <= cmd_len; x <= SEED; if (cmd_len != 32'd0) st <= S_UP; end
                            "E": begin left <= cmd_len; ev <= 1'b0; if (cmd_len != 32'd0) st <= S_ECHO; end
                            default: ;
                        endcase
                    end
                end
                S_DOWN: begin
                    if (clk_run && clks != 32'hFFFF_FFFF) clks <= clks + 1'b1;
                    if (take) begin
                        clk_run <= 1'b1;
                        x <= xn; cnt <= cnt + 1'b1; left <= left - 1'b1;
                        if (out_data != xn[7:0]) begin errs <= errs + 1'b1; err_sticky <= 1'b1; end
                        if (left == 32'd1) begin
                            rep <= {clks + (clk_run ? 32'd1 : 32'd0), errs + ((out_data != xn[7:0]) ? 32'd1 : 32'd0), cnt + 32'd1, "DR2U"};
                            ri <= 5'd16; st <= S_REPLY;
                        end
                    end
                end
                S_UP: if (give) begin
                    x <= xn; left <= left - 1'b1;
                    if (left == 32'd1) st <= S_CMD;
                end
                S_ECHO: begin
                    if (take) begin eb <= out_data; ev <= 1'b1; end
                    if (give) begin
                        ev <= 1'b0; left <= left - 1'b1;
                        if (left == 32'd1) st <= S_CMD;
                    end
                end
                S_REPLY: if (give) begin
                    rep <= {8'd0, rep[127:8]}; ri <= ri - 1'b1;
                    if (ri == 5'd1) st <= S_CMD;
                end
                default: st <= S_CMD;
            endcase
        end
    end
endmodule
