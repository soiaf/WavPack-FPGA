// SPDX-License-Identifier: BSD-3-Clause
// i2s_tx_ce.v
//
// i2s_tx.v (proven on the tone-test bitstream) plus ONE addition: a clock
// enable `ce`. Everything advances only on clocks where ce=1, so the
// transmitter behaves exactly like i2s_tx.v running on a clock of f(clk)/N
// when ce is a 1-in-N pulse train. That lets one fixed audio master clock
// (for example 24.58 MHz) serve several sample rates: Fs = f(clk) / (256 * N).
//
// With ce tied to 1 this module is cycle-for-cycle identical to i2s_tx.v.
// The sample hand-off: `sample_req` is a one-clock
// pulse (qualified by ce); `left`/`right` are captured on the clock
// edge where it is high, so the source must show valid data during that
// clock (show-ahead).

module i2s_tx_ce (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ce,
    input  wire [31:0] left,
    input  wire [31:0] right,
    output wire        sample_req,
    output reg         bck,
    output reg         lrck,
    output reg         sdata
);

    reg  [7:0]  cnt;
    reg  [63:0] frame;
    wire [5:0]  p         = cnt[7:2];
    wire        bit_start = (cnt[1:0] == 2'b00);
    wire [5:0]  idx       = 6'd0 - p;

    assign sample_req = ce && bit_start && (p == 6'd0);

    always @(posedge clk) begin
        if (!rst_n) begin
            cnt   <= 8'd0;
            frame <= 64'd0;
            bck   <= 1'b0;
            lrck  <= 1'b0;
            sdata <= 1'b0;
        end else if (ce) begin
            cnt <= cnt + 8'd1;
            bck <= cnt[1];
            if (bit_start) begin
                lrck  <= p[5];
                sdata <= frame[idx];
                if (p == 6'd0)
                    frame <= {left, right};
            end
        end
    end

endmodule
