// SPDX-License-Identifier: BSD-3-Clause
// i2s_rx.v -- the player's I2S taken back into samples, for the framework's AUDIO_L / AUDIO_R. The same receiver as
// tang/bl616_link/hdmi_tx.v's i2s_rx (that file also holds Gowin serialisers, so it is not part of this build). BSD.
module i2s_rx (
    input  wire        clk,
    input  wire        bck,              // made in this clock domain, at most clk / 4
    input  wire        lrck,             // 0 = left; standard I2S: the MSB one bit clock after LRCK changes
    input  wire        din,
    output reg  [47:0] lr = 48'd0,       // {left[23:0], right[23:0]}: the top 24 bits of each 32-bit slot; steady between toggles
    output reg         tgl = 1'b0        // toggles when lr has a new frame
);
    reg        bck_d = 1'b0, lr_d = 1'b0;
    reg [31:0] sh = 32'd0;
    reg [23:0] lh = 24'd0;
    always @(posedge clk) begin
        bck_d <= bck;
        if (bck && !bck_d) begin
            sh <= {sh[30:0], din};
            lr_d <= lrck;
            if (lrck != lr_d) begin                      // this bit is the LSB of the word just ended: {sh, din} is the slot
                if (lrck) lh <= sh[30:7];                // left ended
                else begin lr <= {lh, sh[30:7]}; tgl <= ~tgl; end
            end
        end
    end
endmodule
