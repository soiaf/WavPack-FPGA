// SPDX-License-Identifier: BSD-3-Clause
// gbpk_i2s_rx.v   Game Bub pack core: takes the player's own I2S output apart again (audio clock domain). BSD.
// m5_core's sink (audio_sink5.v, i2s_tx_ce.v) puts out standard I2S with 32-bit slots, everything a register in clk_aud's
// domain (BCLK too), so the bits are taken at BCLK's rising edges as seen in that domain. Each frame (left, right) comes out as
// one pulse with the top 24 bits of each slot (the player's samples are left-justified, at most 24 bits).
module gbpk_i2s_rx (
    input  wire        clk,                // clk_aud
    input  wire        rst_n,
    input  wire        bck,
    input  wire        lrck,
    input  wire        sdata,
    output reg         valid,
    output reg  [23:0] left,
    output reg  [23:0] right
);
    reg        bck_d, prev_lr;
    reg [31:0] sh, cap_l;
    reg [5:0]  nb;
    wire [31:0] shn = {sh[30:0], sdata};
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bck_d <= 1'b0; prev_lr <= 1'b0; sh <= 32'd0; cap_l <= 32'd0; nb <= 6'd0; valid <= 1'b0; left <= 24'd0; right <= 24'd0;
        end else begin
            valid <= 1'b0; bck_d <= bck;
            if (bck && !bck_d) begin
                sh <= shn;
                if (lrck != prev_lr) begin
                    // the bit at the LRCK change is the previous slot's last (I2S's one-bit delay)
                    if (nb == 6'd31) begin
                        if (!prev_lr) cap_l <= shn;
                        else begin valid <= 1'b1; left <= cap_l[31:8]; right <= shn[31:8]; end
                    end
                    nb <= 6'd0; prev_lr <= lrck;
                end else nb <= (nb == 6'd63) ? nb : nb + 6'd1;
            end
        end
    end
endmodule
