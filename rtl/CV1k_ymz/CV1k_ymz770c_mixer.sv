// SPDX-License-Identifier: GPL-3.0-or-later
`default_nettype none

// MAME-compatible CV1k stereo mixer.  Per-voice volume2 and pan have already
// been applied by the shared decoder at the AMM block boundary.
module CV1k_ymz770c_mixer (
    input  wire          i_clk,
    input  wire          i_rst_n,
    input  wire          i_ce,
    input  wire          i_sample_tick,
    input  wire [143:0]  i_voice_l,
    input  wire [143:0]  i_voice_r,
    input  wire          i_mute,
    input  wire [7:0]    i_master_volume,
    input  wire [2:0]    i_boost,
    input  wire [2:0]    i_clip,
    output logic signed [15:0] o_pcm_l,
    output logic signed [15:0] o_pcm_r,
    output logic         o_pcm_valid
);
    logic sample_tick_q;
    logic signed [20:0] sum_l, sum_r;
    logic signed [29:0] scaled_l, scaled_r;
    logic signed [29:0] limited_l, limited_r;
    integer ch;

    function automatic signed [29:0] CV1k_limit(
        input signed [29:0] value,
        input logic [2:0] clip
    );
        logic signed [29:0] maximum;
        begin
            case (clip)
            3'd1: maximum = 30'sd32767;
            3'd2: maximum = 30'sd28672;
            3'd3: maximum = 30'sd24576;
            default: maximum = 30'sd536870911;
            endcase
            if (value > maximum)
                CV1k_limit = maximum;
            else if (value < -maximum-1)
                CV1k_limit = -maximum-1;
            else
                CV1k_limit = value;
        end
    endfunction

    function automatic signed [15:0] CV1k_saturate16(
        input signed [29:0] value
    );
        begin
            if (value > 32767)
                CV1k_saturate16 = 16'sh7fff;
            else if (value < -32768)
                CV1k_saturate16 = -16'sd32768;
            else
                CV1k_saturate16 = value[15:0];
        end
    endfunction

    always_comb begin
        sum_l = 21'sd0;
        sum_r = 21'sd0;
        for (ch = 0; ch < 8; ch = ch + 1) begin
            sum_l = sum_l + {{3{i_voice_l[18*ch+17]}},
                              i_voice_l[18*ch +: 18]};
            sum_r = sum_r + {{3{i_voice_r[18*ch+17]}},
                              i_voice_r[18*ch +: 18]};
        end
        scaled_l = ($signed(sum_l) * $signed({1'b0, i_master_volume})) >>>
                   (3'd7 - i_boost);
        scaled_r = ($signed(sum_r) * $signed({1'b0, i_master_volume})) >>>
                   (3'd7 - i_boost);
        limited_l = i_mute ? 30'sd0 : CV1k_limit(scaled_l, i_clip);
        limited_r = i_mute ? 30'sd0 : CV1k_limit(scaled_r, i_clip);
    end

    always_ff @(posedge i_clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            sample_tick_q <= 1'b0;
            o_pcm_l <= 16'sd0;
            o_pcm_r <= 16'sd0;
            o_pcm_valid <= 1'b0;
        end else if (i_ce) begin
            sample_tick_q <= i_sample_tick;
            o_pcm_valid <= sample_tick_q;
            if (sample_tick_q) begin
                o_pcm_l <= CV1k_saturate16(limited_l);
                o_pcm_r <= CV1k_saturate16(limited_r);
            end
        end
    end
endmodule

`default_nettype wire
