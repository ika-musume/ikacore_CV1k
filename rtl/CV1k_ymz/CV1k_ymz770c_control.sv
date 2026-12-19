// SPDX-License-Identifier: GPL-3.0-or-later
`default_nettype none

// Register and eight-way sequencer model following the pinned MAME YMZ770C
// implementation.  Simple Access and undocumented trigger behavior are not
// used by CV1k and are deliberately absent.
module CV1k_ymz770c_control (
    input  wire         i_clk,
    input  wire         i_rst_n,
    input  wire         i_ce,
    input  wire         i_ready,
    input  wire         i_sample_tick,

    input  wire         i_host_valid,
    output wire         o_host_ready,
    input  wire         i_host_ad,
    input  wire [7:0]   i_host_data,

    // Presented a cycle early so the frontend's synchronous read lands with
    // SQ_META: the entry register lives in the meta RAM's address port.
    output wire [8:0]   o_meta_entry,
    input  wire [31:0]  i_meta_data,

    output logic        o_seq_stream_set,
    output logic [3:0]  o_seq_stream_set_id,
    output logic [22:0] o_seq_stream_set_addr,
    output logic        o_seq_stream_disable,
    output logic [3:0]  o_seq_stream_disable_id,
    output logic        o_seq_read,
    output wire [3:0]   o_seq_read_id,
    input  wire         i_seq_read_ready,
    input  wire         i_seq_read_valid,
    input  wire [7:0]   i_seq_read_data,

    output logic [7:0]  o_voice_start,
    output logic [7:0]  o_voice_stop,
    input  wire [7:0]   i_voice_done,
    output logic [63:0] o_phrase,
    output logic [63:0] o_volume2,
    output logic [63:0] o_pan,
    output logic [7:0]  o_loop,
    output logic [7:0]  o_playing,

    output logic        o_mute,
    output logic        o_doen,
    output logic [7:0]  o_master_volume,
    output logic [2:0]  o_boost,
    output logic [2:0]  o_clip,

    // Level A save state.  o_seq_idle is part of the arming condition: with
    // the sequencer FSM in SQ_IDLE no command is half-fetched, so seq_offset
    // is a clean command boundary and no FSM encoding has to be saved.
    output wire         o_seq_idle,
    input  wire [7:0]   i_ss_addr,
    output logic [31:0] o_ss_rdata,
    input  wire         i_ss_we,
    input  wire [31:0]  i_ss_wdata
);

    logic [7:0] current_reg;
    logic [7:0] phrase [0:7];
    logic [7:0] volume2 [0:7];
    logic [7:0] pan [0:7];

    logic [7:0] seq_number [0:7];
    logic [15:0] seq_timer [0:7];
    logic [7:0] seq_stopchan [0:7];
    logic [20:0] seq_delay [0:7];
    logic [22:0] seq_offset [0:7];
    logic [7:0] seq_playing;
    logic [7:0] seq_loop;
    logic [7:0] seq_due;
    logic [7:0] seq_start_due;

    typedef enum logic [2:0] {
        SQ_IDLE,
        SQ_META,
        SQ_READ_REG,
        SQ_WAIT_REG,
        SQ_READ_DATA,
        SQ_WAIT_DATA,
        SQ_EXEC
    } seq_state_t;
    seq_state_t sq_state;
    logic [2:0] sq_scan;
    logic [2:0] sq_active;
    logic [7:0] sq_reg;
    logic [7:0] sq_data;

    assign o_seq_idle = (sq_state == SQ_IDLE);

    // Level A image, control region: the chip registers exactly as the CPU
    // wrote them (words 0x02-0x0F) plus the sequencer's architectural state
    // (0x04, 0x05 and 0x20-0x3F, four words per sequencer).
    wire [2:0] ss_k = i_ss_addr[4:2];
    wire ss_seq_word = (i_ss_addr[7:5] == 3'b001);
    wire ss_glob_word = (i_ss_addr[7:5] == 3'b000);
    wire [2:0] ss_gv = i_ss_addr[2:0];
    always_comb begin
        o_ss_rdata = 32'd0;
        if (ss_seq_word) begin
            case (i_ss_addr[1:0])
            2'd0: o_ss_rdata = {seq_stopchan[ss_k], seq_number[ss_k],
                                seq_timer[ss_k]};
            2'd1: o_ss_rdata = {11'd0, seq_delay[ss_k]};
            2'd2: o_ss_rdata = {9'd0, seq_offset[ss_k]};
            default: o_ss_rdata = 32'd0;
            endcase
        end else if (ss_glob_word) begin
            case (i_ss_addr[4:0])
            5'h02: o_ss_rdata = {8'd0, o_clip, o_boost, o_doen, o_mute,
                                 o_master_volume, current_reg};
            5'h03: o_ss_rdata = {16'd0, o_loop, o_playing};
            5'h04: o_ss_rdata = {seq_start_due, seq_due, seq_loop, seq_playing};
            5'h05: o_ss_rdata = {29'd0, sq_scan};
            default: o_ss_rdata = (i_ss_addr[4:3] == 2'b01) ?
                                  {8'd0, pan[ss_gv], volume2[ss_gv],
                                   phrase[ss_gv]} : 32'd0;
            endcase
        end
    end

    assign o_host_ready = i_ready;
    assign o_seq_read_id = {1'b1, sq_active};
    assign o_meta_entry = (sq_state == SQ_EXEC) ? 9'(256 + seq_number[sq_active])
                                                : 9'(256 + seq_number[sq_scan]);

    genvar g;
    generate
        for (g = 0; g < 8; g = g + 1) begin : pack_outputs
            always_comb begin
                o_phrase[8*g +: 8] = phrase[g];
                o_volume2[8*g +: 8] = volume2[g];
                o_pan[8*g +: 8] = pan[g];
            end
        end
    endgenerate

    task automatic CV1k_write_reg(input logic [7:0] regnum,
                                    input logic [7:0] value);
        integer ch;
        begin
            if (regnum < 8'h40) begin
                case (regnum)
                8'h00: begin o_mute <= value[0]; o_doen <= value[1]; end
                8'h01: o_master_volume <= value;
                8'h02: begin o_boost <= value[2:0]; o_clip <= value[6:4]; end
                default: ;
                endcase
            end else if (regnum < 8'h60) begin
                ch = int'(regnum[4:2]);
                case (regnum[1:0])
                2'd0: phrase[ch] <= value;
                2'd1: volume2[ch] <= value;
                2'd2: pan[ch] <= {value[4:0], 3'b000};
                2'd3: begin
                    if ((value[2:1] == 2'b01) ||
                        (value[2:1] == 2'b11 && !o_playing[ch])) begin
                        o_playing[ch] <= 1'b1;
                        o_voice_start[ch] <= 1'b1;
                    end else if (value[2:1] == 2'b00) begin
                        o_playing[ch] <= 1'b0;
                        o_voice_stop[ch] <= 1'b1;
                    end
                    o_loop[ch] <= value[0];
                end
                endcase
            end else if (regnum >= 8'h80) begin
                ch = int'(regnum[6:4]);
                case (regnum[3:0])
                4'h0: seq_number[ch] <= value;
                4'h1: begin
                    seq_loop[ch] <= value[0];
                    if ((value[2:1] == 2'b01) ||
                        (value[2:1] == 2'b11 && !seq_playing[ch])) begin
                        seq_playing[ch] <= 1'b1;
                        seq_delay[ch] <= 21'd0;
                        seq_due[ch] <= 1'b0;
                        seq_start_due[ch] <= 1'b1;
                    end else if (value[2:1] == 2'b00) begin
                        seq_playing[ch] <= 1'b0;
                        o_seq_stream_disable <= 1'b1;
                        o_seq_stream_disable_id <= 4'(8 + ch);
                        o_playing <= o_playing & ~seq_stopchan[ch];
                        o_voice_stop <= o_voice_stop | seq_stopchan[ch];
                    end
                end
                4'h2: seq_timer[ch][15:8] <= value;
                4'h3: seq_timer[ch][7:0] <= value;
                4'h6: seq_stopchan[ch] <= value;
                default: ;
                endcase
            end
        end
    endtask

    integer i;
    always_ff @(posedge i_clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            current_reg <= 8'd0;
            o_mute <= 1'b0;
            o_doen <= 1'b0;
            o_master_volume <= 8'd0;
            o_boost <= 3'd0;
            o_clip <= 3'd0;
            o_loop <= 8'd0;
            o_playing <= 8'd0;
            seq_playing <= 8'd0;
            seq_loop <= 8'd0;
            seq_due <= 8'd0;
            seq_start_due <= 8'd0;
            sq_state <= SQ_IDLE;
            sq_scan <= 3'd0;
            sq_active <= 3'd0;
            sq_reg <= 8'd0;
            sq_data <= 8'd0;
            o_seq_stream_set <= 1'b0;
            o_seq_stream_set_id <= 4'd0;
            o_seq_stream_set_addr <= 23'd0;
            o_seq_stream_disable <= 1'b0;
            o_seq_stream_disable_id <= 4'd0;
            o_seq_read <= 1'b0;
            o_voice_start <= 8'd0;
            o_voice_stop <= 8'd0;
            for (i = 0; i < 8; i = i + 1) begin
                phrase[i] <= 8'd0;
                volume2[i] <= 8'd0;
                pan[i] <= 8'd64;
                seq_number[i] <= 8'd0;
                seq_timer[i] <= 16'd0;
                seq_stopchan[i] <= 8'd0;
                seq_delay[i] <= 21'd0;
                seq_offset[i] <= 23'd0;
            end
        end else if (i_ce) begin
            o_seq_stream_set <= 1'b0;
            o_seq_stream_disable <= 1'b0;
            o_seq_read <= 1'b0;
            o_voice_start <= 8'd0;
            o_voice_stop <= 8'd0;

            for (i = 0; i < 8; i = i + 1) begin
                if (i_voice_done[i])
                    o_playing[i] <= 1'b0;
                if (i_sample_tick && seq_playing[i]) begin
                    if (seq_delay[i] != 0)
                        seq_delay[i] <= seq_delay[i] - 21'd1;
                    else
                        seq_due[i] <= 1'b1;
                end
            end

            if (i_host_valid && o_host_ready) begin
                if (!i_host_ad)
                    current_reg <= i_host_data;
                else
                    CV1k_write_reg(current_reg, i_host_data);
            end

            case (sq_state)
            SQ_IDLE: begin
                if (seq_start_due[sq_scan] && seq_playing[sq_scan]) begin
                    seq_start_due[sq_scan] <= 1'b0;
                    sq_active <= sq_scan;
                    sq_state <= SQ_META;
                end else if (seq_due[sq_scan] && seq_playing[sq_scan]) begin
                    seq_due[sq_scan] <= 1'b0;
                    sq_active <= sq_scan;
                    sq_state <= SQ_READ_REG;
                end else begin
                    sq_scan <= sq_scan + 3'd1;
                end
            end
            SQ_META: begin
                seq_offset[sq_active] <= {i_meta_data[14:8],
                                          i_meta_data[23:16],
                                          i_meta_data[31:24]};
                o_seq_stream_set <= 1'b1;
                o_seq_stream_set_id <= {1'b1, sq_active};
                o_seq_stream_set_addr <= {i_meta_data[14:8],
                                           i_meta_data[23:16],
                                           i_meta_data[31:24]};
                sq_state <= SQ_IDLE;
            end
            SQ_READ_REG: begin
                if (i_seq_read_ready) begin
                    o_seq_read <= 1'b1;
                    sq_state <= SQ_WAIT_REG;
                end
            end
            SQ_WAIT_REG: if (i_seq_read_valid) begin
                sq_reg <= i_seq_read_data;
                seq_offset[sq_active] <= seq_offset[sq_active] + 23'd1;
                sq_state <= SQ_READ_DATA;
            end
            SQ_READ_DATA: begin
                if (i_seq_read_ready) begin
                    o_seq_read <= 1'b1;
                    sq_state <= SQ_WAIT_DATA;
                end
            end
            SQ_WAIT_DATA: if (i_seq_read_valid) begin
                sq_data <= i_seq_read_data;
                seq_offset[sq_active] <= seq_offset[sq_active] + 23'd1;
                sq_state <= SQ_EXEC;
            end
            SQ_EXEC: begin
                if (sq_reg == 8'h0f) begin
                    o_playing <= o_playing & ~seq_stopchan[sq_active];
                    o_voice_stop <= o_voice_stop | seq_stopchan[sq_active];
                    if (seq_loop[sq_active]) begin
                        sq_state <= SQ_META;
                    end else begin
                        seq_playing[sq_active] <= 1'b0;
                        o_seq_stream_disable <= 1'b1;
                        o_seq_stream_disable_id <= {1'b1, sq_active};
                        sq_state <= SQ_IDLE;
                    end
                end else if (sq_reg == 8'h0e) begin
                    seq_delay[sq_active] <= {seq_timer[sq_active], 5'd0} + 21'd31;
                    sq_state <= SQ_IDLE;
                end else begin
                    CV1k_write_reg(sq_reg, sq_data);
                    sq_state <= SQ_IDLE;
                end
                sq_scan <= sq_active + 3'd1;
            end
            default: sq_state <= SQ_IDLE;
            endcase
        end else if (i_ss_we) begin
            // Level A restore (frozen, so i_ce is low).  The sequencer always
            // comes back at a command boundary: SQ_IDLE with seq_offset, the
            // delay countdown and the due flags as saved.
            sq_state <= SQ_IDLE;
            o_seq_stream_set <= 1'b0;
            o_seq_stream_disable <= 1'b0;
            o_seq_read <= 1'b0;
            o_voice_start <= 8'd0;
            o_voice_stop <= 8'd0;
            if (i_ss_addr[7:5] == 3'b001) begin
                case (i_ss_addr[1:0])
                2'd0: begin
                    seq_stopchan[ss_k] <= i_ss_wdata[31:24];
                    seq_number[ss_k] <= i_ss_wdata[23:16];
                    seq_timer[ss_k] <= i_ss_wdata[15:0];
                end
                2'd1: seq_delay[ss_k] <= i_ss_wdata[20:0];
                2'd2: seq_offset[ss_k] <= i_ss_wdata[22:0];
                default: ;
                endcase
            end else if (i_ss_addr[7:5] == 3'b000) begin
                case (i_ss_addr[4:0])
                5'h02: begin
                    current_reg <= i_ss_wdata[7:0];
                    o_master_volume <= i_ss_wdata[15:8];
                    o_mute <= i_ss_wdata[16];
                    o_doen <= i_ss_wdata[17];
                    o_boost <= i_ss_wdata[20:18];
                    o_clip <= i_ss_wdata[23:21];
                end
                5'h03: begin
                    o_playing <= i_ss_wdata[7:0];
                    o_loop <= i_ss_wdata[15:8];
                end
                5'h04: begin
                    seq_playing <= i_ss_wdata[7:0];
                    seq_loop <= i_ss_wdata[15:8];
                    seq_due <= i_ss_wdata[23:16];
                    seq_start_due <= i_ss_wdata[31:24];
                end
                5'h05: sq_scan <= i_ss_wdata[2:0];
                default: if (i_ss_addr[4:3] == 2'b01) begin
                    phrase[ss_gv] <= i_ss_wdata[7:0];
                    volume2[ss_gv] <= i_ss_wdata[15:8];
                    pan[ss_gv] <= i_ss_wdata[23:16];
                end
                endcase
            end
        end
    end

endmodule

`default_nettype wire
