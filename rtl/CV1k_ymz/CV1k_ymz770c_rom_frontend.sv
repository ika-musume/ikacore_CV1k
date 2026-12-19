// SPDX-License-Identifier: GPL-3.0-or-later
`default_nettype none

// CV1k-specific logical ROM frontend.  The physical images are raw 16-bit
// dumps stored in two 8 MiB DDR slots, although each populated U23/U24 chip
// contains 4 MiB.  MAME's ROM_LOAD16_WORD_SWAP is reproduced by swapping
// adjacent byte lanes as each 64-bit word enters the YMZ domain.
module CV1k_ymz770c_rom_frontend #(
    parameter logic [28:0] U23_BASE_W = 29'h07A0_0000,
    parameter logic [28:0] U24_BASE_W = 29'h07B0_0000
) (
    input  wire         i_ymz_clk,
    input  wire         i_ymz_rst_n,
    input  wire         i_ce,

    input  wire         i_stream_set,
    input  wire [3:0]   i_stream_set_id,
    input  wire [22:0]  i_stream_set_addr,
    input  wire         i_stream_disable,
    input  wire [3:0]   i_stream_disable_id,

    input  wire         i_stream_read,
    input  wire [3:0]   i_stream_read_id,
    output logic        o_stream_read_valid,
    output logic [7:0]  o_stream_read_data,
    output logic        o_stream_underflow,
    input  wire [3:0]   i_decoder_level_id,
    output wire [11:0]  o_decoder_level,
    input  wire [3:0]   i_sequence_level_id,
    output wire [11:0]  o_sequence_level,

    // Entry inputs run one cycle ahead of the data they select: the consumer
    // presents the address and reads the word on the next edge.
    input  wire [8:0]   i_decoder_meta_entry,
    output logic [31:0] o_decoder_meta_data,
    input  wire [8:0]   i_control_meta_entry,
    output logic [31:0] o_control_meta_data,
    output logic        o_meta_ready,

    // Save-state readout (docs/ymz_freeze_and_state.md).  Combinational:
    // the agent samples it while the core is frozen at a train boundary.
    input  wire [3:0]   i_ss_id,
    output wire         o_ss_active,
    output wire [22:0]  o_ss_addr,
    output wire [10:0]  o_ss_level,
    output wire         o_idle,
    output logic        o_cmd_valid,
    input  wire         i_cmd_ready,
    output logic [28:0] o_cmd_addr,
    output logic [10:0] o_cmd_len,
    input  wire         i_rsp_valid,
    output wire         o_rsp_ready,
    input  wire [63:0]  i_rsp_data,
    input  wire         i_rsp_last
);

    localparam integer STREAMS = 16;
    localparam integer STREAM_BYTES = 1024;
    localparam integer STREAM_ADDR_WIDTH = 10;
    localparam integer LOW_WATER = 512;

    (* ramstyle = "M10K" *) logic [7:0] stream_mem [0:STREAMS*STREAM_BYTES-1];
    // One copy per consumer: an M10K carries a single read port each.
    (* ramstyle = "M10K" *) logic [31:0] meta_mem_dec [0:511];
    (* ramstyle = "M10K" *) logic [31:0] meta_mem_ctl [0:511];
    logic [STREAM_ADDR_WIDTH-1:0] stream_rp [0:STREAMS-1];
    logic [STREAM_ADDR_WIDTH-1:0] stream_wp [0:STREAMS-1];
    logic [STREAM_ADDR_WIDTH:0] stream_used [0:STREAMS-1];
    logic [22:0] stream_next [0:STREAMS-1];
    logic stream_active [0:STREAMS-1];
    logic stream_gen [0:STREAMS-1];

    assign o_decoder_level = 12'(stream_used[i_decoder_level_id]);
    assign o_sequence_level = 12'(stream_used[i_sequence_level_id]);

    // Save-state readout: the byte address the consumer reads next and
    // the bytes still queued behind it.  o_idle marks a train boundary -
    // nothing fetched, nothing outstanding inside this module.
    assign o_ss_active = stream_active[i_ss_id];
    assign o_ss_level  = stream_used[i_ss_id];
    assign o_ss_addr   = stream_next[i_ss_id] - 23'(stream_used[i_ss_id]);

    typedef enum logic [2:0] {
        ST_META_REQ,
        ST_STREAM_SCAN,
        ST_STREAM_REQ,
        ST_WAIT_WORD,
        ST_UNPACK
    } state_t;
    state_t state;

    // A train boundary: nothing being fetched and no command outstanding.
    assign o_idle = (state == ST_STREAM_SCAN) && !o_cmd_valid;

    logic [1:0] meta_block;
    logic [10:0] meta_wr_addr;
    logic [31:0] meta_stage;
    logic target_meta;
    logic [3:0] target_stream;
    logic target_gen;
    logic [2:0] first_skip;
    logic first_word;
    logic [3:0] scan_id;
    logic [63:0] word_q;
    logic word_last_q;
    logic [2:0] lane;

    wire stream_target_live = stream_active[target_stream] &&
                              (stream_gen[target_stream] == target_gen);
    wire push_stream = (state == ST_UNPACK) && !target_meta &&
                       stream_target_live && (!first_word || lane >= first_skip) &&
                       (stream_used[target_stream] < 11'(STREAM_BYTES));
    wire pop_stream = i_stream_read && (stream_used[i_stream_read_id] != 0);
    wire [2:0] raw_lane = lane ^ 3'd1;
    wire [7:0] logical_byte = word_q[8*raw_lane +: 8];

    // Meta words arrive a byte at a time, low byte first; the staging register
    // shifts them down so the fourth byte completes the word it writes.
    wire meta_we = (state == ST_UNPACK) && target_meta &&
                   (meta_wr_addr[1:0] == 2'd3);
    wire [8:0] meta_wa = meta_wr_addr[10:2];
    wire [31:0] meta_wd = {logical_byte, meta_stage[31:8]};

    assign o_rsp_ready = (state == ST_WAIT_WORD);

    always_ff @(posedge i_ymz_clk) if (i_ce) begin
        if (meta_we)
            meta_mem_dec[meta_wa] <= meta_wd;
        o_decoder_meta_data <= meta_mem_dec[i_decoder_meta_entry];
    end

    always_ff @(posedge i_ymz_clk) if (i_ce) begin
        if (meta_we)
            meta_mem_ctl[meta_wa] <= meta_wd;
        o_control_meta_data <= meta_mem_ctl[i_control_meta_entry];
    end

    // Stream RAM read port in its own reset-free block: a RAM read inside the
    // async-reset FSM block is "asynchronous read logic" to Quartus 17 and the
    // 16 KiB array becomes flops (measured 2026-09-09: 1082 % ALM).
    always_ff @(posedge i_ymz_clk)
        if (i_ce && i_stream_read && stream_used[i_stream_read_id] != 0)
            o_stream_read_data <= stream_mem[{i_stream_read_id,
                                              stream_rp[i_stream_read_id]}];

    integer k;
    always_ff @(posedge i_ymz_clk or negedge i_ymz_rst_n) begin
        if (!i_ymz_rst_n) begin
            state <= ST_META_REQ;
            meta_block <= 2'd0;
            meta_wr_addr <= 11'd0;
            meta_stage <= 32'd0;
            o_meta_ready <= 1'b0;
            o_cmd_valid <= 1'b0;
            o_cmd_addr <= U23_BASE_W;
            o_cmd_len <= 11'd64;
            target_meta <= 1'b1;
            target_stream <= 4'd0;
            target_gen <= 1'b0;
            first_skip <= 3'd0;
            first_word <= 1'b1;
            scan_id <= 4'd0;
            word_q <= 64'd0;
            word_last_q <= 1'b0;
            lane <= 3'd0;
            o_stream_read_valid <= 1'b0;
            o_stream_underflow <= 1'b0;
            for (k = 0; k < STREAMS; k = k + 1) begin
                stream_rp[k] <= 10'd0;
                stream_wp[k] <= 10'd0;
                stream_used[k] <= 11'd0;
                stream_next[k] <= 23'd0;
                stream_active[k] <= 1'b0;
                stream_gen[k] <= 1'b0;
            end
        end else if (i_ce) begin
            o_cmd_valid <= 1'b0;
            o_stream_read_valid <= 1'b0;
            o_stream_underflow <= 1'b0;

            // One synchronous consumer port.  A read request consumes the
            // byte on this edge and returns it with valid in the next state.
            if (i_stream_read) begin
                if (stream_used[i_stream_read_id] != 0) begin
                    o_stream_read_valid <= 1'b1;
                    stream_rp[i_stream_read_id] <= stream_rp[i_stream_read_id] + 10'd1;
                end else begin
                    o_stream_underflow <= 1'b1;
                end
            end

            if (i_stream_set) begin
                stream_rp[i_stream_set_id] <= 10'd0;
                stream_wp[i_stream_set_id] <= 10'd0;
                stream_used[i_stream_set_id] <= 11'd0;
                stream_next[i_stream_set_id] <= i_stream_set_addr;
                stream_active[i_stream_set_id] <= 1'b1;
                stream_gen[i_stream_set_id] <= ~stream_gen[i_stream_set_id];
            end
            if (i_stream_disable) begin
                stream_active[i_stream_disable_id] <= 1'b0;
                stream_used[i_stream_disable_id] <= 11'd0;
                stream_gen[i_stream_disable_id] <= ~stream_gen[i_stream_disable_id];
            end

            // Keep every stream's occupancy exact when a decoder read and a
            // refill byte share an edge.  Stream set/disable above wins.
            for (k = 0; k < STREAMS; k = k + 1) begin
                if (!(i_stream_set && i_stream_set_id == k[3:0]) &&
                    !(i_stream_disable && i_stream_disable_id == k[3:0])) begin
                    case ({push_stream && target_stream == k[3:0],
                           pop_stream && i_stream_read_id == k[3:0]})
                    2'b10: stream_used[k] <= stream_used[k] + 11'd1;
                    2'b01: stream_used[k] <= stream_used[k] - 11'd1;
                    default: ;
                    endcase
                end
            end

            case (state)
            ST_META_REQ: begin
                if (i_cmd_ready) begin
                    o_cmd_valid <= 1'b1;
                    o_cmd_addr <= U23_BASE_W + {21'd0, meta_block, 6'd0};
                    o_cmd_len <= 11'd64;
                    target_meta <= 1'b1;
                    first_skip <= 3'd0;
                    first_word <= 1'b1;
                    state <= ST_WAIT_WORD;
                end
            end

            ST_STREAM_SCAN: begin : scan
                logic [11:0] free_bytes;
                logic [12:0] words_needed;
                logic [20:0] words_to_boundary;
                if (stream_active[scan_id] &&
                    stream_used[scan_id] <= 11'(LOW_WATER)) begin
                    free_bytes = 12'(STREAM_BYTES) -
                                 {1'b0, stream_used[scan_id]};
                    words_needed = (free_bytes +
                                    {10'd0, stream_next[scan_id][2:0]} +
                                    13'd7) >> 3;
                    if (words_needed > 13'd64)
                        words_needed = 13'd64;
                    words_to_boundary = 21'((stream_next[scan_id] < 23'h400000) ?
                        ((23'h400000 - stream_next[scan_id] + 23'd7) >> 3) :
                        ((23'h800000 - stream_next[scan_id] + 23'd7) >> 3));
                    if ({8'd0, words_needed} > words_to_boundary)
                        words_needed = {7'd0, words_to_boundary[5:0]};

                    target_meta <= 1'b0;
                    target_stream <= scan_id;
                    target_gen <= stream_gen[scan_id];
                    first_skip <= stream_next[scan_id][2:0];
                    first_word <= 1'b1;
                    o_cmd_len <= words_needed[10:0];
                    if (stream_next[scan_id] < 23'h400000)
                        o_cmd_addr <= U23_BASE_W + {9'd0, stream_next[scan_id][22:3]};
                    else
                        o_cmd_addr <= U24_BASE_W +
                                      {6'd0, ((stream_next[scan_id] -
                                               23'h400000) >> 3)};
                    state <= ST_STREAM_REQ;
                end else begin
                    scan_id <= scan_id + 4'd1;
                end
            end

            ST_STREAM_REQ: begin
                if (i_cmd_ready) begin
                    o_cmd_valid <= 1'b1;
                    state <= ST_WAIT_WORD;
                end
            end

            ST_WAIT_WORD: begin
                if (i_rsp_valid) begin
                    word_q <= i_rsp_data;
                    word_last_q <= i_rsp_last;
                    lane <= 3'd0;
                    state <= ST_UNPACK;
                end
            end

            ST_UNPACK: begin
                if (target_meta) begin
                    meta_stage <= meta_wd;
                    meta_wr_addr <= meta_wr_addr + 11'd1;
                end else if (push_stream) begin
                    stream_mem[{target_stream, stream_wp[target_stream]}] <= logical_byte;
                    stream_wp[target_stream] <= stream_wp[target_stream] + 10'd1;
                    stream_next[target_stream] <= stream_next[target_stream] + 23'd1;
                end

                if (lane == 3'd7) begin
                    first_word <= 1'b0;
                    if (word_last_q) begin
                        if (target_meta) begin
                            if (meta_block == 2'd3) begin
                                o_meta_ready <= 1'b1;
                                scan_id <= 4'd0;
                                state <= ST_STREAM_SCAN;
                            end else begin
                                meta_block <= meta_block + 2'd1;
                                state <= ST_META_REQ;
                            end
                        end else begin
                            scan_id <= target_stream + 4'd1;
                            state <= ST_STREAM_SCAN;
                        end
                    end else begin
                        state <= ST_WAIT_WORD;
                    end
                end else begin
                    lane <= lane + 3'd1;
                end
            end

            default: state <= ST_META_REQ;
            endcase
        end
    end

`ifndef SYNTHESIS
    always_ff @(posedge i_ymz_clk) if (i_ce) begin
        if (i_ymz_rst_n && o_cmd_valid && o_cmd_len == 11'd0)
            $fatal(2, "[CV1k_ymz770c_rom_frontend] zero-length ROM command");
        if (i_ymz_rst_n && push_stream &&
            stream_used[target_stream] == 11'(STREAM_BYTES))
            $fatal(2, "[CV1k_ymz770c_rom_frontend] stream FIFO overflow");
    end
`endif

endmodule

`default_nettype wire
