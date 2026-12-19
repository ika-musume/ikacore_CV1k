// SPDX-License-Identifier: GPL-3.0-or-later
`default_nettype none

// Standalone CV1k YMZ770C core.  Four shared MAC lanes allow the core to run
// at the original 16.384 MHz XI rate.  On the board that rate is delivered as
// i_core_ce, a 4-of-25 enable on the 102.4 MHz core clock (16.384 = 102.4*4/25
// exactly), so no derived clock is needed; a standalone bench may instead
// clock i_core_clk at 16.384 MHz and tie i_core_ce high.  Every core-domain
// edge and every core-side FIFO handshake is qualified by that enable, so the
// state sequence is identical either way.
//
// i_freeze_core holds control/decoder/mixer (the PCM outputs hold their last
// value); i_freeze_rom holds the ROM frontend and the core side of rom_cdc
// while the DDR side keeps running, so an in-flight train still lands in the
// response FIFO.  Freezing the core alone lets the stream FIFOs refill from a
// restored address - see docs/ymz_freeze_and_state.md.
module CV1k_ymz770c #(
    parameter integer CORE_CLOCK_MULTIPLE = 1,
    parameter integer INITIALIZATION_XI_CYCLES = 262144,
    // DDR3 word bases of the two YMZ ROM slots.  These defaults are the
    // stand-alone bench's (CV1k_ymz770c_ddr_model.sv matches them);
    // ikacore_CV1k.sv overrides both from its one memory-map table.
    parameter logic [28:0] U23_BASE_W = 29'h07A0_0000,
    parameter logic [28:0] U24_BASE_W = 29'h07B0_0000
) (
    input  wire          i_reset_n,
    input  wire          i_core_clk,
    input  wire          i_core_ce,
    input  wire          i_freeze_core,
    input  wire          i_freeze_rom,

    input  wire          i_host_clk,
    input  wire          i_host_cs_n,
    input  wire          i_host_wr_n,
    input  wire          i_host_ad,
    input  wire [7:0]    i_host_data,

    input  wire          i_ddr_clk,
    output wire          o_ddr_req,
    output wire [28:0]   o_ddr_addr,
    output wire [10:0]   o_ddr_len,
    input  wire          i_ddr_rdy,
    input  wire          i_ddr_dvld,
    input  wire [63:0]   i_ddr_data,

    output wire signed [15:0] o_pcm_l,
    output wire signed [15:0] o_pcm_r,
    output wire          o_pcm_valid,
    output wire          o_ready,
    output wire          o_rate_32k,
    output wire [7:0]    o_playing,
    output wire [31:0]   o_underflows,
    output wire          o_host_overflow,
    output wire          o_stream_underflow,
    output wire          o_unsupported,

    // Save state, ROM path.  The readout is combinational on i_ss_id; the
    // restore strobe is honoured only while i_freeze_core is held, and one
    // i_core_clk pulse is enough (it is applied on the next enabled edge).
    input  wire [3:0]    i_ss_id,
    output wire          o_ss_active,
    output wire [22:0]   o_ss_addr,
    output wire [10:0]   o_ss_level,
    input  wire          i_ss_set,
    input  wire [3:0]    i_ss_set_id,
    input  wire [22:0]   i_ss_set_addr,
    output wire          o_rom_idle,

    // Level A save state (docs/ymz_freeze_and_state.md sect. 7).  One 32-bit
    // word port over a 96-word image; the read is combinational, the write is
    // accepted only while i_freeze_core is held.  i_ss_restore then re-primes
    // every live stream from the image and waits for the natural refill.
    input  wire [7:0]    i_ss_addr,
    output wire [31:0]   o_ss_rdata,
    input  wire          i_ss_we,
    input  wire [31:0]   i_ss_wdata,
    input  wire          i_ss_restore,
    output wire          o_ss_busy,
    output wire          o_ss_safe
);
    // Image identity.  IMAGE_VERSION is {major[15:0], minor[15:0]}: bump the
    // major only when an existing word changes meaning.
    localparam logic [31:0] IMAGE_MAGIC   = 32'h594D_5A41;   // "YMZA"
    localparam logic [31:0] IMAGE_VERSION = 32'h0001_0000;
    localparam integer SS_MUTE_SAMPLES = 1152;               // one Layer II frame
    localparam integer INIT_CYCLES = INITIALIZATION_XI_CYCLES *
                                     CORE_CLOCK_MULTIPLE;
    localparam integer DIV_16K = 1024 * CORE_CLOCK_MULTIPLE;
    localparam integer DIV_32K = 512 * CORE_CLOCK_MULTIPLE;
    localparam integer INIT_WIDTH = $clog2(INIT_CYCLES + 1);
    localparam integer SAMPLE_WIDTH = $clog2(DIV_16K);

    // Image writes are only ever accepted while the core is frozen; that is
    // what makes the whole restore a plain register load with nothing moving.
    wire ss_we_int = i_ss_we && i_freeze_core;
    wire [7:0] ss_raddr;
    wire [31:0] ss_rdata_ctl, ss_rdata_dec;

    // Effective enables.  Legal combinations: (0,0) run, (1,1) full freeze,
    // (1,0) core frozen while the ROM path refills.  (0,1) is not supported.
    wire core_en = i_core_ce && !i_freeze_core;
    wire rom_en  = i_core_ce && !i_freeze_rom;

    wire core_rst_n, host_rst_n, ddr_rst_n;
    CV1k_reset_sync u_core_reset (
        .i_clk(i_core_clk), .i_async_rst_n(i_reset_n), .o_rst_n(core_rst_n)
    );
    CV1k_reset_sync u_host_reset (
        .i_clk(i_host_clk), .i_async_rst_n(i_reset_n), .o_rst_n(host_rst_n)
    );
    CV1k_reset_sync u_ddr_reset (
        .i_clk(i_ddr_clk), .i_async_rst_n(i_reset_n), .o_rst_n(ddr_rst_n)
    );

    logic [INIT_WIDTH-1:0] init_count;
    logic init_done;
    wire meta_ready;
    wire core_ready = init_done && meta_ready;
    assign o_ready = core_ready;

    always_ff @(posedge i_core_clk or negedge core_rst_n) begin
        if (!core_rst_n) begin
            init_count <= '0;
            init_done <= 1'b0;
        end else if (core_en && !init_done) begin
            if (init_count == INIT_WIDTH'(INIT_CYCLES-1))
                init_done <= 1'b1;
            else
                init_count <= init_count + INIT_WIDTH'(1);
        end else if (ss_we_int && (i_ss_addr == 8'h02)) begin
            // the 16 ms power-on gate is not a save-state datum: a restored
            // image is always taken long after it, so the flag is simply set
            init_done <= i_ss_wdata[25];
            init_count <= INIT_WIDTH'(INIT_CYCLES-1);
        end
    end

    logic ready_host_q1, ready_host_q2;
    always_ff @(posedge i_host_clk or negedge host_rst_n) begin
        if (!host_rst_n) begin
            ready_host_q1 <= 1'b0;
            ready_host_q2 <= 1'b0;
        end else begin
            ready_host_q1 <= core_ready;
            ready_host_q2 <= ready_host_q1;
        end
    end

    wire host_event_valid, host_event_ready, host_event_ad;
    wire [7:0] host_event_data;
    CV1k_ymz770c_host_cdc u_host_cdc (
        .i_host_clk(i_host_clk), .i_host_rst_n(host_rst_n),
        .i_host_cs_n(i_host_cs_n), .i_host_wr_n(i_host_wr_n),
        .i_host_ad(i_host_ad), .i_host_data(i_host_data),
        .i_host_accept(ready_host_q2), .o_host_overflow(o_host_overflow),
        .i_ymz_clk(i_core_clk), .i_ymz_rst_n(core_rst_n), .i_ymz_ce(core_en),
        .o_event_valid(host_event_valid), .i_event_ready(host_event_ready),
        .o_event_ad(host_event_ad), .o_event_data(host_event_data)
    );

    logic [SAMPLE_WIDTH-1:0] sample_count;
    logic sample_tick;
    logic rate_32k_q;
    wire decoder_rate_32k;
    assign o_rate_32k = decoder_rate_32k;

    always_ff @(posedge i_core_clk or negedge core_rst_n) begin
        if (!core_rst_n) begin
            sample_count <= '0;
            sample_tick <= 1'b0;
            rate_32k_q <= 1'b0;
        end else if (core_en) begin
            sample_tick <= 1'b0;
            if (!core_ready || rate_32k_q != decoder_rate_32k) begin
                sample_count <= '0;
                rate_32k_q <= decoder_rate_32k;
            end else if ((!decoder_rate_32k &&
                          sample_count >= SAMPLE_WIDTH'(DIV_16K-1)) ||
                         (decoder_rate_32k &&
                          sample_count >= SAMPLE_WIDTH'(DIV_32K-1))) begin
                sample_count <= '0;
                sample_tick <= 1'b1;
            end else begin
                sample_count <= sample_count + SAMPLE_WIDTH'(1);
            end
        end
    end

    wire [8:0] control_meta_entry, decoder_meta_entry;
    wire [31:0] control_meta_data, decoder_meta_data;
    wire seq_set, seq_disable, seq_read;
    wire [3:0] seq_set_id, seq_disable_id, seq_read_id;
    wire [22:0] seq_set_addr;
    wire seq_read_ready, seq_read_valid;
    wire [7:0] seq_read_data;
    wire [7:0] voice_start, voice_stop, voice_done;
    wire [63:0] phrase, volume2, pan;
    wire [7:0] loop;
    wire mute, doen;
    wire [7:0] master_volume;
    wire [2:0] boost, clip;

    CV1k_ymz770c_control u_control (
        .i_clk(i_core_clk), .i_rst_n(core_rst_n), .i_ce(core_en),
        .i_ready(core_ready), .i_sample_tick(sample_tick),
        .i_host_valid(host_event_valid), .o_host_ready(host_event_ready),
        .i_host_ad(host_event_ad), .i_host_data(host_event_data),
        .o_meta_entry(control_meta_entry), .i_meta_data(control_meta_data),
        .o_seq_stream_set(seq_set), .o_seq_stream_set_id(seq_set_id),
        .o_seq_stream_set_addr(seq_set_addr),
        .o_seq_stream_disable(seq_disable),
        .o_seq_stream_disable_id(seq_disable_id),
        .o_seq_read(seq_read), .o_seq_read_id(seq_read_id),
        .i_seq_read_ready(seq_read_ready),
        .i_seq_read_valid(seq_read_valid), .i_seq_read_data(seq_read_data),
        .o_voice_start(voice_start), .o_voice_stop(voice_stop),
        .i_voice_done(voice_done), .o_phrase(phrase), .o_volume2(volume2),
        .o_pan(pan), .o_loop(loop), .o_playing(o_playing),
        .o_mute(mute), .o_doen(doen), .o_master_volume(master_volume),
        .o_boost(boost), .o_clip(clip),
        .o_seq_idle(seq_idle), .i_ss_addr(ss_raddr),
        .o_ss_rdata(ss_rdata_ctl), .i_ss_we(ss_we_int),
        .i_ss_wdata(i_ss_wdata)
    );

    wire seq_idle;
    wire dec_set, dec_disable, dec_read;
    wire [3:0] dec_set_id, dec_disable_id, dec_read_id, dec_level_id;
    wire [22:0] dec_set_addr;
    wire dec_read_ready, dec_read_valid;
    wire [7:0] dec_read_data;
    wire [143:0] voice_l, voice_r;
    wire [7:0] voice_valid;

    CV1k_ymz770c_decoder u_decoder (
        .i_clk(i_core_clk), .i_rst_n(core_rst_n), .i_ce(core_en),
        .i_ready(core_ready), .i_sample_tick(sample_tick),
        .i_voice_start(voice_start), .i_voice_stop(voice_stop),
        .i_phrase(phrase), .i_volume2(volume2), .i_pan(pan), .i_loop(loop),
        .o_voice_done(voice_done), .o_meta_entry(decoder_meta_entry),
        .i_meta_data(decoder_meta_data),
        .o_stream_set(dec_set), .o_stream_set_id(dec_set_id),
        .o_stream_set_addr(dec_set_addr), .o_stream_disable(dec_disable),
        .o_stream_disable_id(dec_disable_id), .o_stream_read(dec_read),
        .o_stream_read_id(dec_read_id), .i_stream_read_ready(dec_read_ready),
        .i_stream_read_valid(dec_read_valid), .i_stream_read_data(dec_read_data),
        .o_stream_level_id(dec_level_id),
        .o_voice_l(voice_l), .o_voice_r(voice_r), .o_voice_valid(voice_valid),
        .o_underflows(o_underflows), .o_unsupported(o_unsupported),
        .o_rate_32k(decoder_rate_32k),
        .i_ss_addr(ss_raddr), .o_ss_rdata(ss_rdata_dec),
        .i_ss_we(ss_we_int), .i_ss_wdata(i_ss_wdata)
    );

    // Each producer has independent pending storage.  This prevents a decoder
    // loop rewind and a sequencer start/stop on the same edge from being lost.
    logic dec_set_pending, dec_disable_pending;
    logic seq_set_pending, seq_disable_pending;
    logic [3:0] dec_set_id_q, dec_disable_id_q;
    logic [3:0] seq_set_id_q, seq_disable_id_q;
    logic [22:0] dec_set_addr_q, seq_set_addr_q;

    wire serve_dec_disable = dec_disable_pending;
    wire serve_seq_disable = !serve_dec_disable && seq_disable_pending;
    wire serve_dec_set = !serve_dec_disable && !serve_seq_disable && dec_set_pending;
    wire serve_seq_set = !serve_dec_disable && !serve_seq_disable &&
                         !serve_dec_set && seq_set_pending;
    logic ss_set_pending;
    logic [3:0] ss_set_id_q;
    logic [22:0] ss_set_addr_q;
    // the Level A restore sequencer drives the same one-deep set slot
    logic rs_set_req;
    logic [3:0] rs_set_id;
    logic [22:0] rs_set_addr;
    always_ff @(posedge i_core_clk or negedge core_rst_n) begin
        if (!core_rst_n) begin
            ss_set_pending <= 1'b0;
            ss_set_id_q <= 4'd0;
            ss_set_addr_q <= 23'd0;
        end else begin
            if (rom_en && ss_set_pending)
                ss_set_pending <= 1'b0;
            if (i_ss_set) begin
                ss_set_pending <= 1'b1;
                ss_set_id_q <= i_ss_set_id;
                ss_set_addr_q <= i_ss_set_addr;
            end else if (rs_set_req) begin
                ss_set_pending <= 1'b1;
                ss_set_id_q <= rs_set_id;
                ss_set_addr_q <= rs_set_addr;
            end
        end
    end

    // The glue belongs to the core domain, so every strobe it presents to the
    // frontend carries core_en: while the core is frozen and the ROM path is
    // still running, a held level must not be re-served every cycle.  The
    // save-state restore drives the same set port in that window.
    wire front_stream_disable = core_en && (serve_dec_disable || serve_seq_disable);
    wire [3:0] front_stream_disable_id = serve_dec_disable ? dec_disable_id_q :
                                                seq_disable_id_q;
    wire front_stream_set = i_freeze_core ? ss_set_pending :
                                            (core_en && (serve_dec_set || serve_seq_set));
    wire [3:0] front_stream_set_id = i_freeze_core ? ss_set_id_q :
                                     (serve_dec_set ? dec_set_id_q : seq_set_id_q);
    wire [22:0] front_stream_set_addr = i_freeze_core ? ss_set_addr_q :
                                        (serve_dec_set ? dec_set_addr_q :
                                                         seq_set_addr_q);


    always_ff @(posedge i_core_clk or negedge core_rst_n) begin
        if (!core_rst_n) begin
            dec_set_pending <= 1'b0;
            dec_disable_pending <= 1'b0;
            seq_set_pending <= 1'b0;
            seq_disable_pending <= 1'b0;
            dec_set_id_q <= 4'd0;
            dec_disable_id_q <= 4'd0;
            seq_set_id_q <= 4'd0;
            seq_disable_id_q <= 4'd0;
            dec_set_addr_q <= 23'd0;
            seq_set_addr_q <= 23'd0;
        end else if (core_en) begin
            if (serve_dec_disable) dec_disable_pending <= 1'b0;
            if (serve_seq_disable) seq_disable_pending <= 1'b0;
            if (serve_dec_set) dec_set_pending <= 1'b0;
            if (serve_seq_set) seq_set_pending <= 1'b0;
            if (dec_disable) begin
                dec_disable_pending <= 1'b1;
                dec_disable_id_q <= dec_disable_id;
            end
            if (seq_disable) begin
                seq_disable_pending <= 1'b1;
                seq_disable_id_q <= seq_disable_id;
            end
            if (dec_set) begin
                dec_set_pending <= 1'b1;
                dec_set_id_q <= dec_set_id;
                dec_set_addr_q <= dec_set_addr;
            end
            if (seq_set) begin
                seq_set_pending <= 1'b1;
                seq_set_id_q <= seq_set_id;
                seq_set_addr_q <= seq_set_addr;
            end
        end
    end

    // Read requests are accepted independently, then serialized onto the one
    // frontend RAM read port.  The owner bit routes the next-cycle response.
    logic dec_read_pending, seq_read_pending;
    logic [3:0] dec_read_id_q, seq_read_id_q;
    logic read_owner_valid, read_owner_sequence;
    wire [11:0] dec_level, seq_level;
    wire serve_dec_read = !read_owner_valid && dec_read_pending && (dec_level != 0);
    wire serve_seq_read = !read_owner_valid && !serve_dec_read &&
                          seq_read_pending && (seq_level != 0);
    wire front_stream_read = core_en && (serve_dec_read || serve_seq_read);
    wire [3:0] front_stream_read_id = serve_dec_read ? dec_read_id_q : seq_read_id_q;
    wire front_read_valid;
    wire [7:0] front_read_data;
    assign dec_read_ready = !dec_read_pending;
    assign seq_read_ready = !seq_read_pending;
    assign dec_read_valid = front_read_valid && read_owner_valid &&
                            !read_owner_sequence;
    assign seq_read_valid = front_read_valid && read_owner_valid &&
                            read_owner_sequence;
    assign dec_read_data = front_read_data;
    assign seq_read_data = front_read_data;

    always_ff @(posedge i_core_clk or negedge core_rst_n) begin
        if (!core_rst_n) begin
            dec_read_pending <= 1'b0;
            seq_read_pending <= 1'b0;
            dec_read_id_q <= 4'd0;
            seq_read_id_q <= 4'd8;
            read_owner_valid <= 1'b0;
            read_owner_sequence <= 1'b0;
        end else if (core_en) begin
            if (front_read_valid && read_owner_valid)
                read_owner_valid <= 1'b0;
            if (serve_dec_read) begin
                dec_read_pending <= 1'b0;
                read_owner_valid <= 1'b1;
                read_owner_sequence <= 1'b0;
            end
            if (serve_seq_read) begin
                seq_read_pending <= 1'b0;
                read_owner_valid <= 1'b1;
                read_owner_sequence <= 1'b1;
            end
            if (dec_read && dec_read_ready) begin
                dec_read_pending <= 1'b1;
                dec_read_id_q <= dec_read_id;
            end
            if (seq_read && seq_read_ready) begin
                seq_read_pending <= 1'b1;
                seq_read_id_q <= seq_read_id;
            end
        end
    end

    //==================================================================
    //  Level A save state: image port, restore sequencer, resume mute
    //==================================================================
    // The arming condition.  With every glue queue empty, no read in flight
    // and the sequencer FSM at a command boundary, none of that state has to
    // appear in the image - see docs/ymz_freeze_and_state.md sect. 7.
    assign o_ss_safe = o_rom_idle && seq_idle &&
                       !dec_set_pending && !seq_set_pending &&
                       !dec_disable_pending && !seq_disable_pending &&
                       !dec_read_pending && !seq_read_pending &&
                       !read_owner_valid && !ss_set_pending;

    localparam logic [1:0] RS_IDLE  = 2'd0;
    localparam logic [1:0] RS_SET   = 2'd1;
    localparam logic [1:0] RS_DRAIN = 2'd2;
    logic [1:0] rs_state;
    logic [4:0] rs_id;
    logic [7:0] rs_idle_cnt;
    logic [7:0] rs_seq_play;
    assign o_ss_busy = (rs_state != RS_IDLE);

    // While the sequencer runs it owns the image read address, so the stream
    // addresses it replays come out of the very image that was just written.
    wire [7:0] rs_raddr = (rs_id < 5'd8) ? {3'b010, rs_id[2:0], 2'd0}
                                         : {3'b001, rs_id[2:0], 2'd2};
    assign ss_raddr = o_ss_busy ? rs_raddr : i_ss_addr;
    wire rs_stream_live = (rs_id < 5'd8) ? ss_rdata_dec[26]
                                         : rs_seq_play[rs_id[2:0]];
    assign o_ss_rdata = (i_ss_addr == 8'h00) ? IMAGE_MAGIC :
                        (i_ss_addr == 8'h01) ? IMAGE_VERSION :
                        (ss_rdata_ctl | ss_rdata_dec |
                         ((i_ss_addr == 8'h02) ? {6'd0, init_done, 25'd0}
                                               : 32'd0));

    logic [10:0] ss_mute_count;
    logic ss_restored, freeze_core_q;

    always_ff @(posedge i_core_clk or negedge core_rst_n) begin
        if (!core_rst_n) begin
            rs_state <= RS_IDLE;
            rs_id <= 5'd0;
            rs_idle_cnt <= 8'd0;
            rs_seq_play <= 8'd0;
            rs_set_req <= 1'b0;
            rs_set_id <= 4'd0;
            rs_set_addr <= 23'd0;
            ss_mute_count <= 11'd0;
            ss_restored <= 1'b0;
            freeze_core_q <= 1'b0;
        end else begin
            rs_set_req <= 1'b0;
            freeze_core_q <= i_freeze_core;
            // any image write arms the resume mute; it is loaded when the
            // core is released, and counts OUTPUT samples at the live rate
            if (ss_we_int) begin
                ss_restored <= 1'b1;
                if (i_ss_addr == 8'h04) rs_seq_play <= i_ss_wdata[7:0];
            end
            if (freeze_core_q && !i_freeze_core && ss_restored) begin
                ss_mute_count <= 11'(SS_MUTE_SAMPLES);
                ss_restored <= 1'b0;
            end else if (core_en && sample_tick && (ss_mute_count != 0)) begin
                ss_mute_count <= ss_mute_count - 11'd1;
            end

            case (rs_state)
            RS_IDLE: if (i_ss_restore && i_freeze_core) begin
                rs_id <= 5'd0;
                rs_idle_cnt <= 8'd0;
                rs_state <= RS_SET;
            end
            RS_SET: if (!ss_set_pending && !rs_set_req) begin
                if (rs_stream_live) begin
                    rs_set_req <= 1'b1;
                    rs_set_id <= rs_id[3:0];
                    rs_set_addr <= ss_rdata_dec[22:0] | ss_rdata_ctl[22:0];
                end
                rs_id <= rs_id + 5'd1;
                if (rs_id == 5'd15) begin
                    rs_idle_cnt <= 8'd0;
                    rs_state <= RS_DRAIN;
                end
            end
            // The frontend tops every live stream up to STREAM_BYTES before
            // it parks in ST_STREAM_SCAN, so a long run of idle enabled edges
            // (much longer than the 16-id scan) is the refill-complete gate.
            RS_DRAIN: if (rom_en) begin
                if (o_rom_idle && !ss_set_pending) begin
                    rs_idle_cnt <= rs_idle_cnt + 8'd1;
                    if (rs_idle_cnt == 8'd63)
                        rs_state <= RS_IDLE;
                end else begin
                    rs_idle_cnt <= 8'd0;
                end
            end
            default: rs_state <= RS_IDLE;
            endcase
        end
    end

    wire front_idle, cdc_idle;
    assign o_rom_idle = front_idle && cdc_idle;

    wire cmd_valid, cmd_ready, rsp_valid, rsp_ready, rsp_last;
    wire [28:0] cmd_addr;
    wire [10:0] cmd_len;
    wire [63:0] rsp_data;

    CV1k_ymz770c_rom_frontend #(
        .U23_BASE_W(U23_BASE_W), .U24_BASE_W(U24_BASE_W)
    ) u_rom_frontend (
        .i_ymz_clk(i_core_clk), .i_ymz_rst_n(core_rst_n), .i_ce(rom_en),
        .i_ss_id(i_ss_id), .o_ss_active(o_ss_active), .o_ss_addr(o_ss_addr),
        .o_ss_level(o_ss_level), .o_idle(front_idle),
        .i_stream_set(front_stream_set), .i_stream_set_id(front_stream_set_id),
        .i_stream_set_addr(front_stream_set_addr),
        .i_stream_disable(front_stream_disable),
        .i_stream_disable_id(front_stream_disable_id),
        .i_stream_read(front_stream_read),
        .i_stream_read_id(front_stream_read_id),
        .o_stream_read_valid(front_read_valid),
        .o_stream_read_data(front_read_data),
        .o_stream_underflow(o_stream_underflow),
        .i_decoder_level_id(dec_read_id_q), .o_decoder_level(dec_level),
        .i_sequence_level_id(seq_read_id_q), .o_sequence_level(seq_level),
        .i_decoder_meta_entry(decoder_meta_entry),
        .o_decoder_meta_data(decoder_meta_data),
        .i_control_meta_entry(control_meta_entry),
        .o_control_meta_data(control_meta_data), .o_meta_ready(meta_ready),
        .o_cmd_valid(cmd_valid), .i_cmd_ready(cmd_ready),
        .o_cmd_addr(cmd_addr), .o_cmd_len(cmd_len),
        .i_rsp_valid(rsp_valid), .o_rsp_ready(rsp_ready),
        .i_rsp_data(rsp_data), .i_rsp_last(rsp_last)
    );

    CV1k_ymz770c_rom_cdc u_rom_cdc (
        .i_ymz_clk(i_core_clk), .i_ymz_rst_n(core_rst_n), .i_ymz_ce(rom_en),
        .o_ymz_idle(cdc_idle), .i_cmd_valid(cmd_valid), .o_cmd_ready(cmd_ready),
        .i_cmd_addr(cmd_addr), .i_cmd_len(cmd_len),
        .o_rsp_valid(rsp_valid), .i_rsp_ready(rsp_ready),
        .o_rsp_data(rsp_data), .o_rsp_last(rsp_last),
        .i_ddr_clk(i_ddr_clk), .i_ddr_rst_n(ddr_rst_n),
        .o_ddr_req(o_ddr_req), .o_ddr_addr(o_ddr_addr), .o_ddr_len(o_ddr_len),
        .i_ddr_rdy(i_ddr_rdy), .i_ddr_dvld(i_ddr_dvld),
        .i_ddr_data(i_ddr_data)
    );

    CV1k_ymz770c_mixer u_mixer (
        .i_clk(i_core_clk), .i_rst_n(core_rst_n), .i_ce(core_en),
        .i_sample_tick(sample_tick), .i_voice_l(voice_l), .i_voice_r(voice_r),
        .i_mute(mute || (ss_mute_count != 0)),
        .i_master_volume(master_volume), .i_boost(boost), .i_clip(clip),
        .o_pcm_l(o_pcm_l), .o_pcm_r(o_pcm_r), .o_pcm_valid(o_pcm_valid)
    );

`ifndef SYNTHESIS
    always_ff @(posedge i_core_clk) if (core_en) begin
        if (core_rst_n && dec_set && dec_set_pending && !serve_dec_set)
            $fatal(2, "[CV1k_ymz770c] decoder set-event queue overflow");
        if (core_rst_n && seq_set && seq_set_pending && !serve_seq_set)
            $fatal(2, "[CV1k_ymz770c] sequencer set-event queue overflow");
    end
`endif

    wire _unused = &{1'b0, doen, voice_valid, dec_level_id};
endmodule

`default_nettype wire
