// SPDX-License-Identifier: GPL-3.0-or-later
`default_nettype none

module CV1k_ymz770c_decoder (
    input  wire          i_clk,
    input  wire          i_rst_n,
    input  wire          i_ce,
    input  wire          i_ready,
    input  wire          i_sample_tick,

    input  wire [7:0]    i_voice_start,
    input  wire [7:0]    i_voice_stop,
    input  wire [63:0]   i_phrase,
    input  wire [63:0]   i_volume2,
    input  wire [63:0]   i_pan,
    input  wire [7:0]    i_loop,
    output logic [7:0]   o_voice_done,

    // Presented a cycle early so the frontend's synchronous read lands with
    // D_START_META: the entry register lives in the meta RAM's address port.
    output wire [8:0]    o_meta_entry,
    input  wire [31:0]   i_meta_data,

    output logic         o_stream_set,
    output logic [3:0]   o_stream_set_id,
    output logic [22:0]  o_stream_set_addr,
    output logic         o_stream_disable,
    output logic [3:0]   o_stream_disable_id,
    output logic         o_stream_read,
    output wire [3:0]    o_stream_read_id,
    input  wire          i_stream_read_ready,
    input  wire          i_stream_read_valid,
    input  wire [7:0]    i_stream_read_data,
    output wire [3:0]    o_stream_level_id,

    output logic [143:0] o_voice_l,
    output logic [143:0] o_voice_r,
    output logic [7:0]   o_voice_valid,
    output logic [31:0]  o_underflows,
    output logic         o_unsupported,
    output logic         o_rate_32k,

    // Level A save state (docs/ymz_freeze_and_state.md sect. 7).  Word port
    // into the image; the read is combinational, the write is honoured only
    // while the core is frozen (the caller gates i_ss_we with i_freeze_core).
    input  wire [7:0]    i_ss_addr,
    output logic [31:0]  o_ss_rdata,
    input  wire          i_ss_we,
    input  wire [31:0]   i_ss_wdata
);

    import CV1k_ymz770c_tables_pkg::*;

    localparam integer PCM_DEPTH = 128;

    typedef enum logic [1:0] {
        CTX_HEADER,
        CTX_TRIPLETS,
        CTX_SYNTH,
        CTX_ENDED
    } context_t;

    logic start_pending [0:7];
    logic stop_pending [0:7];
    logic disable_pending [0:7];
    logic voice_active [0:7];
    logic playback_started [0:7];
    logic end_pending [0:7];
    logic hist_initialized [0:7];
    logic last_block [0:7];
    context_t voice_context [0:7];
    logic [22:0] phrase_start [0:7];
    logic [2:0] atbl [0:7];
    logic [7:0] applied_volume [0:7];
    logic [7:0] applied_pan [0:7];
    // Level A bookkeeping: bb_addr[v] is the sample-ROM byte address of the
    // next byte this voice will pull into its bit reservoir (identical to the
    // frontend's stream_next - stream_used), and frame_bit[v] is the ABSOLUTE
    // BIT position of the first bit of the sync word of the frame the voice is
    // decoding right now.  frame_bit is what a Level A restart resumes from.
    logic [22:0] bb_addr [0:7];
    logic [25:0] frame_bit [0:7];
    logic ss_resume_pending [0:7];

    // One working bit reservoir: loaded from the per-voice store while the
    // scheduler picks the voice in D_IDLE, written back when it yields.
    (* ramstyle = "MLAB, no_rw_check" *) logic [70:0] bb_mem [0:7];
    logic [63:0] bb_q;
    logic [6:0] bc_q;
    logic [2:0] param_index [0:7];
    logic [5:0] total_bands [0:7];
    logic [5:0] last_frame_number [0:7];
    logic [5:0] frame_number [0:7];
    logic [3:0] segment_group [0:7];
    logic [1:0] lower_step [0:7];
    // Per-voice band tables: {dvoice, band} addressed LUT RAM.  The read is
    // asynchronous, so a read concurrent with a write to the same address
    // returns the pre-write word exactly as the register array did.
    (* ramstyle = "MLAB, no_rw_check" *) logic [8:0] band_param_mem [0:255];
    (* ramstyle = "MLAB, no_rw_check" *) logic [1:0] scfsi_mem [0:255];
    (* ramstyle = "MLAB, no_rw_check" *) logic [5:0] scf_mem0 [0:255];
    (* ramstyle = "MLAB, no_rw_check" *) logic [5:0] scf_mem1 [0:255];
    (* ramstyle = "MLAB, no_rw_check" *) logic [5:0] scf_mem2 [0:255];
    logic [7:0] bp_ra;
    logic       bp_we;
    logic [8:0] bp_wd;
    logic       si_we;
    logic [1:0] si_wd;
    logic [2:0] scf_we;
    logic [8:0] bp_rd;
    logic [1:0] si_rd;
    logic [5:0] scf_rd0, scf_rd1, scf_rd2;

    // Subband is banked on band[1:0]; the four IDCT lanes are 4-aligned and
    // consecutive, so every lane owns one bank and all four share a word.
    logic [7:0] sub_ra;
    logic [7:0] sub_wa;
    logic [3:0] sub_we;
    logic signed [47:0] sub_wd;
    logic signed [47:0] sub_rd_q [0:3];
    logic [127:0] cos_rd_q;

    // History is banked on address[6:5] so the four resynthesis lanes of one
    // term group, which are never consecutive, read in parallel.
    logic [10:0] hist_ra [0:3];
    logic [10:0] hist_wa;
    logic [3:0] hist_we;
    logic signed [47:0] hist_wd;
    logic [9:0] hist_waddr;
    logic hist_wen;
    logic signed [47:0] hist_rd_q [0:3];
    logic [6:0] synth_ra [0:3];
    logic signed [31:0] synth_rd_q [0:3];
    logic [9:0] history_pos [0:7];

    logic [6:0] pcm_rp [0:7];
    logic [6:0] pcm_wp [0:7];
    logic [7:0] pcm_used [0:7];
    logic [35:0] pcm_rd_q [0:7];
    logic pcm_ready_q [0:7];
    logic [7:0] pcm_we;
    logic [6:0] pcm_wa;
    logic [35:0] pcm_wd;
    logic signed [17:0] voice_l [0:7];
    logic signed [17:0] voice_r [0:7];

    genvar pg;
    generate
        for (pg = 0; pg < 8; pg = pg + 1) begin : pack_voice_samples
            always_comb begin
                o_voice_l[18*pg +: 18] = voice_l[pg];
                o_voice_r[18*pg +: 18] = voice_r[pg];
            end
        end
    endgenerate

    typedef enum logic [6:0] {
        D_IDLE,
        D_CLEAR_HISTORY,
        D_START_META,
        D_START_STREAM,
        D_SYNC_REQ,
        D_SYNC_CHECK,
        D_SYNC_BIT_REQ,
        D_SYNC_BIT_CHECK,
        D_VARIANT_REQ,
        D_VARIANT_GOT,
        D_AMMSL_REQ,
        D_AMMSL_GOT,
        D_FULL_REQ,
        D_FULL_GOT,
        D_SRATE_REQ,
        D_SRATE_GOT,
        D_LASTID_REQ,
        D_LASTID_GOT,
        D_STEREO_REQ,
        D_STEREO_GOT,
        D_STEXT_REQ,
        D_STEXT_GOT,
        D_PARAM_REQ,
        D_PARAM_GOT,
        D_SKIP3_REQ,
        D_SKIP3_GOT,
        D_SKIP1_REQ,
        D_SKIP1_GOT,
        D_BP_NEXT,
        D_BP_GOT,
        D_BP_VALUE,
        D_BP_ZERO,
        D_SCFSI_NEXT,
        D_SCFSI_GOT,
        D_SCF_NEXT,
        D_SCF_GOT,
        D_FRAME_READY,
        D_TRIP_NEXT,
        D_TRIP_GROUP_GOT,
        D_TRIP_GROUP_D0,
        D_TRIP_GROUP_D1,
        D_TRIP_RAW_REQ,
        D_TRIP_RAW_GOT,
        D_TRIP_DEQUANT,
        D_TRIP_SCALE,
        D_IDCT,
        D_IDCT_MAC,
        D_RESYN,
        D_RESYN_MAC,
        D_PCM_BASE,
        D_PCM_VOLUME,
        D_PCM_LEFT,
        D_PCM_RIGHT,
        D_PCM_WRITE,
        D_HISTORY_ADVANCE,
        D_HISTORY_COPY,
        D_YIELD,
        D_SS_SKIP,
        D_SS_DONE,
        D_GB,
        D_GB_WAIT
    } decode_state_t;
    decode_state_t dstate, gb_next_state;

    logic [2:0] dvoice;
    logic [2:0] scan_voice;
    logic [2:0] disable_scan;
    logic [9:0] clear_index;
    logic clear_then_start;
    logic clear_then_ss;
    logic [8:0] meta_entry;
    logic [10:0] sync_word;
    logic layer25;
    logic ammsl;
    logic [3:0] full_packets;
    logic [1:0] sample_rate_index;
    logic [1:0] last_packet_id;
    logic [1:0] stereo_mode;
    logic [5:0] parse_band;
    logic [2:0] scf_read_count;
    logic [5:0] scf_band;
    logic [5:0] trip_band;
    logic [1:0] trip_raw_index;
    logic [16:0] trip_raw [0:2];
    logic [9:0] trip_c;
    logic [3:0] trip_steps;
    logic signed [47:0] dequant_q;
    logic [5:0] dct_i, dct_j;
    logic signed [95:0] accum_q;
    logic [5:0] rs_i;
    logic [4:0] rs_term;
    logic rs_half;
    logic signed [63:0] resyn_q;
    logic signed [16:0] pcm_base_q;
    logic signed [25:0] pcm_volume_q;
    logic signed [17:0] pcm_left_q;
    logic signed [17:0] pcm_right_q;
    logic [8:0] copy_index;
    logic [8:0] copy_index_q;
    logic [1:0] copy_bank_q;
    logic copy_valid_q;

    logic [5:0] gb_need;
    logic [31:0] gb_value;

    localparam integer MAC_LANES = 4;
    logic signed [47:0] mul_a [0:MAC_LANES-1];
    logic signed [47:0] mul_b [0:MAC_LANES-1];
    wire signed [95:0] mul_product [0:MAC_LANES-1];
    logic [9:0] rs_hist_index [0:MAC_LANES-1];
    logic [8:0] rs_filter_index [0:MAC_LANES-1];
    logic rs_negative [0:MAC_LANES-1];
    logic rs_valid [0:MAC_LANES-1];
    logic [1:0] rs_hbank_q [0:MAC_LANES-1];
    logic [1:0] rs_sbank_q [0:MAC_LANES-1];
    logic rs_negative_q [0:MAC_LANES-1];
    logic rs_valid_q [0:MAC_LANES-1];
    logic signed [47:0] rs_hist_lane [0:MAC_LANES-1];
    logic signed [31:0] rs_filter_lane [0:MAC_LANES-1];

    wire [7:0] selected_volume = i_volume2[8*dvoice +: 8];
    wire [7:0] selected_pan = i_pan[8*dvoice +: 8];
    wire [1:0] upper_step = segment_group[dvoice][3:2];
    wire [4:0] bp_lookup = bp_rd[4:0];
    // Grouped triplets: one shared divide/modulo stage, one division per cycle.
    // Grouped codes read 5/7/10 bits (CV1k_YMZ_BAND_CUBE_BITS[1|2|4]), so the
    // dividend is bounded by 1023 and both quotients stay inside 10 bits.
    // Divisor is only 3, 5 or 9: one multiply by a rounded-up reciprocal,
    // exact over the whole 10-bit dividend range, and rem = c - quot*divisor.
    wire [11:0] trip_recip = (trip_steps == 4'd3) ? 12'd683 :
                             (trip_steps == 4'd5) ? 12'd3277 : 12'd911;
    wire [21:0] trip_scaled = trip_c * trip_recip;
    wire [9:0] trip_quot = (trip_steps == 4'd3) ? trip_scaled[20:11] :
                           (trip_steps == 4'd5) ? {2'd0, trip_scaled[21:14]} :
                                                  {1'b0, trip_scaled[21:13]};
    wire [9:0] trip_quot_sh = (trip_steps == 4'd3) ? {trip_quot[8:0], 1'b0} :
                              (trip_steps == 4'd5) ? {trip_quot[7:0], 2'd0} :
                                                     {trip_quot[6:0], 3'd0};
    wire [9:0] trip_rem = trip_c - trip_quot - trip_quot_sh;
    wire [5:0] scale_index = (upper_step == 2'd0) ? scf_rd0 :
                             (upper_step == 2'd1) ? scf_rd1 : scf_rd2;
    wire [8:0] pan_left = applied_pan[dvoice][7] ? 9'd0
                                                 : (9'd128 - {1'b0, applied_pan[dvoice]});
    wire signed [97:0] mac_sum_wide =
        {{2{mul_product[0][95]}}, mul_product[0]} +
        {{2{mul_product[1][95]}}, mul_product[1]} +
        {{2{mul_product[2][95]}}, mul_product[2]} +
        {{2{mul_product[3][95]}}, mul_product[3]};
    wire signed [95:0] mac_sum = mac_sum_wide[95:0];
    wire signed [95:0] idct_sum = (dct_j == 0) ? mac_sum :
                                                       accum_q + mac_sum;
    assign o_stream_read_id = {1'b0, dvoice};
    assign o_stream_level_id = {1'b0, dvoice};
    // D_START_META is entered from D_IDLE or from the tail of D_CLEAR_HISTORY.
    assign o_meta_entry = (dstate == D_IDLE) ? {1'b0, i_phrase[8*scan_voice +: 8]}
                                             : meta_entry;

    task automatic CV1k_get_bits(input logic [5:0] count,
                                  input decode_state_t next_state);
        begin
            gb_need <= count;
            gb_next_state <= next_state;
            dstate <= D_GB;
        end
    endtask

    integer rl;
    always_comb begin : CV1k_resynthesis_addresses
        integer term_number;
        integer term_j;
        for (rl = 0; rl < MAC_LANES; rl = rl + 1) begin
            term_number = int'(rs_term) + rl;
            term_j = 0;
            rs_hist_index[rl] = 10'd0;
            rs_filter_index[rl] = 9'd0;
            rs_negative[rl] = 1'b0;
            rs_valid[rl] = 1'b0;
            if (rs_i == 16) begin
                if (term_number < 8) begin
                    term_j = term_number;
                    rs_hist_index[rl] = history_pos[dvoice] + 10'd32 +
                                        10'(term_j * 64);
                    rs_filter_index[rl] = 9'd48 + 9'(term_j * 64);
                    rs_negative[rl] = 1'b1;
                    rs_valid[rl] = 1'b1;
                end
            end else if (term_number < 16) begin
                term_j = term_number >> 1;
                rs_valid[rl] = 1'b1;
                if (rs_i < 16) begin
                    if ((term_number & 1) == 0) begin
                        rs_hist_index[rl] = history_pos[dvoice] + 10'd16 +
                                            {4'd0, rs_i} + 10'(term_j * 64);
                        rs_filter_index[rl] = {3'd0, rs_i} + 9'(term_j * 64);
                    end else begin
                        rs_hist_index[rl] = history_pos[dvoice] + 10'd48 -
                                            {4'd0, rs_i} + 10'(term_j * 64);
                        rs_filter_index[rl] = 9'd32 + {3'd0, rs_i} +
                                              9'(term_j * 64);
                        rs_negative[rl] = 1'b1;
                    end
                end else begin
                    if ((term_number & 1) == 0) begin
                        rs_hist_index[rl] = history_pos[dvoice] + 10'd48 -
                                            {4'd0, rs_i} + 10'(term_j * 64);
                        rs_filter_index[rl] = {3'd0, rs_i} + 9'(term_j * 64);
                    end else begin
                        rs_hist_index[rl] = history_pos[dvoice] + 10'd16 +
                                            {4'd0, rs_i} + 10'(term_j * 64);
                        rs_filter_index[rl] = 9'd32 + {3'd0, rs_i} +
                                              9'(term_j * 64);
                    end
                    rs_negative[rl] = 1'b1;
                end
            end
            // rs_i == 16 spaces the lanes exactly 64 apart, so lanes 0/2 and
            // 1/3 collide on one bank: issue the group as two halves.
            if ((rs_i == 16) &&
                ((rs_half && (rl < 2)) || (!rs_half && (rl >= 2))))
                rs_valid[rl] = 1'b0;
        end
    end

    genvar mg;
    generate
        for (mg = 0; mg < MAC_LANES; mg = mg + 1) begin : CV1k_shared_mac_lanes
            assign mul_product[mg] = mul_a[mg] * mul_b[mg];
        end
    endgenerate

    wire rs_issue = (dstate == D_RESYN);

    integer hb, hl;
    always_comb begin : CV1k_history_read_addresses
        for (hb = 0; hb < 4; hb = hb + 1) begin
            hist_ra[hb] = rs_issue ? 11'd0 :
                          {dvoice, 1'b0, copy_index[8:7], copy_index[4:0]};
            synth_ra[hb] = 7'd0;
            for (hl = 0; hl < MAC_LANES; hl = hl + 1) begin
                hist_ra[hb] = hist_ra[hb] |
                    ((rs_issue && rs_valid[hl] &&
                      rs_hist_index[hl][6:5] == 2'(hb)) ?
                     {dvoice, rs_hist_index[hl][9:7], rs_hist_index[hl][4:0]} :
                     11'd0);
                synth_ra[hb] = synth_ra[hb] |
                    ((rs_issue && rs_valid[hl] &&
                      rs_filter_index[hl][6:5] == 2'(hb)) ?
                     {rs_filter_index[hl][8:7], rs_filter_index[hl][4:0]} :
                     7'd0);
            end
        end
    end

    always_comb begin : CV1k_history_write_port
        hist_waddr = 10'd0;
        hist_wd = 48'sd0;
        hist_wen = 1'b0;
        case (dstate)
        D_CLEAR_HISTORY: begin
            hist_waddr = clear_index;
            hist_wen = 1'b1;
        end
        D_IDCT_MAC: begin
            hist_waddr = history_pos[dvoice] + {4'd0, dct_i};
            hist_wd = $signed(idct_sum[77:30]);
            hist_wen = (dct_j == 28);
        end
        D_HISTORY_COPY: begin
            hist_waddr = 10'd544 + {1'b0, copy_index_q};
            hist_wd = hist_rd_q[copy_bank_q];
            hist_wen = copy_valid_q;
        end
        default: ;
        endcase
        hist_wa = {dvoice, hist_waddr[9:7], hist_waddr[4:0]};
        hist_we = 4'd0;
        hist_we[hist_waddr[6:5]] = hist_wen;
    end

        // Write and read in SEPARATE enabled blocks: one block carrying both under
    // `if (i_ce)` is silently decomposed into flops by Quartus 17 in this
    // module (measured 2026-09-09: 482k registers, no message); split, it
    // infers the M10K again and is cycle-identical.
genvar hbg;
    generate
        for (hbg = 0; hbg < 4; hbg = hbg + 1) begin : CV1k_history_banks
            (* ramstyle = "M10K" *) logic signed [47:0] mem [0:2047];
            always_ff @(posedge i_clk) if (i_ce && hist_we[hbg])
                mem[hist_wa] <= hist_wd;
            always_ff @(posedge i_clk) if (i_ce)
                hist_rd_q[hbg] <= mem[hist_ra[hbg]];
        end
    endgenerate

    (* romstyle = "M10K" *) logic signed [31:0] synth_rom0 [0:127];
    (* romstyle = "M10K" *) logic signed [31:0] synth_rom1 [0:127];
    (* romstyle = "M10K" *) logic signed [31:0] synth_rom2 [0:127];
    (* romstyle = "M10K" *) logic signed [31:0] synth_rom3 [0:127];
    integer sr;
    initial begin
        for (sr = 0; sr < 128; sr = sr + 1) begin
            synth_rom0[sr] = CV1k_YMZ_SYNTH_QB0[sr];
            synth_rom1[sr] = CV1k_YMZ_SYNTH_QB1[sr];
            synth_rom2[sr] = CV1k_YMZ_SYNTH_QB2[sr];
            synth_rom3[sr] = CV1k_YMZ_SYNTH_QB3[sr];
        end
    end

    always_ff @(posedge i_clk) if (i_ce) begin
        synth_rd_q[0] <= synth_rom0[synth_ra[0]];
        synth_rd_q[1] <= synth_rom1[synth_ra[1]];
        synth_rd_q[2] <= synth_rom2[synth_ra[2]];
        synth_rd_q[3] <= synth_rom3[synth_ra[3]];
    end

    always_comb begin : CV1k_subband_write_port
        sub_wd = 48'sd0;
        sub_we = 4'd0;
        sub_wa = {dvoice, trip_raw_index, trip_band[4:2]};
        case (dstate)
        D_TRIP_NEXT:
            sub_we[trip_band[1:0]] = (trip_band < 6'd32) && (bp_rd == 0);
        D_TRIP_SCALE: begin
            sub_wd = $signed(mul_product[0][77:30]);
            sub_we[trip_band[1:0]] = 1'b1;
        end
        default: ;
        endcase
    end

    assign sub_ra = {dvoice, lower_step[dvoice], dct_j[4:2]};

        // Write and read in SEPARATE enabled blocks: one block carrying both under
    // `if (i_ce)` is silently decomposed into flops by Quartus 17 in this
    // module (measured 2026-09-09: 482k registers, no message); split, it
    // infers the M10K again and is cycle-identical.
genvar sbg;
    generate
        for (sbg = 0; sbg < 4; sbg = sbg + 1) begin : CV1k_subband_banks
            (* ramstyle = "M10K" *) logic signed [47:0] mem [0:255];
            always_ff @(posedge i_clk) if (i_ce && sub_we[sbg])
                mem[sub_wa] <= sub_wd;
            always_ff @(posedge i_clk) if (i_ce)
                sub_rd_q[sbg] <= mem[sub_ra];
        end
    endgenerate

    (* romstyle = "MLAB" *) logic signed [5:0] bp_rom [0:5*32*17-1];
    logic signed [5:0] bp_value_q;
    integer br;
    initial begin
        for (br = 0; br < 5*32*17; br = br + 1)
            bp_rom[br] = CV1k_YMZ_BP_VALUE[br];
    end

    wire [11:0] bp_rom_addr = 12'(param_index[dvoice]) * 12'd544 +
                              12'(parse_band) * 12'd17 +
                              12'(gb_value[4:0]);

    always_ff @(posedge i_clk) if (i_ce)
        bp_value_q <= bp_rom[bp_rom_addr];

    wire [2:0] bp_bits_sel =
        CV1k_YMZ_BP_BITS[param_index[dvoice]*32 + parse_band];
    wire [7:0] bp_wa = {dvoice, parse_band[4:0]};
    wire [7:0] scf_wa = {dvoice, scf_band[4:0]};

    always_comb begin : CV1k_band_table_ports
        bp_ra = {dvoice, trip_band[4:0]};
        bp_we = 1'b0;
        bp_wd = 9'd0;
        si_we = 1'b0;
        si_wd = 2'd0;
        scf_we = 3'd0;
        case (dstate)
        D_BP_NEXT: bp_we = (parse_band < total_bands[dvoice]) &&
                           (bp_bits_sel == 0);
        D_BP_VALUE: begin
            bp_we = 1'b1;
            bp_wd = 9'(bp_value_q);
        end
        D_BP_ZERO: bp_we = (parse_band < 32);
        D_SCFSI_NEXT: begin
            bp_ra = {dvoice, parse_band[4:0]};
            si_we = (parse_band < total_bands[dvoice]) && (bp_rd == 0);
        end
        D_SCFSI_GOT: begin
            si_we = 1'b1;
            si_wd = gb_value[1:0];
        end
        D_SCF_NEXT: begin
            bp_ra = {dvoice, scf_band[4:0]};
            scf_we = ((scf_band < total_bands[dvoice]) && (bp_rd == 0)) ?
                     3'b111 : 3'b000;
        end
        D_SCF_GOT: begin
            case (si_rd)
            2'd0: scf_we = (scf_read_count == 0) ? 3'b001 :
                           (scf_read_count == 1) ? 3'b010 : 3'b100;
            2'd1: scf_we = (scf_read_count == 0) ? 3'b011 : 3'b100;
            2'd2: scf_we = 3'b111;
            default: scf_we = (scf_read_count == 0) ? 3'b001 : 3'b110;
            endcase
        end
        default: ;
        endcase
    end

    wire [5:0] scf_wd = (dstate == D_SCF_GOT) ? gb_value[5:0] : 6'd0;

    assign bp_rd = band_param_mem[bp_ra];
    assign si_rd = scfsi_mem[{dvoice, scf_band[4:0]}];
    assign scf_rd0 = scf_mem0[{dvoice, trip_band[4:0]}];
    assign scf_rd1 = scf_mem1[{dvoice, trip_band[4:0]}];
    assign scf_rd2 = scf_mem2[{dvoice, trip_band[4:0]}];

    always_ff @(posedge i_clk) if (i_ce) begin
        if (bp_we) band_param_mem[bp_wa] <= bp_wd;
        if (si_we) scfsi_mem[bp_wa] <= si_wd;
        if (scf_we[0]) scf_mem0[scf_wa] <= scf_wd;
        if (scf_we[1]) scf_mem1[scf_wa] <= scf_wd;
        if (scf_we[2]) scf_mem2[scf_wa] <= scf_wd;
        if (dstate == D_YIELD) bb_mem[dvoice] <= {bc_q, bb_q};
    end

    (* romstyle = "M10K" *) logic [127:0] cos_rom [0:255];
    integer cr;
    initial begin
        for (cr = 0; cr < 256; cr = cr + 1)
            cos_rom[cr] = CV1k_YMZ_COS_Q4[cr];
    end

    always_ff @(posedge i_clk) if (i_ce)
        cos_rd_q <= cos_rom[{dct_i[4:0], dct_j[4:2]}];

    integer cl;
    always_comb begin : CV1k_resynthesis_lane_mux
        for (cl = 0; cl < MAC_LANES; cl = cl + 1) begin
            case (rs_hbank_q[cl])
            2'd0: rs_hist_lane[cl] = hist_rd_q[0];
            2'd1: rs_hist_lane[cl] = hist_rd_q[1];
            2'd2: rs_hist_lane[cl] = hist_rd_q[2];
            default: rs_hist_lane[cl] = hist_rd_q[3];
            endcase
            case (rs_sbank_q[cl])
            2'd0: rs_filter_lane[cl] = synth_rd_q[0];
            2'd1: rs_filter_lane[cl] = synth_rd_q[1];
            2'd2: rs_filter_lane[cl] = synth_rd_q[2];
            default: rs_filter_lane[cl] = synth_rd_q[3];
            endcase
        end
    end

    integer ml;
    always_comb begin
        for (ml = 0; ml < MAC_LANES; ml = ml + 1) begin
            mul_a[ml] = 48'sd0;
            mul_b[ml] = 48'sd0;
        end
        case (dstate)
        D_TRIP_DEQUANT: begin
            mul_a[0] = $signed({31'd0, trip_raw[trip_raw_index]});
            mul_b[0] = CV1k_YMZ_BAND_MUL_Q[bp_lookup];
        end
        D_TRIP_SCALE: begin
            mul_a[0] = dequant_q[47:0];
            mul_b[0] = {{15{CV1k_YMZ_SCALE_Q[scale_index][32]}},
                        CV1k_YMZ_SCALE_Q[scale_index]};
        end
        D_IDCT_MAC: begin
            for (ml = 0; ml < MAC_LANES; ml = ml + 1) begin
                mul_a[ml] = sub_rd_q[ml];
                mul_b[ml] = {{16{cos_rd_q[32*ml+31]}}, cos_rd_q[32*ml +: 32]};
            end
        end
        D_RESYN_MAC: begin
            for (ml = 0; ml < MAC_LANES; ml = ml + 1) begin
                if (rs_valid_q[ml]) begin
                    mul_a[ml] = rs_negative_q[ml] ? -rs_hist_lane[ml] :
                                                     rs_hist_lane[ml];
                    mul_b[ml] = {{16{rs_filter_lane[ml][31]}},
                                  rs_filter_lane[ml]};
                end
            end
        end
        D_PCM_VOLUME: begin
            mul_a[0] = {{31{pcm_base_q[16]}}, pcm_base_q};
            mul_b[0] = $signed({40'd0, applied_volume[dvoice]});
        end
        D_PCM_LEFT: begin
            mul_a[0] = {{22{pcm_volume_q[25]}}, pcm_volume_q};
            mul_b[0] = $signed({39'd0, pan_left});
        end
        D_PCM_RIGHT: begin
            mul_a[0] = {{22{pcm_volume_q[25]}}, pcm_volume_q};
            mul_b[0] = $signed({40'd0, applied_pan[dvoice]});
        end
        default: ;
        endcase
    end

    function automatic signed [16:0] CV1k_pcm_from_q30(input signed [63:0] value);
        logic signed [63:0] biased;
        logic signed [63:0] scaled;
        begin
            biased = value + 64'sd16384; // MAME: input*32768 + 0.5
            if (biased < 0)
                scaled = -((-biased) >>> 15);
            else
                scaled = biased >>> 15;
            if (scaled <= -32768)
                CV1k_pcm_from_q30 = -17'sd32768;
            else if (scaled >= 32767)
                CV1k_pcm_from_q30 = 17'sd32767;
            else
                CV1k_pcm_from_q30 = scaled[16:0];
        end
    endfunction

    // ---- Level A image, decoder region (words 0x40-0x5F, plus the rate bit
    // of the chip word 0x02).  Everything here is architectural: play state,
    // the frame restart point, the phrase start and its table index.  No
    // decoder internals (history, subbands, PCM FIFO, band tables, FSM) are
    // in the image - see docs/ymz_freeze_and_state.md.
    wire [2:0] ss_v = i_ss_addr[4:2];
    wire ss_voice_word = (i_ss_addr[7:5] == 3'b010);
    logic [7:0] ss_restartable, ss_ending;
    integer sv;
    always_comb begin
        for (sv = 0; sv < 8; sv = sv + 1) begin
            // a voice that has been given a restart but has not yet been
            // picked up by the scheduler is restartable too - that is the
            // state the image write leaves it in, and it is what the
            // restore sequencer reads back to re-prime the stream
            ss_restartable[sv] = ss_resume_pending[sv] ||
                                 (voice_active[sv] && !end_pending[sv] &&
                                  (voice_context[sv] != CTX_ENDED));
            ss_ending[sv] = voice_active[sv] &&
                            (end_pending[sv] || (voice_context[sv] == CTX_ENDED));
        end
    end
    always_comb begin
        o_ss_rdata = 32'd0;
        if (ss_voice_word) begin
            case (i_ss_addr[1:0])
            2'd0: o_ss_rdata = {2'd0, ss_ending[ss_v], stop_pending[ss_v],
                                start_pending[ss_v], ss_restartable[ss_v],
                                frame_bit[ss_v][2:0], frame_bit[ss_v][25:3]};
            2'd1: o_ss_rdata = {5'd0, atbl[ss_v], 1'b0, phrase_start[ss_v]};
            2'd2: o_ss_rdata = {18'd0, last_frame_number[ss_v], 2'd0,
                                frame_number[ss_v]};
            default: o_ss_rdata = 32'd0;
            endcase
        end else if (i_ss_addr == 8'h02) begin
            o_ss_rdata = {7'd0, o_rate_32k, 24'd0};
        end
    end

    integer v;
    integer pv, rq;
    logic push_pcm;
    logic [2:0] push_voice;
    logic pop_pcm [0:7];
    logic [3:0] underflow_inc;

    always_comb begin
        push_pcm = (dstate == D_PCM_WRITE);
        push_voice = dvoice;
        underflow_inc = 4'd0;
        for (pv = 0; pv < 8; pv = pv + 1) begin
            pop_pcm[pv] = i_sample_tick && voice_active[pv] &&
                          playback_started[pv] && pcm_ready_q[pv];
            if (i_sample_tick && voice_active[pv] && playback_started[pv] &&
                (pcm_used[pv] == 0) && !end_pending[pv])
                underflow_inc = underflow_inc + 4'd1;
        end
    end

    always_comb begin
        pcm_we = 8'd0;
        pcm_we[dvoice] = push_pcm;
        pcm_wa = pcm_wp[dvoice];
        pcm_wd = {pcm_right_q, pcm_left_q};
    end

    // Sample data is read one cycle ahead of the tick, so a same-address
    // read-during-write is never consumed: the FIFO was empty in that cycle
    // and pcm_ready_q gates the pop.
        // Write and read in SEPARATE enabled blocks: one block carrying both under
    // `if (i_ce)` is silently decomposed into flops by Quartus 17 in this
    // module (measured 2026-09-09: 482k registers, no message); split, it
    // infers the M10K again and is cycle-identical.
genvar pmg;
    generate
        for (pmg = 0; pmg < 8; pmg = pmg + 1) begin : CV1k_pcm_rams
            (* ramstyle = "M10K" *) logic [35:0] mem [0:PCM_DEPTH-1];
            always_ff @(posedge i_clk) if (i_ce && pcm_we[pmg])
                mem[pcm_wa] <= pcm_wd;
            always_ff @(posedge i_clk) if (i_ce)
                pcm_rd_q[pmg] <= mem[pcm_rp[pmg]];
        end
    endgenerate

    always_ff @(posedge i_clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            dstate <= D_IDLE;
            dvoice <= 3'd0;
            scan_voice <= 3'd0;
            disable_scan <= 3'd0;
            clear_index <= 10'd0;
            clear_then_start <= 1'b0;
            clear_then_ss <= 1'b0;
            sync_word <= 11'd0;
            layer25 <= 1'b0;
            ammsl <= 1'b0;
            full_packets <= 4'd0;
            sample_rate_index <= 2'd0;
            last_packet_id <= 2'd0;
            stereo_mode <= 2'd3;
            parse_band <= 6'd0;
            scf_read_count <= 3'd0;
            scf_band <= 6'd0;
            trip_band <= 6'd0;
            trip_raw_index <= 2'd0;
            trip_raw[0] <= 17'd0;
            trip_raw[1] <= 17'd0;
            trip_raw[2] <= 17'd0;
            trip_c <= 10'd0;
            trip_steps <= 4'd3;
            dequant_q <= 48'sd0;
            dct_i <= 6'd0;
            dct_j <= 6'd0;
            accum_q <= 96'sd0;
            rs_i <= 6'd0;
            rs_term <= 5'd0;
            rs_half <= 1'b0;
            resyn_q <= 64'sd0;
            pcm_base_q <= 17'sd0;
            pcm_volume_q <= 26'sd0;
            pcm_left_q <= 18'sd0;
            pcm_right_q <= 18'sd0;
            copy_index <= 9'd0;
            copy_index_q <= 9'd0;
            copy_bank_q <= 2'd0;
            copy_valid_q <= 1'b0;
            bb_q <= 64'd0;
            bc_q <= 7'd0;
            for (rq = 0; rq < MAC_LANES; rq = rq + 1) begin
                rs_hbank_q[rq] <= 2'd0;
                rs_sbank_q[rq] <= 2'd0;
                rs_negative_q[rq] <= 1'b0;
                rs_valid_q[rq] <= 1'b0;
            end
            gb_need <= 6'd0;
            gb_value <= 32'd0;
            gb_next_state <= D_IDLE;
            meta_entry <= 9'd0;
            o_stream_set <= 1'b0;
            o_stream_set_id <= 4'd0;
            o_stream_set_addr <= 23'd0;
            o_stream_disable <= 1'b0;
            o_stream_disable_id <= 4'd0;
            o_stream_read <= 1'b0;
            o_voice_done <= 8'd0;
            o_voice_valid <= 8'd0;
            o_underflows <= 32'd0;
            o_unsupported <= 1'b0;
            o_rate_32k <= 1'b0;
            for (v = 0; v < 8; v = v + 1) begin
                start_pending[v] <= 1'b0;
                stop_pending[v] <= 1'b0;
                disable_pending[v] <= 1'b0;
                voice_active[v] <= 1'b0;
                playback_started[v] <= 1'b0;
                end_pending[v] <= 1'b0;
                hist_initialized[v] <= 1'b0;
                last_block[v] <= 1'b0;
                voice_context[v] <= CTX_HEADER;
                phrase_start[v] <= 23'd0;
                atbl[v] <= 3'd0;
                applied_volume[v] <= 8'd0;
                applied_pan[v] <= 8'd64;
                param_index[v] <= 3'd0;
                total_bands[v] <= 6'd0;
                last_frame_number[v] <= 6'd0;
                frame_number[v] <= 6'd0;
                segment_group[v] <= 4'd0;
                lower_step[v] <= 2'd0;
                history_pos[v] <= 10'd512;
                pcm_rp[v] <= 7'd0;
                pcm_wp[v] <= 7'd0;
                pcm_used[v] <= 8'd0;
                pcm_ready_q[v] <= 1'b0;
                voice_l[v] <= 18'sd0;
                voice_r[v] <= 18'sd0;
                bb_addr[v] <= 23'd0;
                frame_bit[v] <= 26'd0;
                ss_resume_pending[v] <= 1'b0;
            end
        end else if (i_ce) begin
            o_stream_set <= 1'b0;
            o_stream_disable <= 1'b0;
            o_stream_read <= 1'b0;
            o_voice_done <= 8'd0;
            o_voice_valid <= 8'd0;

            if (disable_pending[disable_scan]) begin
                o_stream_disable <= 1'b1;
                o_stream_disable_id <= {1'b0, disable_scan};
                disable_pending[disable_scan] <= 1'b0;
            end
            disable_scan <= disable_scan + 3'd1;

            for (v = 0; v < 8; v = v + 1) begin
                pcm_ready_q[v] <= (pcm_used[v] != 0);
                if (i_voice_start[v]) begin
                    start_pending[v] <= 1'b1;
                    stop_pending[v] <= 1'b0;
                    end_pending[v] <= 1'b0;
                end
                if (i_voice_stop[v] && voice_active[v])
                    stop_pending[v] <= 1'b1;

                if (voice_active[v] && !playback_started[v] &&
                    ((pcm_used[v] >= 8'd64) ||
                     (end_pending[v] && pcm_used[v] != 0)))
                    playback_started[v] <= 1'b1;

                if (i_sample_tick) begin
                    if (voice_active[v] && playback_started[v] &&
                        pcm_ready_q[v]) begin
                        {voice_r[v], voice_l[v]} <= pcm_rd_q[v];
                        pcm_rp[v] <= pcm_rp[v] + 7'd1;
                        o_voice_valid[v] <= 1'b1;
                    end else begin
                        voice_l[v] <= 18'sd0;
                        voice_r[v] <= 18'sd0;
                    end
                end

                if (end_pending[v] &&
                    ((pcm_used[v] == 0) || (pop_pcm[v] && pcm_used[v] == 1))) begin
                    end_pending[v] <= 1'b0;
                    voice_active[v] <= 1'b0;
                    playback_started[v] <= 1'b0;
                    stop_pending[v] <= 1'b0;
                    o_voice_done[v] <= 1'b1;
                    disable_pending[v] <= 1'b1;
                end

                if (!(i_voice_start[v])) begin
                    case ({push_pcm && push_voice == v[2:0], pop_pcm[v]})
                    2'b10: pcm_used[v] <= pcm_used[v] + 8'd1;
                    2'b01: pcm_used[v] <= pcm_used[v] - 8'd1;
                    default: ;
                    endcase
                end
            end

            if (underflow_inc != 0)
                o_underflows <= o_underflows + {28'd0, underflow_inc};

            case (dstate)
            D_IDLE: begin
                {bc_q, bb_q} <= bb_mem[scan_voice];
                if (!i_ready) begin
                    scan_voice <= 3'd0;
                end else if (ss_resume_pending[scan_voice]) begin
                    // Level A restart: the stream was re-primed at the frame
                    // boundary while the core was frozen, so this is a plain
                    // start with the address already in place - clear the
                    // synthesis history, discard the sub-byte bits ahead of
                    // the sync word, and parse the frame's header normally.
                    dvoice <= scan_voice;
                    ss_resume_pending[scan_voice] <= 1'b0;
                    voice_active[scan_voice] <= 1'b1;
                    playback_started[scan_voice] <= 1'b0;
                    end_pending[scan_voice] <= 1'b0;
                    stop_pending[scan_voice] <= 1'b0;
                    start_pending[scan_voice] <= 1'b0;
                    pcm_rp[scan_voice] <= 7'd0;
                    pcm_wp[scan_voice] <= 7'd0;
                    pcm_used[scan_voice] <= 8'd0;
                    bb_q <= 64'd0;
                    bc_q <= 7'd0;
                    clear_index <= 10'd0;
                    clear_then_start <= 1'b0;
                    clear_then_ss <= 1'b1;
                    dstate <= D_CLEAR_HISTORY;
                    scan_voice <= scan_voice + 3'd1;
                end else if (start_pending[scan_voice]) begin
                    dvoice <= scan_voice;
                    start_pending[scan_voice] <= 1'b0;
                    voice_active[scan_voice] <= 1'b1;
                    playback_started[scan_voice] <= 1'b0;
                    end_pending[scan_voice] <= 1'b0;
                    stop_pending[scan_voice] <= 1'b0;
                    pcm_rp[scan_voice] <= 7'd0;
                    pcm_wp[scan_voice] <= 7'd0;
                    pcm_used[scan_voice] <= 8'd0;
                    meta_entry <= {1'b0, i_phrase[8*scan_voice +: 8]};
                    clear_index <= 10'd0;
                    clear_then_start <= 1'b1;
                    if (!hist_initialized[scan_voice] ||
                        ((!last_block[scan_voice]) &&
                         applied_volume[scan_voice] != i_volume2[8*scan_voice +: 8]))
                        dstate <= D_CLEAR_HISTORY;
                    else
                        dstate <= D_START_META;
                    scan_voice <= scan_voice + 3'd1;
                end else if (voice_active[scan_voice] && !end_pending[scan_voice] &&
                             pcm_used[scan_voice] <= 8'(PCM_DEPTH-32)) begin
                    dvoice <= scan_voice;
                    case (voice_context[scan_voice])
                    CTX_HEADER: dstate <= D_SYNC_REQ;
                    CTX_TRIPLETS: begin
                        trip_band <= 6'd0;
                        trip_raw_index <= 2'd0;
                        dstate <= D_TRIP_NEXT;
                    end
                    CTX_SYNTH: begin
                        dct_i <= 6'd0;
                        dct_j <= 6'd0;
                        accum_q <= 96'sd0;
                        dstate <= D_IDCT;
                    end
                    default: dstate <= D_YIELD;
                    endcase
                    scan_voice <= scan_voice + 3'd1;
                end else begin
                    scan_voice <= scan_voice + 3'd1;
                end
            end

            D_CLEAR_HISTORY: begin
                if (clear_index == 10'd1023) begin
                    hist_initialized[dvoice] <= 1'b1;
                    history_pos[dvoice] <= 10'd512;
                    dstate <= clear_then_start ? D_START_META :
                              (clear_then_ss ? D_SS_SKIP : D_YIELD);
                end else begin
                    clear_index <= clear_index + 10'd1;
                end
            end

            D_START_META: begin
                phrase_start[dvoice] <= {i_meta_data[14:8], i_meta_data[23:16],
                                         i_meta_data[31:24]};
                bb_addr[dvoice] <= {i_meta_data[14:8], i_meta_data[23:16],
                                    i_meta_data[31:24]};
                frame_bit[dvoice] <= {i_meta_data[14:8], i_meta_data[23:16],
                                      i_meta_data[31:24], 3'd0};
                atbl[dvoice] <= i_meta_data[6:4];
                o_stream_set <= 1'b1;
                o_stream_set_id <= {1'b0, dvoice};
                o_stream_set_addr <= {i_meta_data[14:8], i_meta_data[23:16],
                                      i_meta_data[31:24]};
                bb_q <= 64'd0;
                bc_q <= 7'd0;
                last_block[dvoice] <= 1'b0;
                voice_context[dvoice] <= CTX_HEADER;
                dstate <= D_YIELD;
            end

            D_SYNC_REQ: CV1k_get_bits(6'd12, D_SYNC_CHECK);
            D_SYNC_CHECK: begin
                sync_word <= gb_value[10:0];
                if (gb_value[11:0] == 12'hfff) begin
                    // the 12 bits just consumed ARE the sync word, so the
                    // frame starts 12 bits back from the next unread bit
                    frame_bit[dvoice] <= {bb_addr[dvoice], 3'd0} -
                                         {19'd0, bc_q} - 26'd12;
                    dstate <= D_VARIANT_REQ;
                end else
                    dstate <= D_SYNC_BIT_REQ;
            end
            D_SYNC_BIT_REQ: CV1k_get_bits(6'd1, D_SYNC_BIT_CHECK);
            D_SYNC_BIT_CHECK: begin
                sync_word <= {sync_word[9:0], gb_value[0]};
                if ({sync_word, gb_value[0]} == 12'hfff) begin
                    frame_bit[dvoice] <= {bb_addr[dvoice], 3'd0} -
                                         {19'd0, bc_q} - 26'd12;
                    dstate <= D_VARIANT_REQ;
                end else
                    dstate <= D_SYNC_BIT_REQ;
            end
            D_VARIANT_REQ: CV1k_get_bits(6'd3, D_VARIANT_GOT);
            D_VARIANT_GOT: begin
                if (gb_value[2:0] == 3'd2 || gb_value[2:0] == 3'd6) begin
                    layer25 <= gb_value[2:0] == 3'd2;
                    dstate <= D_AMMSL_REQ;
                end else begin
                    o_unsupported <= 1'b1;
                    end_pending[dvoice] <= 1'b1;
                    voice_context[dvoice] <= CTX_ENDED;
                    dstate <= D_YIELD;
                end
            end
            D_AMMSL_REQ: CV1k_get_bits(6'd1, D_AMMSL_GOT);
            D_AMMSL_GOT: begin ammsl <= gb_value[0]; dstate <= D_FULL_REQ; end
            D_FULL_REQ: CV1k_get_bits(6'd4, D_FULL_GOT);
            D_FULL_GOT: begin full_packets <= gb_value[3:0]; dstate <= D_SRATE_REQ; end
            D_SRATE_REQ: CV1k_get_bits(6'd2, D_SRATE_GOT);
            D_SRATE_GOT: begin sample_rate_index <= gb_value[1:0]; dstate <= D_LASTID_REQ; end
            D_LASTID_REQ: CV1k_get_bits(6'd2, D_LASTID_GOT);
            D_LASTID_GOT: begin last_packet_id <= gb_value[1:0]; dstate <= D_STEREO_REQ; end
            D_STEREO_REQ: CV1k_get_bits(6'd2, D_STEREO_GOT);
            D_STEREO_GOT: begin stereo_mode <= gb_value[1:0]; dstate <= D_STEXT_REQ; end
            D_STEXT_REQ: CV1k_get_bits(6'd2, D_STEXT_GOT);
            D_STEXT_GOT: begin
                if (stereo_mode != 2'd3) begin
                    o_unsupported <= 1'b1;
                    end_pending[dvoice] <= 1'b1;
                    voice_context[dvoice] <= CTX_ENDED;
                    dstate <= D_YIELD;
                end else if (ammsl) begin
                    param_index[dvoice] <= atbl[dvoice];
                    last_frame_number[dvoice] <= 6'd36;
                    dstate <= D_SKIP3_REQ;
                end else begin
                    last_frame_number[dvoice] <= 6'(3 * full_packets + last_packet_id);
                    dstate <= D_PARAM_REQ;
                end
            end
            D_PARAM_REQ: CV1k_get_bits(6'd3, D_PARAM_GOT);
            D_PARAM_GOT: begin param_index[dvoice] <= gb_value[2:0]; dstate <= D_SKIP1_REQ; end
            D_SKIP3_REQ: CV1k_get_bits(6'd3, D_SKIP3_GOT);
            D_SKIP3_GOT: dstate <= D_SKIP1_REQ;
            D_SKIP1_REQ: CV1k_get_bits(6'd1, D_SKIP1_GOT);
            D_SKIP1_GOT: begin
                if (param_index[dvoice] > 3'd4) begin
                    o_unsupported <= 1'b1;
                    end_pending[dvoice] <= 1'b1;
                    voice_context[dvoice] <= CTX_ENDED;
                    dstate <= D_YIELD;
                end else begin
                    total_bands[dvoice] <= 6'(CV1k_YMZ_TOTAL_BANDS[param_index[dvoice]]);
                    parse_band <= 6'd0;
                    dstate <= D_BP_NEXT;
                end
            end

            D_BP_NEXT: begin
                if (parse_band < total_bands[dvoice]) begin
                    if (bp_bits_sel == 0) begin
                        parse_band <= parse_band + 6'd1;
                    end else begin
                        CV1k_get_bits(6'(bp_bits_sel), D_BP_GOT);
                    end
                end else begin
                    dstate <= D_BP_ZERO;
                end
            end
            D_BP_GOT: dstate <= D_BP_VALUE;
            D_BP_VALUE: begin
                parse_band <= parse_band + 6'd1;
                dstate <= D_BP_NEXT;
            end
            D_BP_ZERO: begin
                if (parse_band < 32) begin
                    parse_band <= parse_band + 6'd1;
                end else begin
                    parse_band <= 6'd0;
                    dstate <= D_SCFSI_NEXT;
                end
            end
            D_SCFSI_NEXT: begin
                if (parse_band < total_bands[dvoice]) begin
                    if (bp_rd != 0)
                        CV1k_get_bits(6'd2, D_SCFSI_GOT);
                    else begin
                        parse_band <= parse_band + 6'd1;
                    end
                end else begin
                    scf_band <= 6'd0;
                    dstate <= D_SCF_NEXT;
                end
            end
            D_SCFSI_GOT: begin
                parse_band <= parse_band + 6'd1;
                dstate <= D_SCFSI_NEXT;
            end
            D_SCF_NEXT: begin
                if (scf_band >= total_bands[dvoice]) begin
                    dstate <= D_FRAME_READY;
                end else if (bp_rd == 0) begin
                    scf_band <= scf_band + 6'd1;
                end else begin
                    scf_read_count <= 3'd0;
                    CV1k_get_bits(6'd6, D_SCF_GOT);
                end
            end
            D_SCF_GOT: begin
                case (si_rd)
                2'd0: begin
                    if (scf_read_count == 2) begin
                        scf_band <= scf_band + 6'd1;
                        dstate <= D_SCF_NEXT;
                    end else begin
                        scf_read_count <= scf_read_count + 3'd1;
                        CV1k_get_bits(6'd6, D_SCF_GOT);
                    end
                end
                2'd1: begin
                    if (scf_read_count == 0) begin
                        scf_read_count <= 3'd1;
                        CV1k_get_bits(6'd6, D_SCF_GOT);
                    end else begin
                        scf_band <= scf_band + 6'd1;
                        dstate <= D_SCF_NEXT;
                    end
                end
                2'd2: begin
                    scf_band <= scf_band + 6'd1;
                    dstate <= D_SCF_NEXT;
                end
                default: begin
                    if (scf_read_count == 0) begin
                        scf_read_count <= 3'd1;
                        CV1k_get_bits(6'd6, D_SCF_GOT);
                    end else begin
                        scf_band <= scf_band + 6'd1;
                        dstate <= D_SCF_NEXT;
                    end
                end
                endcase
            end
            D_FRAME_READY: begin
                if (sample_rate_index == 2'd2)
                    o_rate_32k <= !layer25;
                else begin
                    o_unsupported <= 1'b1;
                    o_rate_32k <= 1'b0;
                end
                applied_volume[dvoice] <= selected_volume;
                applied_pan[dvoice] <= selected_pan;
                frame_number[dvoice] <= 6'd0;
                segment_group[dvoice] <= 4'd0;
                lower_step[dvoice] <= 2'd0;
                if (last_frame_number[dvoice] == 0) begin
                    last_block[dvoice] <= 1'b1;
                    if (i_loop[dvoice]) begin
                        o_stream_set <= 1'b1;
                        o_stream_set_id <= {1'b0, dvoice};
                        o_stream_set_addr <= phrase_start[dvoice];
                        bb_addr[dvoice] <= phrase_start[dvoice];
                        frame_bit[dvoice] <= {phrase_start[dvoice], 3'd0};
                        bb_q <= 64'd0;
                        bc_q <= 7'd0;
                        voice_context[dvoice] <= CTX_HEADER;
                    end else begin
                        end_pending[dvoice] <= 1'b1;
                        voice_context[dvoice] <= CTX_ENDED;
                    end
                    dstate <= D_YIELD;
                end else begin
                    trip_band <= 6'd0;
                    trip_raw_index <= 2'd0;
                    voice_context[dvoice] <= CTX_TRIPLETS;
                    dstate <= D_TRIP_NEXT;
                end
            end

            D_TRIP_NEXT: begin
                if (trip_band >= 32) begin
                    voice_context[dvoice] <= CTX_SYNTH;
                    dct_i <= 6'd0;
                    dct_j <= 6'd0;
                    accum_q <= 96'sd0;
                    dstate <= D_IDCT;
                end else if (bp_rd == 0) begin
                    // One write port per bank: zero the three planes in turn.
                    if (trip_raw_index == 2) begin
                        trip_raw_index <= 2'd0;
                        trip_band <= trip_band + 6'd1;
                    end else begin
                        trip_raw_index <= trip_raw_index + 2'd1;
                    end
                end else if (bp_rd == 1 || bp_rd == 2 || bp_rd == 4) begin
                    CV1k_get_bits(6'(CV1k_YMZ_BAND_CUBE_BITS[bp_rd[4:0]]),
                                   D_TRIP_GROUP_GOT);
                end else begin
                    trip_raw_index <= 2'd0;
                    dstate <= D_TRIP_RAW_REQ;
                end
            end
            D_TRIP_GROUP_GOT: begin
                trip_c <= gb_value[9:0];
                case (bp_rd)
                1: trip_steps <= 4'd3;
                2: trip_steps <= 4'd5;
                default: trip_steps <= 4'd9;
                endcase
                trip_raw_index <= 2'd0;
                dstate <= D_TRIP_GROUP_D0;
            end
            D_TRIP_GROUP_D0: begin
                trip_raw[0] <= 17'(trip_rem);
                trip_c <= trip_quot;
                dstate <= D_TRIP_GROUP_D1;
            end
            D_TRIP_GROUP_D1: begin
                trip_raw[1] <= 17'(trip_rem);
                trip_raw[2] <= 17'(trip_quot);
                dstate <= D_TRIP_DEQUANT;
            end
            D_TRIP_RAW_REQ:
                CV1k_get_bits(6'(CV1k_YMZ_BAND_BITS[bp_rd[4:0]]),
                               D_TRIP_RAW_GOT);
            D_TRIP_RAW_GOT: begin
                trip_raw[trip_raw_index] <= gb_value[16:0];
                if (trip_raw_index == 2) begin
                    trip_raw_index <= 2'd0;
                    dstate <= D_TRIP_DEQUANT;
                end else begin
                    trip_raw_index <= trip_raw_index + 2'd1;
                    dstate <= D_TRIP_RAW_REQ;
                end
            end
            D_TRIP_DEQUANT: begin
                dequant_q <= mul_product[0][47:0] +
                             CV1k_YMZ_BAND_ADD_Q[bp_lookup];
                dstate <= D_TRIP_SCALE;
            end
            D_TRIP_SCALE: begin
                if (trip_raw_index == 2) begin
                    trip_raw_index <= 2'd0;
                    trip_band <= trip_band + 6'd1;
                    dstate <= D_TRIP_NEXT;
                end else begin
                    trip_raw_index <= trip_raw_index + 2'd1;
                    dstate <= D_TRIP_DEQUANT;
                end
            end

            D_IDCT: dstate <= D_IDCT_MAC;
            D_IDCT_MAC: begin
                if (dct_j == 0)
                    accum_q <= mac_sum;
                else
                    accum_q <= accum_q + mac_sum;
                dstate <= D_IDCT;
                if (dct_j == 28) begin
                    dct_j <= 6'd0;
                    accum_q <= 96'sd0;
                    if (dct_i == 31) begin
                        rs_i <= 6'd0;
                        rs_term <= 5'd0;
                        dstate <= D_RESYN;
                    end else begin
                        dct_i <= dct_i + 6'd1;
                    end
                end else begin
                    dct_j <= dct_j + 6'd4;
                end
            end

            D_RESYN: begin
                for (rq = 0; rq < MAC_LANES; rq = rq + 1) begin
                    rs_hbank_q[rq] <= rs_hist_index[rq][6:5];
                    rs_sbank_q[rq] <= rs_filter_index[rq][6:5];
                    rs_negative_q[rq] <= rs_negative[rq];
                    rs_valid_q[rq] <= rs_valid[rq];
                end
                dstate <= D_RESYN_MAC;
            end
            D_RESYN_MAC: begin : resynthesis
                logic signed [95:0] next_acc;
                logic final_group;
                logic last_half;
                next_acc = (rs_term == 0 && !rs_half) ? mac_sum :
                                                        accum_q + mac_sum;
                last_half = (rs_i != 16) || rs_half;
                final_group = last_half &&
                              ((rs_i == 16) ? (rs_term == 4) : (rs_term == 12));
                accum_q <= next_acc;
                if (final_group) begin
                    resyn_q <= $signed(next_acc[93:30]);
                    accum_q <= 96'sd0;
                    rs_term <= 5'd0;
                    rs_half <= 1'b0;
                    dstate <= D_PCM_BASE;
                end else begin
                    if (last_half) begin
                        rs_term <= rs_term + 5'd4;
                        rs_half <= 1'b0;
                    end else begin
                        rs_half <= 1'b1;
                    end
                    dstate <= D_RESYN;
                end
            end
            D_PCM_BASE: begin
                pcm_base_q <= CV1k_pcm_from_q30(resyn_q);
                dstate <= D_PCM_VOLUME;
            end
            D_PCM_VOLUME: begin
                pcm_volume_q <= $signed(mul_product[0][32:7]);
                dstate <= D_PCM_LEFT;
            end
            D_PCM_LEFT: begin
                pcm_left_q <= $signed(mul_product[0][24:7]);
                dstate <= D_PCM_RIGHT;
            end
            D_PCM_RIGHT: begin
                pcm_right_q <= $signed(mul_product[0][24:7]);
                dstate <= D_PCM_WRITE;
            end
            D_PCM_WRITE: begin
                pcm_wp[dvoice] <= pcm_wp[dvoice] + 7'd1;
                if (rs_i == 31) begin
                    dstate <= D_HISTORY_ADVANCE;
                end else begin
                    rs_i <= rs_i + 6'd1;
                    rs_term <= 5'd0;
                    accum_q <= 96'sd0;
                    dstate <= D_RESYN;
                end
            end
            D_HISTORY_ADVANCE: begin
                frame_number[dvoice] <= frame_number[dvoice] + 6'd1;
                if (history_pos[dvoice] == 0) begin
                    copy_index <= 9'd0;
                    dstate <= D_HISTORY_COPY;
                end else begin
                    history_pos[dvoice] <= history_pos[dvoice] - 10'd32;
                    dstate <= D_YIELD;
                end

                if ((frame_number[dvoice] + 6'd1 == last_frame_number[dvoice]) ||
                    (frame_number[dvoice] == 6'd35)) begin
                    last_block[dvoice] <= (frame_number[dvoice] + 6'd1 < 6'd36);
                    if (stop_pending[dvoice] || frame_number[dvoice] + 6'd1 < 6'd36) begin
                        if (i_loop[dvoice] && !stop_pending[dvoice]) begin
                            o_stream_set <= 1'b1;
                            o_stream_set_id <= {1'b0, dvoice};
                            o_stream_set_addr <= phrase_start[dvoice];
                            bb_addr[dvoice] <= phrase_start[dvoice];
                            frame_bit[dvoice] <= {phrase_start[dvoice], 3'd0};
                            bb_q <= 64'd0;
                            bc_q <= 7'd0;
                            voice_context[dvoice] <= CTX_HEADER;
                        end else begin
                            end_pending[dvoice] <= 1'b1;
                            voice_context[dvoice] <= CTX_ENDED;
                        end
                    end else begin
                        voice_context[dvoice] <= CTX_HEADER;
                    end
                end else if (lower_step[dvoice] == 2) begin
                    lower_step[dvoice] <= 2'd0;
                    segment_group[dvoice] <= segment_group[dvoice] + 4'd1;
                    voice_context[dvoice] <= CTX_TRIPLETS;
                end else begin
                    lower_step[dvoice] <= lower_step[dvoice] + 2'd1;
                    voice_context[dvoice] <= CTX_SYNTH;
                end
            end
            D_HISTORY_COPY: begin
                copy_valid_q <= 1'b0;
                if (copy_index <= 9'd479) begin
                    copy_index_q <= copy_index;
                    copy_bank_q <= copy_index[6:5];
                    copy_valid_q <= 1'b1;
                    copy_index <= copy_index + 9'd1;
                end else begin
                    history_pos[dvoice] <= 10'd512;
                    dstate <= D_YIELD;
                end
            end
            D_YIELD: dstate <= D_IDLE;

            // Level A restart tail: the stream is primed at the byte holding
            // the frame's first sync bit, so drop the bits ahead of it and
            // let the ordinary CTX_HEADER path read the sync word.
            D_SS_SKIP: begin
                clear_then_ss <= 1'b0;
                last_block[dvoice] <= 1'b0;
                voice_context[dvoice] <= CTX_HEADER;
                if (frame_bit[dvoice][2:0] != 3'd0)
                    CV1k_get_bits({3'd0, frame_bit[dvoice][2:0]}, D_SS_DONE);
                else
                    dstate <= D_YIELD;
            end
            D_SS_DONE: dstate <= D_YIELD;

            D_GB: begin : get_bits
                logic [63:0] mask;
                if (bc_q >= {1'b0, gb_need}) begin
                    mask = (64'h1 << gb_need) - 64'd1;
                    gb_value <= 32'((bb_q >>
                                    (bc_q - {1'b0, gb_need})) & mask);
                    bc_q <= bc_q - gb_need;
                    dstate <= gb_next_state;
                end else begin
                    if (i_stream_read_ready) begin
                        o_stream_read <= 1'b1;
                        dstate <= D_GB_WAIT;
                    end
                end
            end
            D_GB_WAIT: begin
                if (i_stream_read_valid) begin
                    bb_q <= (bb_q << 8) |
                                      {56'd0, i_stream_read_data};
                    bc_q <= bc_q + 7'd8;
                    bb_addr[dvoice] <= bb_addr[dvoice] + 23'd1;
                    dstate <= D_GB;
                end
            end
            default: dstate <= D_IDLE;
            endcase
        end else if (i_ss_we) begin
            // Level A restore.  Frozen, so i_ce is low and this arm owns the
            // registers.  Any image write returns the scheduler to D_IDLE:
            // the frozen frame is abandoned, every restarting voice re-enters
            // through the D_IDLE resume branch above.
            dstate <= D_IDLE;
            scan_voice <= 3'd0;
            o_stream_set <= 1'b0;
            o_stream_disable <= 1'b0;
            o_stream_read <= 1'b0;
            o_voice_done <= 8'd0;
            o_voice_valid <= 8'd0;
            bb_q <= 64'd0;
            bc_q <= 7'd0;
            if (i_ss_addr == 8'h02)
                o_rate_32k <= i_ss_wdata[24];
            if (ss_voice_word) begin
                case (i_ss_addr[1:0])
                2'd0: begin
                    bb_addr[ss_v] <= i_ss_wdata[22:0];
                    frame_bit[ss_v] <= {i_ss_wdata[22:0], i_ss_wdata[25:23]};
                    ss_resume_pending[ss_v] <= i_ss_wdata[26];
                    start_pending[ss_v] <= i_ss_wdata[27];
                    stop_pending[ss_v] <= i_ss_wdata[28];
                    end_pending[ss_v] <= i_ss_wdata[29];
                    voice_active[ss_v] <= i_ss_wdata[29];
                    voice_context[ss_v] <= i_ss_wdata[29] ? CTX_ENDED
                                                          : CTX_HEADER;
                    playback_started[ss_v] <= 1'b0;
                    hist_initialized[ss_v] <= 1'b0;
                    last_block[ss_v] <= 1'b0;
                    disable_pending[ss_v] <= 1'b0;
                    pcm_rp[ss_v] <= 7'd0;
                    pcm_wp[ss_v] <= 7'd0;
                    pcm_used[ss_v] <= 8'd0;
                    pcm_ready_q[ss_v] <= 1'b0;
                    voice_l[ss_v] <= 18'sd0;
                    voice_r[ss_v] <= 18'sd0;
                end
                2'd1: begin
                    phrase_start[ss_v] <= i_ss_wdata[22:0];
                    atbl[ss_v] <= i_ss_wdata[26:24];
                end
                2'd2: begin
                    frame_number[ss_v] <= i_ss_wdata[5:0];
                    last_frame_number[ss_v] <= i_ss_wdata[13:8];
                end
                default: ;
                endcase
            end
        end
    end

`ifndef SYNTHESIS
    always_ff @(posedge i_clk) if (i_ce) begin
        /* verilator lint_off SYNCASYNCNET */
        if (i_rst_n && push_pcm && pcm_used[push_voice] == 8'(PCM_DEPTH))
            $fatal(2, "[CV1k_ymz770c_decoder] PCM FIFO overflow");
        if (i_rst_n && bc_q > 63)
            $fatal(2, "[CV1k_ymz770c_decoder] bit reservoir overflow");
        if (i_rst_n && (dstate == D_IDCT) && (dct_j[1:0] != 0 || dct_i > 31))
            $fatal(2, "[CV1k_ymz770c_decoder] IDCT lane alignment");
        if (i_rst_n && (dstate == D_TRIP_NEXT) && (trip_band < 6'd32) &&
            (bp_rd > 9'd17))
            $fatal(2, "[CV1k_ymz770c_decoder] band parameter %0d out of range",
                   bp_rd);
        if (i_rst_n && rs_issue) begin
            for (int la = 0; la < MAC_LANES; la = la + 1) begin
                if (rs_valid[la] && (rs_hist_index[la] < 10'd16 ||
                                     rs_hist_index[la] > 10'd1008))
                    $fatal(2, "[CV1k_ymz770c_decoder] history index %0d",
                           rs_hist_index[la]);
                for (int lb = 0; lb < MAC_LANES; lb = lb + 1)
                    if (la != lb && rs_valid[la] && rs_valid[lb] &&
                        (rs_hist_index[la][6:5] == rs_hist_index[lb][6:5] ||
                         rs_filter_index[la][6:5] == rs_filter_index[lb][6:5]))
                        $fatal(2, "[CV1k_ymz770c_decoder] resynthesis bank conflict");
            end
        end
        /* verilator lint_on SYNCASYNCNET */
    end
`endif

endmodule

`default_nettype wire
