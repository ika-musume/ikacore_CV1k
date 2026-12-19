`default_nettype none
//============================================================================
// blit_video.sv - CV1000-B video scanout                  [H5 / I-3.1/2/3]
//
// Sync generator + line fetcher + scroll latch + vsync IRQ2 source, per
// blitter_detail.md §9 with the PROVISIONAL parameter set (every value
// below is a working assumption until the M-1/M-2/M-7/M-11 measurements):
//
//   dot clock 6.4 MHz = VCLK/12   -> 1 dot = 12 VCLK = exactly 8 CKIO
//   HTOTAL 407 dots (= 4884 VCLK = 3256 CKIO per line, 63.594 us)
//   VTOTAL 262 lines -> frame = 853,072 CKIO = 60.0184 Hz
//   visible 320x240 at dot HACT_START..+319, line 0..239
//   vsync/IRQ2 at line VSYNC_LINE dot 0 (position = M-2, provisional)
//
// Everything counts on i_CLK + i_CKIO_PCEN (standing rule: no derived
// clocks).  The 12.8 MHz integer clock family makes every video quantity
// an exact CKIO count - the same zero-drift arithmetic the H4 governor
// uses for its half-VCLK time base.
//
// LINE FETCHER (P6, [REF] docs/p6_census.md §A/§B/§C - the reference's own
// measured law, docs/p6_design.md D1-D5): at every line start (free-running
// cadence, also during vblank and while the blitter idles):
//   1. latch SCROLL_X/Y (the reference samples both once per line, at its
//      fill's own PH_ENTRY; line start is the same once-per-line quantity);
//   2. fetch 11 tiles = 352 px: 88 4-px beats from
//      y_v = (scroll_y + line) & 4095, x = (4*scroll_x[12:2] + n*4) & 8191
//      into the line buffer, read back from index 0 (census §A.4/§A.5: the
//      scroll's 4-px phase lives entirely in the fetch START ADDRESS, never
//      in the readout index, and SCROLL_X[1:0] is connected to nothing on
//      the hardware - horizontal scroll is 4-px granular, effective offset
//      4*SCROLL_X[12:2]).  Only entries 0..79 (320 px) are ever displayed;
//      the rest is scroll margin;
//   3. hold o_steal for exactly (175 - p) reference core clocks,
//      p = SCROLL_X[4:2] (census §B.1) = 350 - 2p i_CLK_VRAM cycles
//      (153.6 MHz = exactly 2x the 76.8 MHz reference core, so the count is
//      EXACT for every p), starting at dot (401 + HSYNC_POS) mod 407 + 4
//      CKIO = the reference's own fill instant, its dot 321+HSYNC_POS
//      (census §A.1/§B.2).  The top level gates the draw engine's write
//      channel (i_wr_rdy) with it: scanout owns the memory, the engine
//      stalls on its EXISTING backpressure port - exactly the reference's
//      preemption shape (census §B.3: no priority arbiter, no bandwidth
//      debit).  Real command-level arbitration is the DDR3 adapter's job
//      behind these same channels; only the stall window is modeled here.
//
// o_hline (one pulse per line, at dot 0) re-anchors the H4 governor's
// boundary register.  Since P6 it is NOT the steal instant any more (D3) -
// and it must not move: it is the gov2/H4 boundary anchor.
// Line 0 right after reset has no preceding line-start pulse, so its
// buffer content is stale (all-black VRAM at power-up: benign).
//
// Synthesis notes (c102 merge 2026-07-26: the module is two-domain):
//   * i_CLK = c102/CKIO domain - counters, steal, sync face, scroll latch,
//     display readout; i_scroll_*/i_irq_ack arrive same-domain from
//     blit_regs, o_hline feeds the governor same-domain;
//   * i_CLK_VRAM = 153.6 MHz - the PREFETCH=1 o_lf_* face + line_mem write
//     port (line_mem is a dual-clock M10K) AND, since P6, the steal
//     countdown (its consumer is VRAM-plane and 153.6 is the only grid on
//     which the reference's 175-p core clocks are an exact integer); the
//     line-start kick and the steal launch each cross on their own toggle
//     sync below (hl_tgl / st_tgl).
//
// PREFETCH=1 (H7a, the second approved core touch): behind the shared DDR3
// port a line fetch is a ~0.7 us train that can be delayed a whole batch
// train (~5-8 us), so fetch-at-line-start cannot feed the same line's
// readout.  This mode double-buffers the line: at the start of line n the
// fetcher requests line n+1's 352-px window as ONE train (o_lf_req pulse +
// o_lf_y/o_lf_x0; data returns on i_lf_dvld) into the fill buffer while the
// readout scans the other buffer, swap at line start.  ALL timing outputs
// (o_hline / o_vsync / o_steal / o_px_de cadence) are untouched - only the
// VRAM-sampling instant of a line moves one hline earlier, invisible on
// real content (games draw only to the non-displayed window,
// FINDINGS.md §1) and absorbed as the fetch-vs-scanout race margin.
// Scroll for a line is latched one line early for the same reason.  The
// beat-wise o_vrd channel is idle in this mode (and the o_lf face in the
// default mode) - the board sim stays bit-identical with PREFETCH=0.
//============================================================================
module blit_video #(
    parameter int unsigned HTOTAL_DOT = 407,   // dots per line (P-30)
    parameter int unsigned HACT_START = 80,    // first visible dot (provisional)
    parameter int unsigned HACT       = 320,
    parameter int unsigned VTOTAL     = 262,
    parameter int unsigned VACT       = 240,   // visible lines 0..239
    parameter int unsigned VSYNC_LINE = 240,   // IRQ2 line (provisional, M-2)
    parameter int unsigned DOT_CKIO   = 8,     // 1 dot = 8 CKIO (P-30)
    parameter bit          PREFETCH   = 1'b0   // H7a: 1-hline train prefetch
    // H7b.6 sync-face porch split (M-1/M-2 RESOLVED, [REF]
    // docs/video_timing_comparison.md P1-P4: derived from the recovered
    // reference's cv1k_vid_timing, not a guess; P3/P4 below wire it to
    // the live 0x38/0x3c registers, so the porch split is no longer a
    // module parameter - both sync pins now the SAME formula the
    // registers' own reset defaults reproduce).  Line: sync at dots
    // [f(pos), +29) inside the 87-dot blanking (split 7+80
    // around the hcnt wrap, HACT_START=80 offset) = front porch pos+1
    // dots / sync 29 (3.625 us) / back porch 57-pos - default pos=16
    // (reg 0x38 reset) gives FP=17/BP=41, matching the reference exactly.
    // Frame: sync at lines [240+pos, +3) inside the 22-line vblank =
    // front porch pos lines / sync 3 / back porch 19-pos - default pos=3
    // (reg 0x3c reset) gives FP=3/BP=16, measured against the DAC-gating
    // LATCHED vt_blank boundary (line 240 in this module's own vcnt
    // numbering - VACT already anchors it, docs/video_timing_comparison
    // .md P2).
)(
    input  wire        i_CLK,
    input  wire        i_CKIO_PCEN,
    input  wire        i_RST_n,

    // H9 free-running video time base (MiSTer): the dot/line/frame
    // counters, the sync face, the line-start events, the steal window
    // and the PREFETCH=1 line store run on THIS rail, not i_RST_n - the
    // framework needs the core's sync while an MRA download holds the
    // blit stack and across an OSD/button reset (ikacore_CV1k.sv
    // vid_rst_n: released with the first POR, then held forever).  Pixel
    // DATA and the vb_ack/IRQ2 level keep i_RST_n, so a held blitter
    // shows black with live sync instead of a stale line pair.  Rigs
    // with no such distinction tie this to i_RST_n.
    input  wire        i_RST_VID_n,

    // c102 merge (2026-07-26): i_CLK is the c102/CKIO domain (sync gen,
    // scroll latch, line_buf readout - every timing output keeps its
    // CKIO-grid instant).  The PREFETCH=1 fill side (o_lf_* face +
    // line_mem write port) lives on i_CLK_VRAM, the 153.6 MHz harness
    // domain, and so does the P6 steal countdown - i_CLK_VRAM is live in
    // BOTH prefetch modes since P6.
    input  wire        i_CLK_VRAM,
    input  wire        i_RST_VID_VRAM_n,  // vid rail, VRAM domain: the whole
                                          // VRAM side here is time base (the
                                          // steal countdown and, with the
                                          // sel/fill_half mirror, the line
                                          // store's fill half)
    input  wire        i_RST_VRAM_n,      // core rail, same domain - NOT a
                                          // reset here any more, just the
                                          // properly synchronized "blitter is
                                          // live" qualifier the fill side
                                          // parks on (PREFETCH=1)

    // live scroll registers from blit_regs (latched here per line)
    input  wire [15:0] i_scroll_x,
    input  wire [15:0] i_scroll_y,

    // P3/P4 (docs/video_timing_comparison.md): live HSYNC_POS (reg 0x38)
    // / VSYNC_POS (reg 0x3c), the SAME registers blit_gov's own vt_hsync
    // replica already honors (blit_gov.sv:242-243) - wiring them here
    // too closes that twin-vs-pin consistency gap (row 16/17).  Reset
    // defaults (blit_regs.sv: 6'd16 / 4'd3) reproduce the header comment's
    // default-position FP/sync/BP numbers bit-exactly.
    input  wire [5:0]  i_hsync_pos,
    input  wire [3:0]  i_vsync_pos,

    // H9b OSD picture-position trim (MiSTer, PRESENTATION ONLY - see the
    // saturating map below).  Two's complement, + moves the picture
    // RIGHT/DOWN.  Tie 0 for the reference geometry.
    input  wire [4:0]  i_hs_ofs,
    input  wire [4:0]  i_vs_ofs,

    // R9 screen flip (MiSTer OSD "Rotation,180", PRESENTATION ONLY): scan
    // the frame out 180-deg rotated - the fill side fetches row
    // (VACT-1 - line), the readout mirrors the 320-px window.  Purely a
    // data-path re-index: no timing output moves (sync/DE/steal/hline all
    // untouched), so VGA and HDMI flip together and the gov contract is
    // safe.  Quasi-static; frame-latched at vblank entry below so every
    // fetch for the coming frame (PREFETCH kicks the line-0 train at line
    // VTOTAL-1) and every readout of it agree - no half-flipped frame.
    input  wire        i_flip,

    // P5 (docs/video_timing_comparison.md): the LIVE reg 0x24 bit0 level
    // (blit_regs' o_irq_control[0], NOT the old write-pulse) - feeds the
    // F8/vb_ack law below verbatim from cv1k_irq_ack (reference :3722,
    // :3745): bit0=0 arms, the synced VSYNC rising edge loads vb_ack=1,
    // writing bit0=1 clears/holds vb_ack=0.
    input  wire        i_irq_ack,

    // VRAM scanout read channel (blit_vram_beh 3rd port, fixed-latency
    // hold contract, flat 25-bit pixel addresses like the engine's)
    output reg         o_vrd_req,
    output reg  [24:0] o_vrd_addr,
    input  wire [63:0] i_vrd_data,

    // PREFETCH=1 line-train face (CV1k_ddr3_harness video client; idle otherwise)
    output reg         o_lf_req,        // 1-cycle pulse: fetch one line window
    output reg  [11:0] o_lf_y,          // VRAM row
    output reg  [12:0] o_lf_x0,         // window start (4-px aligned, P6/D1)
    input  wire        i_lf_dvld,       // 88 words, in order
    input  wire [63:0] i_lf_data,

    // arbitration + timing-plane taps
    output wire        o_steal,          // scanout owns VRAM: stall engine writes
    output reg         o_hline,          // 1-cycle pulse per line (dot 0)
    output reg         o_vsync,          // 1-cycle pulse at VSYNC_LINE start

    // pixel stream (o_px valid for the 1-cycle o_px_de strobe, 320x240/frame)
    output reg         o_px_de,
    output reg  [15:0] o_px,

    // H7b.6 MiSTer video face: o_ce_pix is the 6.4 MHz dot CE (one i_CLK
    // cycle per dot, the cycle o_px/o_px_de update); o_hs/o_vs are the
    // porch-split sync pulses, registered on the same dot grid so the
    // whole face is sampled coherently at CE instants.  o_px_de doubles
    // as VGA_DE (it is exactly ~(hblank|vblank) at CE instants).
    // o_hb/o_vb are the blanking LEVELS on the same grid (the emu-side
    // video_mixer chain wants separate blanks, not DE): at every CE
    // instant ~(o_hb|o_vb) == o_px_de.
    output reg         o_ce_pix,
    output reg         o_hs,
    output reg         o_vs,
    output reg         o_hb,
    output reg         o_vb,

    // P5: F8/vb_ack level (reference cv1k_irq_ack's o_VB_ACK verbatim);
    // the consumer (blit_top) drives o_IRQ2_n = ~o_vb_ack (F8 = ~vb_ack).
    output wire        o_vb_ack,

    // SAVE-STATE face for the F8/IRQ2 pending level (2026-09-18,
    // docs/stateagent_peripheral_state.md; PERA image word 0x21F bit3,
    // routed here by blit_top's ss address decode).  Readout is o_vb_ack
    // itself; i_SS_VB_WE is a 1-cycle i_CLK strobe the agent issues only
    // while the SH-3 is parked.  The three vb_vs_s* sync stages are NOT in
    // the image: they track the FREE-RUNNING o_vs (presentation, which the
    // save deliberately does not carry) and re-derive in 3 cycles, so
    // writing a stale phase into them could only fabricate an edge.
    input  wire        i_SS_VB_WE,
    input  wire        i_SS_VB_WDATA
);

    // ---------------------------------------------------------------------
    // counters: ckio_div 0..DOT_CKIO-1 / hcnt 0..HTOTAL-1 / vcnt 0..VTOTAL-1
    // ---------------------------------------------------------------------
    reg [2:0]  ckio_div;
    reg [8:0]  hcnt /*verilator public_flat_rd*/;
    reg [8:0]  vcnt /*verilator public_flat_rd*/;

    wire dot_ce    = i_CKIO_PCEN && (ckio_div == 3'(DOT_CKIO - 1));
    wire line_last = (hcnt == 9'(HTOTAL_DOT - 1));

    always_ff @(posedge i_CLK or negedge i_RST_VID_n) begin
        if (!i_RST_VID_n) begin
            ckio_div <= 3'd0;
            hcnt     <= 9'd0;
            vcnt     <= 9'd0;
        end
        else if (i_CKIO_PCEN) begin
            ckio_div <= (ckio_div == 3'(DOT_CKIO - 1)) ? 3'd0 : ckio_div + 3'd1;
            if (dot_ce) begin
                hcnt <= line_last ? 9'd0 : hcnt + 9'd1;
                if (line_last)
                    vcnt <= (vcnt == 9'(VTOTAL - 1)) ? 9'd0 : vcnt + 9'd1;
            end
        end
    end

    wire line_start = dot_ce && line_last;    // next cycle is dot 0 of a line
    wire [8:0] next_line = line_last ? ((vcnt == 9'(VTOTAL - 1)) ? 9'd0
                                                                 : vcnt + 9'd1)
                                     : vcnt;

    // ---------------------------------------------------------------------
    // per-line latch + hline/vsync pulses (all at the line-start instant).
    // PREFETCH=1 fetches for the line AFTER the one starting now, so its
    // row target is next_line+1 (mod VTOTAL).
    // ---------------------------------------------------------------------
    wire [8:0] pf_line = (next_line == 9'(VTOTAL - 1)) ? 9'd0
                                                       : next_line + 9'd1;

    // P6/D1+D5: only SCROLL_X[12:2] exists as far as the hardware is
    // concerned (census §C.1) - lat_sx is narrowed to that field, so the
    // 4-px granularity is structural here, not a masking convention.
    reg [12:2] lat_sx;                        // scroll_x latched at line start
    reg [11:0] y_v;                           // fetch row = (scroll_y+line)&4095
    reg        hl_tgl;                        // line-start event toggle -> VRAM
                                              // domain (PREFETCH fill kick)
    reg        flip_q;                        // R9: i_flip, frame-latched

    // R9: a flipped frame fetches row (VACT-1 - line).  Vblank lines
    // (>VACT-1) underflow to garbage rows - fetched but never displayed,
    // the same class as the unflipped vblank fetches today.
    wire [8:0] fetch_line = PREFETCH ? pf_line : next_line;
    wire [8:0] fetch_row  = flip_q ? 9'(VACT - 1) - fetch_line : fetch_line;

    always_ff @(posedge i_CLK or negedge i_RST_VID_n) begin
        if (!i_RST_VID_n) begin
            lat_sx  <= 11'd0;
            y_v     <= 12'd0;
            o_hline <= 1'b0;
            o_vsync <= 1'b0;
            hl_tgl  <= 1'b0;
            flip_q  <= 1'b0;
        end
        else begin
            o_hline <= line_start;
            o_vsync <= line_start && (next_line == 9'(VSYNC_LINE));
            hl_tgl  <= hl_tgl ^ line_start;
            // R9 frame latch at vblank entry: visible fetches/readouts are
            // all behind it (last visible train kicked at line VACT-2, the
            // coming frame's at VTOTAL-1), so one frame is one flip value.
            if (line_start && (next_line == 9'(VACT)))
                flip_q <= i_flip;
            if (line_start) begin
                lat_sx <= i_scroll_x[12:2];
                y_v    <= i_scroll_y[11:0] + {3'd0, fetch_row};
            end
        end
    end

    // ---------------------------------------------------------------------
    // H7b.6 sync face: registered on the dot grid with the same "current
    // hcnt/vcnt at dot_ce" convention as o_px_de/o_px below, so hs/vs/de
    // stay mutually aligned at every o_ce_pix instant.  The counters
    // themselves (and with them every H5 timing anchor) are untouched.
    //
    // P3 (HSYNC, reg 0x38, [REF] docs/video_timing_comparison.md): hcnt
    // runs HACT_START=80 dots ahead of the reference's own vt_h (this
    // module's dot 0 is mid-blanking, not the reference's post-sync dot
    // 0) - vt_h_dot undoes that fixed offset, then hs_now applies the
    // reference's own vt_hsync_set/vt_hsync_clear formula (320+pos /
    // 349+pos, cv1k_vid_timing :1180-1181,1189-1191) verbatim, the SAME
    // constants blit_gov's own vt_hsync replica computes off its
    // unmapped vt_h (blit_gov.sv:242-243) - so this pin and the
    // governor's internal calendar are provably driven by the identical
    // law, just read through the two counters' fixed relative phase
    // (i_hsync_pos=16, the reg 0x38 reset default, reproduces P1's
    // HS_START_DOT=10/HS_DOTS=29 numbers exactly - subsumed here).
    // "effective +1": the reference's non-blocking-assignment set/clear
    // compares land one dot after the named constant (derived in
    // docs/video_timing_comparison.md SS2), reproduced as a strict ">"
    // on the set side.  Residual (named, not exercised by either
    // default): HSYNC_POS 58-63 pushes vt_hsync_clear past the valid
    // 0-406 dot range; the reference's own edge/hold register gets stuck
    // HIGH permanently once set (a real, inherited hardware limit,
    // EVIDENCE_rounds98-100.md) - this level-window form instead self-
    // heals every line (goes low at the next line's dot 0), a narrower
    // divergence than the reference's own quirk, not a wider one.
    // ---------------------------------------------------------------------
    // ---------------------------------------------------------------------
    // H9b OSD picture-position trim.  The knob reaches ONLY the two sync
    // comparators in this block - never the steal phase below, never
    // blit_gov's raster replica - so the emulated machine's timing is
    // untouched and the pin geometry is the only thing that moves (the
    // analog path positions off sync; the scaler frames off o_hb/o_vb,
    // which do not move).
    //
    // A POSITIVE knob moves the picture right/down, i.e. the sync pulse
    // EARLIER = a LARGER back porch, so it SUBTRACTS from the register.
    // The sum saturates into the window that keeps the pulse wholly inside
    // the blanking interval:
    //   H: pos 0..HTOTAL_DOT-350 (=57) - FP = pos+1, BP = 57-pos of the
    //      87-dot interval, sync fixed at 29 dots (1 dot = 1 active pixel)
    //   V: pos 0..VTOTAL-VACT-3 (=19) - FP = pos, BP = 19-pos of the
    //      22-line interval, sync fixed at VS_LINES
    // From the reset defaults (16 / 3) that is -16..+41 dots of H travel
    // and -16..+3 lines of V travel; the OSD fields are sized to that.
    //
    // Only the OFFSET is registered (once per frame, at the top-left of
    // active video - provably outside BOTH sync windows, which live at
    // vt_h_dot >= 321 and vcnt >= 240).  A knob turn therefore can never
    // truncate a pulse, while a GAME write to 0x38/0x3c still reaches the
    // pin the same cycle it does today.  Reset value 0 = the register
    // straight through, bit-identical to the pre-knob face.
    // ---------------------------------------------------------------------
    localparam int HS_POS_MAX = int'(HTOTAL_DOT) - 350;          // 57
    localparam int VS_POS_MAX = int'(VTOTAL) - int'(VACT) - 3;   // 19

    wire pos_load = dot_ce && (hcnt == 9'(HACT_START)) && (vcnt == 9'd0);

    reg [4:0] hs_ofs_q, vs_ofs_q;
    always_ff @(posedge i_CLK or negedge i_RST_VID_n) begin
        if (!i_RST_VID_n) begin
            hs_ofs_q <= 5'd0;
            vs_ofs_q <= 5'd0;
        end
        else if (pos_load) begin
            hs_ofs_q <= i_hs_ofs;
            vs_ofs_q <= i_vs_ofs;
        end
    end

    wire signed [8:0] hs_sum = $signed({3'd0, i_hsync_pos})
                             - $signed({{4{hs_ofs_q[4]}}, hs_ofs_q});
    wire signed [7:0] vs_sum = $signed({4'd0, i_vsync_pos})
                             - $signed({{3{vs_ofs_q[4]}}, vs_ofs_q});

    wire [5:0] hs_pos = (hs_sum <= 9'sd0)                     ? 6'd0
                      : (hs_sum >= $signed(9'(HS_POS_MAX)))   ? 6'(HS_POS_MAX)
                                                              : 6'(hs_sum);
    wire [4:0] vs_pos = (vs_sum <= 8'sd0)                     ? 5'd0
                      : (vs_sum >= $signed(8'(VS_POS_MAX)))   ? 5'(VS_POS_MAX)
                                                              : 5'(vs_sum);

    wire [8:0] vt_h_dot = (hcnt >= 9'(HACT_START)) ? (hcnt - 9'(HACT_START))
                          : (hcnt + 9'(HTOTAL_DOT - HACT_START));
    wire [9:0] vt_hsync_set   = 10'd320 + {4'd0, hs_pos};
    wire [9:0] vt_hsync_clear = 10'd349 + {4'd0, hs_pos};
    wire hs_now = ({1'b0, vt_h_dot} > vt_hsync_set) &&
                  ({1'b0, vt_h_dot} <= vt_hsync_clear);

    // P4 (VSYNC, reg 0x3c, [REF]): vcnt already numbers lines the way the
    // reference's DAC-gating LATCHED vt_blank boundary does - the P2
    // default proves it (240+VSYNC_POS(=3) = 243) - so no hcnt-style
    // translation is needed: sync sits at vcnt [240+pos, 243+pos), 3
    // lines fixed width (VS_LINES, fixed regardless of pos, matching the
    // reference's own fixed sync-width behavior).  i_vsync_pos's 4-bit
    // range (0-15) never pushes the window past vcnt's 0-261 span, so
    // (unlike HSYNC_POS) there is no wraparound/stuck-bug residual here.
    // ---------------------------------------------------------------------
    localparam int unsigned VS_LINES = 3;
    wire [8:0] vs_start = 9'd240 + {4'd0, vs_pos};
    wire vs_now = (vcnt >= vs_start) && (vcnt < vs_start + 9'(VS_LINES));
    wire hb_now = (hcnt < 9'(HACT_START)) || (hcnt >= 9'(HACT_START + HACT));
    wire vb_now = (vcnt >= 9'(VACT));

    always_ff @(posedge i_CLK or negedge i_RST_VID_n) begin
        if (!i_RST_VID_n) begin
            o_ce_pix <= 1'b0;
            o_hs     <= 1'b0;
            o_vs     <= 1'b0;
            o_hb     <= 1'b1;
            o_vb     <= 1'b1;
        end
        else begin
            o_ce_pix <= dot_ce;
            if (dot_ce) begin
                o_hs <= hs_now;
                o_vs <= vs_now;
                o_hb <= hb_now;
                o_vb <= vb_now;
            end
        end
    end

    // ---------------------------------------------------------------------
    // P5 (IRQ2/F8, reg 0x24 bit0, [REF] docs/video_timing_comparison.md
    // row 13): reproduces cv1k_irq_ack's vb_ack law verbatim (reference
    // :3722,3736,3745) - a LEVEL, not the old fixed-width pulse.  i_VSYNC
    // there is the SAME signal driving the physical CSYNC pin
    // (cv1k_vid_timing's o_VSYNC); the equivalent here is THIS module's
    // own o_vs (the physical VGA_VS pin, post P2/P4 geometry) - NOT
    // o_vsync (the separate VSYNC_LINE=240 pulse the governor/IRQ2-pulse
    // path used before this round, kept unchanged for the hline/frame
    // CKIO anchors).  i_irq_ack now carries the LIVE reg 0x24 bit0 LEVEL
    // (blit_regs' o_irq_control[0]), not a write pulse: vb_ack_ena is
    // high whenever bit0=1 (continuously forces vb_ack low = disarmed)
    // OR on the synced o_vs rising edge (loads vb_ack=1 while armed).
    // ---------------------------------------------------------------------
    reg vb_vs_s1, vb_vs_s2, vb_vs_s3;
    reg vb_ack;
    wire vb_ack_ena = i_irq_ack | (vb_vs_s2 & !vb_vs_s3);

    always_ff @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) begin
            vb_vs_s1 <= 1'b0;
            vb_vs_s2 <= 1'b0;
            vb_vs_s3 <= 1'b0;
            vb_ack   <= 1'b0;
        end
        else begin
            vb_vs_s1 <= o_vs;
            vb_vs_s2 <= vb_vs_s1;
            vb_vs_s3 <= vb_vs_s2;
            if (vb_ack_ena) vb_ack <= ~i_irq_ack;
            // save-state restore: LAST assignment, one statement, no new
            // domain (see the port comment).
            if (i_SS_VB_WE) vb_ack <= i_SS_VB_WDATA;
        end
    end
    assign o_vb_ack = vb_ack;

    // ---------------------------------------------------------------------
    // steal window (P6/D2+D3, [REF] docs/p6_census.md §B).
    //
    // PHASE (D3): the reference's line fill starts at its own dot
    // 321+HSYNC_POS, 4 CKIO in (census §A.1 [M]).  hcnt runs HACT_START=80
    // dots ahead of that frame, so the launch dot is (401+pos) mod 407 -
    // 84 CKIO after o_hline at the default pos=16 (hcnt 10).  o_hline stays
    // at dot 0: it is the gov2/H4 boundary anchor and must not move.
    //
    // LENGTH (D2): 175-p reference core clocks, p = SCROLL_X[4:2], latched
    // per line with the rest of the scroll (census §B.1/§D).  i_CLK_VRAM is
    // exactly 2x the reference core, so 350-2p VRAM cycles is EXACT for all
    // eight p - no rounding, unlike the CKIO grid (116.67..112.00).  The
    // counter therefore lives in the VRAM domain, beside its only consumer
    // (blit_top's steal-gated o_wr_req / i_wr_rdy, itself VRAM-plane).
    //
    // CROSSING: the launch instant is a dot-grid event, so it crosses on
    // the same toggle+3FF idiom as the fill kick below; o_steal rises 3
    // i_CLK_VRAM edges (19.5 ns = 1 CKIO) after the dot instant, a fixed
    // offset that does not touch the window's exact LENGTH.  lat_sx has
    // held for 84 CKIO by then (settled, same quasi-static argument as
    // y_v/lat_sx at lf_kick).
    // ---------------------------------------------------------------------
    wire [9:0] steal_dot_raw = 10'd401 + {4'd0, i_hsync_pos};
    wire [8:0] steal_dot     = 9'((steal_dot_raw >= 10'(HTOTAL_DOT))
                                  ? steal_dot_raw - 10'(HTOTAL_DOT)
                                  : steal_dot_raw);
    // ckio_div == 3 at a CKIO tick is the edge that WRITES 4, i.e. the
    // instant exactly 4 CKIO into the dot (the sampled value 4 spans the
    // NEXT CKIO period) - measured 84.000 CKIO after o_hline at pos=16.
    wire       steal_go      = i_CKIO_PCEN && (hcnt == steal_dot)
                                           && (ckio_div == 3'd3);

    reg st_tgl;                               // steal-launch toggle -> VRAM
    always_ff @(posedge i_CLK or negedge i_RST_VID_n) begin
        if (!i_RST_VID_n) st_tgl <= 1'b0;
        else              st_tgl <= st_tgl ^ steal_go;
    end

    reg  [2:0] st_s;
    reg  [8:0] steal_cnt;                     // VRAM cycles, 350 max
    wire       st_kick = st_s[2] ^ st_s[1];
    assign o_steal = (steal_cnt != 9'd0);

    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VID_VRAM_n) begin
        if (!i_RST_VID_VRAM_n) begin
            st_s      <= 3'b000;
            steal_cnt <= 9'd0;
        end
        else begin
            st_s <= {st_s[1:0], st_tgl};
            if (st_kick)
                steal_cnt <= 9'd350 - {5'd0, lat_sx[4:2], 1'b0};   // 350 - 2p
            else if (steal_cnt != 9'd0)
                steal_cnt <= steal_cnt - 9'd1;
        end
    end

    // ---------------------------------------------------------------------
    // line fetch + readout.  Default: 88 beats (11 tiles x 8, P6/D4 - the
    // reference's own unconditional per-line window, census §A.4) at 1
    // beat/i_CLK on the o_vrd hold-contract channel, kicked by o_hline;
    // beat n reads x = (4*lat_sx + n*4) & 8191 - the +n*4 never crosses the
    // row edge inside a tile (32-px tiles, 8192-px rows), so the & 8191 per
    // beat IS the per-tile wrap.  Readout starts at buffer index 0 (D1).
    // PREFETCH=1: one o_lf_req train per line into the fill half of a
    // double buffer; swap at line start (see header).
    // ---------------------------------------------------------------------
    localparam int unsigned FETCH_BEATS = 88;   // 11 tiles = 352 px

    wire visible = (vcnt < 9'(VACT)) &&
                   (hcnt >= 9'(HACT_START)) && (hcnt < 9'(HACT_START + HACT));
    wire [8:0] act_x = hcnt - 9'(HACT_START);

    generate if (!PREFETCH) begin : g_fetch_beat

        reg  [15:0] line_buf [0:351];          // 88 beats x 4 px
        reg  [6:0]  f_beat;                    // 0..88; 88 = idle
        reg  [6:0]  f_beat_d;                  // beat whose data lands now
        reg         f_dvalid;

        always_ff @(posedge i_CLK or negedge i_RST_n) begin
            if (!i_RST_n) begin
                f_beat     <= 7'(FETCH_BEATS);
                f_beat_d   <= 7'd0;
                f_dvalid   <= 1'b0;
                o_vrd_req  <= 1'b0;
                o_vrd_addr <= 25'd0;
            end
            else begin
                // request stage
                if (o_hline) begin
                    f_beat     <= 7'd0;
                    o_vrd_req  <= 1'b0;        // address stage next cycle
                end
                else if (f_beat != 7'(FETCH_BEATS)) begin
                    o_vrd_req  <= 1'b1;
                    o_vrd_addr <= {y_v, ({lat_sx, 2'd0} + {4'd0, f_beat, 2'd0}) & 13'h1FFF};
                    f_beat     <= f_beat + 7'd1;
                end
                else
                    o_vrd_req  <= 1'b0;

                // capture stage (data for the request issued last cycle)
                f_dvalid <= o_vrd_req;
                if (o_vrd_req)
                    f_beat_d <= f_beat - 7'd1;
                if (f_dvalid) begin
                    line_buf[{f_beat_d, 2'd0} + 9'd0] <= i_vrd_data[15:0];
                    line_buf[{f_beat_d, 2'd0} + 9'd1] <= i_vrd_data[31:16];
                    line_buf[{f_beat_d, 2'd0} + 9'd2] <= i_vrd_data[47:32];
                    line_buf[{f_beat_d, 2'd0} + 9'd3] <= i_vrd_data[63:48];
                end
            end
        end

        // pixel readout: visible dot d shows line_buf[d] (P6/D1 - the fetch
        // start address carries the whole scroll offset, so the display
        // never skips into the buffer; census §A.5 "origin = 0, always")
        // DE rides the free-running time base; the pixel data below stays
        // on the core rail, so a held blitter (MRA download / OSD reset)
        // scans out black under live sync instead of a stale line pair.
        always_ff @(posedge i_CLK or negedge i_RST_VID_n) begin
            if (!i_RST_VID_n) o_px_de <= 1'b0;
            else              o_px_de <= dot_ce && visible;
        end

        always_ff @(posedge i_CLK or negedge i_RST_n) begin
            if (!i_RST_n)               o_px <= 16'd0;
            else if (dot_ce && visible)                       // R9 mirror
                o_px <= line_buf[flip_q ? 9'(HACT - 1) - act_x : act_x];
        end

        always_comb begin
            o_lf_req = 1'b0;
            o_lf_y   = 12'd0;
            o_lf_x0  = 13'd0;
        end
        wire unused_pf = i_lf_dvld | (|i_lf_data) | ~i_RST_VRAM_n;
        // (i_CLK_VRAM/i_RST_VID_VRAM_n are live in both modes since P6: the
        //  steal counter.  i_RST_VRAM_n qualifies the PREFETCH=1 fill side
        //  only, hence the anchor.)

    end
    else begin : g_fetch_train

        // H7b.8e: the double-buffered line store is a 256 x 64 simple-dual-
        // port RAM (was a 1024 x 16 register file -- the 64-bit train data
        // fanning to a thousand scattered registers was a c153 wall).  The
        // train beat is one aligned 64-bit word ({half, beat}), captured in
        // a face register stage first so the RAM datain comes off local
        // registers; the display side reads the full word with a one-cycle-
        // ahead registered address (all index sources advance
        // deterministically), then lane-muxes behind the RAM output -- o_px
        // instants are IDENTICAL to the old register-file form.
        // P6/D4: 88 words per half still fit the 128-word half, so the RAM
        // depth is unchanged; only the counters' terminal moved.  The
        // display index window (px 0..511 per half) is now larger than the
        // filled 352 px - px 352..511 is unreachable garbage, read only at
        // non-visible dots whose o_px is never latched (was 384..511).
        reg  [63:0] line_mem [0:255];          // {half, word}: fill vs display
                                               // (dual-clock since the c102
                                               // merge: write VRAM, read c102)
        reg         sel;                       // display half (c102)
        reg  [6:0]  fill_w;                    // fill word 0..88 (VRAM domain)

        // display swap: c102, at the hline instant (unchanged).  P6/D1+D5:
        // the display copy of the scroll (lat_sx_d) died with the readout
        // offset - the display side needs no scroll at all now.
        always_ff @(posedge i_CLK or negedge i_RST_VID_n) begin
            if (!i_RST_VID_n)
                sel <= 1'b0;
            else if (o_hline)
                sel <= ~sel;                   // filled half becomes display
        end

        // line-kick crossing: the line-start toggle 2-FF syncs into the
        // VRAM domain; lf_kick fires 2-3 VRAM cycles after the line_start
        // edge.  y_v/lat_sx were latched AT that edge and hold for the
        // whole line (63.6 us), so the kick-cycle samples below read
        // settled values.  The request reaches the harness ~20 ns later
        // than the old same-cycle comb form - absorbed by the 1-hline
        // prefetch slack (that is what PREFETCH=1 exists for).
        reg  [2:0]  hl_s;
        wire        lf_kick = hl_s[2] ^ hl_s[1];

        // fill half mirror: sel (c102) and fill_half (VRAM) both step once
        // per line-start event, so fill_half == ~sel between a swap and the
        // next: reset 1, first kick -> 0 while sel goes 0 -> 1.  No level
        // sync of sel needed (a synced copy could still be stale at the
        // kick instant; the mirror is exact by event counting - both
        // domains leave reset the same instant in sim, and on silicon the
        // 2-cycle release skew is milliseconds ahead of the first hline).
        reg         fill_half;

        // fill face capture (write lands one cycle later, in the half it
        // was captured for -- the train has a full hline of slack)
        reg         lfq_v;
        reg  [63:0] lfq_d;
        reg  [7:0]  lfq_a;                     // {half, word}

        always_ff @(posedge i_CLK_VRAM or negedge i_RST_VID_VRAM_n) begin
            if (!i_RST_VID_VRAM_n) begin
                hl_s      <= 3'b000;
                fill_half <= 1'b1;
                fill_w    <= 7'(FETCH_BEATS);
                o_lf_req  <= 1'b0;
                o_lf_y    <= 12'd0;
                o_lf_x0   <= 13'd0;
                lfq_v     <= 1'b0;
                lfq_d     <= 64'd0;
                lfq_a     <= 8'd0;
            end
            else begin
                hl_s     <= {hl_s[1:0], hl_tgl};
                // H9: the time base keeps kicking while the blitter proper
                // is held (MRA download / OSD reset) - the harness is in
                // reset then, so no train is requested and fill_w PARKS at
                // its idle value instead of counting from 0.  That is the
                // same state a cold reset leaves behind, so the underrun
                // report below stays silent for exactly the lines that were
                // never due any data, here and at line 0.
                o_lf_req <= lf_kick & i_RST_VRAM_n;   // 1-cycle pulse per line
                lfq_v    <= 1'b0;
                if (lf_kick) begin
                    o_lf_y    <= y_v;
                    o_lf_x0   <= {lat_sx, 2'd0};
                    fill_half <= ~fill_half;
                    fill_w    <= i_RST_VRAM_n ? 7'd0 : 7'(FETCH_BEATS);
`ifndef SYNTHESIS
                    if (fill_w != 7'(FETCH_BEATS))
                        $display("[blit_video] WARNING: line fetch underrun (%0d/88 words) t=%0t",
                                 fill_w, $time);
`endif
                end
                else if (i_lf_dvld && fill_w != 7'(FETCH_BEATS)) begin
                    lfq_v  <= 1'b1;
                    lfq_d  <= i_lf_data;
                    lfq_a  <= {fill_half, fill_w};
                    fill_w <= fill_w + 7'd1;
                end
            end
        end

        always_ff @(posedge i_CLK_VRAM) begin
            if (lfq_v)
                line_mem[lfq_a] <= lfq_d;
        end

        // display read: register the NEXT window's pixel index into the RAM
        // address port every cycle (hcnt/sel next-values replicate their own
        // update rules exactly), so the word arrives in the same window the
        // old async read was evaluated in.  P6/D1: the index is the visible
        // dot number, nothing else - buffer origin is always 0.
        wire [8:0] hcnt_nx  = dot_ce ? (line_last ? 9'd0 : hcnt + 9'd1)
                                     : hcnt;
        wire       sel_nx   = o_hline ? ~sel : sel;
        wire [8:0] act_nx   = hcnt_nx - 9'(HACT_START);
        wire [9:0] rd_px_nx = {sel_nx, flip_q ? 9'(HACT - 1) - act_nx
                                              : act_nx};    // R9 mirror

        reg  [63:0] rd_word;
        reg  [1:0]  rd_lane;

        always_ff @(posedge i_CLK) begin
            rd_word <= line_mem[rd_px_nx[9:2]];
            rd_lane <= rd_px_nx[1:0];
        end

        wire [15:0] rd_px16 = (rd_lane == 2'd0) ? rd_word[15:0]
                            : (rd_lane == 2'd1) ? rd_word[31:16]
                            : (rd_lane == 2'd2) ? rd_word[47:32]
                                                : rd_word[63:48];

        // DE rides the free-running time base; the pixel data below stays
        // on the core rail, so a held blitter (MRA download / OSD reset)
        // scans out black under live sync instead of a stale line pair.
        always_ff @(posedge i_CLK or negedge i_RST_VID_n) begin
            if (!i_RST_VID_n) o_px_de <= 1'b0;
            else              o_px_de <= dot_ce && visible;
        end

        always_ff @(posedge i_CLK or negedge i_RST_n) begin
            if (!i_RST_n)               o_px <= 16'd0;
            else if (dot_ce && visible) o_px <= rd_px16;
        end

        always_comb begin
            o_vrd_req  = 1'b0;
            o_vrd_addr = 25'd0;
        end
        wire unused_vb = |i_vrd_data;

    end endgenerate

    // P6/D5: SCROLL_X[1:0] joins the unused set - the hardware connects it
    // to nothing (census §C.1, three independent confirmations), so the
    // effective horizontal scroll is 4*SCROLL_X[12:2].
    wire unused = (|i_scroll_x[15:13]) | (|i_scroll_x[1:0])
                | (|i_scroll_y[15:12]);

endmodule
`default_nettype none
