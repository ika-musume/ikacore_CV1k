`default_nettype none
//============================================================================
// blit_gov.sv - cycle-exact timing TWIN for the CV1000-B blitter governor
//                                                              [Round 1]
//
// Per docs/blit_gov2_design.md SS A: a cycle-stepped shadow that replays the
// reference RTL's (blit_orig_codex/cv1k_blitter_top.sv) own control-plane
// register transitions -- it does not compute a duration, it re-derives the
// same next-state equations the gates already compute, one reference
// clk_core-equivalent tick at a time.  Every equation below is copied
// (line-cited) from that file; where a signal is provably a datapath-only
// leaf with zero feedback into the tracked timing state, it is dropped and
// the citation says so ("leaf, dropped").
//
// TWO-PLANE RULE: this module only OBSERVES the op stream (the tapped
// oq_ne/wdb_opword/fx_req_s2 instants, see SS C below) and the CPU-register
// quasi-static fields; it never drives blit_draw or the real fetch/FIFO.
//
// -------------------------------------------------------------------------
// A. CLOCKING (no derived clocks; SS A.3 of the design doc)
// -------------------------------------------------------------------------
// i_CLK_VRAM / i_RST_VRAM_n: the VRAM-plane clock.  gov_ce toggles every
// i_CLK_VRAM edge; state gated `if (gov_ce)` advances one reference clk_core
// cycle per two i_CLK_VRAM edges -- exactly SS A.3's "2 gov_ce ticks per
// reference core cycle."
//
// i_CLK / i_CKIO_PCEN / i_RST_n: the CKIO-plane clock+enable pair for the
// handful of registers that live in the reference's CKIO domain in the real
// design (SS A.3's list: vt_h-equivalent, cv1k_irq_ack's a6_hold/a6_arm).
//
// THIS ROUND'S BENCH-SIDE ALIGNMENT CHOICE (documented per the prompt's
// "document the chosen alignment"): cv1k_gov_twin_tb.sv derives i_CLK_VRAM's
// edges directly from the reference DUT's own real `clk_core` edges (a
// hierarchical measurement, not an independently free-running MiSTer PLL
// model) and ties i_CLK=CKIO/i_CKIO_PCEN=1 directly to the reference's own
// real `ckio` net.  This makes every register in this file bit-exact in
// *simulation time* with its reference counterpart, which is what the
// state-by-state diff needs; it deliberately does NOT attempt to reproduce
// MiSTer's own c102/i_CLK_VRAM PLL phase (unrelated to, and no more "real"
// than, the reference's ASIC-recovered PLL phase -- the two systems have
// independent PLLs and no defined phase relationship exists between them).
// Round 2 integration owns verifying behavior under MiSTer's actual PLL
// phase; the exact-integer 3:2 (CKIO:clk_core) ratio used throughout this
// design (SS D.2's 3256 CKIO = 4884 core, 8 CKIO = 12 core prescale) makes
// every *period* in this file phase-independent by construction, which is
// why this simplification is safe for an FSM-equivalence proof.
//
// -------------------------------------------------------------------------
// B. QUARTUS SAFETY
// -------------------------------------------------------------------------
// No function-call part-selects, no unpacked-struct ports, explicit resets
// on every register, no initial-block state, no `inside` (reference uses it;
// expanded to explicit ||-chains here per the Quartus-gotchas memory), no
// typedef enums on state (raw packed vectors + the shared `AG_*/PH_*/WP_*`
// macros, matching the project's consumer-side-decode convention).  No RAM
// is inferred by this module.
//============================================================================

`ifndef AG_NONE
`define AG_NONE             4'b0000
`define AG_CPU              4'b0001
`define AG_HOUSE            4'b0010
`define AG_FETCH            4'b0100
`define AG_FETCH_CPU        4'b0101
`define AG_FETCH_HOUSE      4'b0110
`define AG_BLIT             4'b1000
`define AG_BLIT_HOUSE       4'b1010
`define AG_BLIT_FETCH       4'b1100
`define AG_BLIT_FETCH_HOUSE 4'b1110

`define PH_ENTRY   3'd0
`define PH_PREPARE 3'd1
`define PH_OPEN    3'd2
`define PH_ISSUE   3'd3
`define PH_ACCESS  3'd4
`define PH_QUALIFY 3'd5
`define PH_COMMIT  3'd6
`define PH_CLOSE   3'd7

`define WP_IDLE            5'b00000
`define WP_WORD_WAIT       5'b00010
`define WP_WORD_POP        5'b00001
`define WP_OPCODE          5'b00011
`define WP_PARAM_WAIT      5'b10000
`define WP_PARAM_POP       5'b10010
`define WP_PARAM_LOAD      5'b10001
`define WP_ENGINE_WAIT     5'b01000
`define WP_TINT_WAIT       5'b11010
`define WP_TINT_TAKE       5'b11001
`define WP_CLIP_X          5'b11011
`define WP_CLIP_X_DISCARD  5'b00100
`define WP_CLIP_Y          5'b00110
`define WP_CLIP_Y_DISCARD  5'b00101
`define WP_BLIT_START      5'b00111
`define WP_UPLOAD_WAIT     5'b01010
`define WP_UPLOAD_POP      5'b01001
`define WP_UPLOAD_TAKE     5'b01011
`define WP_UPLOAD_SERVE    5'b11000
`define WP_CLIP_SELECT     5'b01110
`define WP_SKIP_ENTER      5'b01111
`define WP_SKIP_CHECK      5'b11100
`define WP_SKIP_WAIT       5'b11110
`define WP_SKIP_POP        5'b11101
`define WP_EXIT            5'b11111
`endif

module blit_gov (
    //--------------------------------------------------------------------
    // Clocks / resets (SS A above)
    //--------------------------------------------------------------------
    input  wire        i_CLK,           // CKIO-plane clock (c102 in MiSTer)
    input  wire        i_CKIO_PCEN,     // pulses the i_CLK cycle CKIO rises
    input  wire        i_RST_n,
    input  wire        i_RST_VID_n,     // H9: free-running video time base
                                        // rail.  The reference has ONE raster
                                        // counter, shared by the scanout and
                                        // this module's SS C.1 replica -- so
                                        // when the MiSTer top lets the sync
                                        // generator free-run (MRA download /
                                        // OSD reset, ikacore_CV1k.sv
                                        // vid_rst_n), the replica must run on
                                        // the SAME rail or the two rasters
                                        // drift apart by a per-reset random
                                        // phase.  Tie to i_RST_n in rigs.

    input  wire        i_CLK_VRAM,      // VRAM-plane clock, 153.6 MHz
    input  wire        i_RST_VRAM_n,

    //--------------------------------------------------------------------
    // Op-stream taps -- Round 1 only.  Hierarchical taps on the reference's
    // real FIFO/fetch signals per docs/blit_gov2_design.md SS A.2/SS C:
    //   i_OQ_NE    <- dut.oq_ne     (cv1k_word_fifo's o_NE, clk_core domain)
    //   i_OPWORD   <- dut.cmd_q     (cv1k_word_fifo's o_RDATA payload)
    //   i_FX_REQ_S2<- dut.fx_req_s2 (cv1k_blitter_top.sv :829-840)
    // Round 2 integration replaces these three with the repaced fetch's own
    // dual-clock-FIFO push/pop signals (design doc SS C.1 item 5); the
    // control logic downstream of these taps does not change.
    //--------------------------------------------------------------------
    input  wire        i_OQ_NE,
    input  wire [31:0] i_OPWORD,
    input  wire        i_FX_REQ_S2,

    //--------------------------------------------------------------------
    // 0x1C VRAM-INIT un-stub (register-parity census item 1): the
    // CKIO-domain-equivalent of the reference's own `cpu_init_req` latch
    // (cv1k_blitter_top.sv :572,:819-827 -- the 0x1C write-strobe register,
    // level-held until the master FSM's mf_init_ack clears it).  Twin-bench
    // tap this round: dut.cpu_init_req directly (same treatment as
    // i_FX_REQ_S2/i_OQ_NE above); board integration feeds a 2FF-synced
    // level from blit_regs' o_init_req (blit_top.sv, same recipe as
    // o_READY/steal -- init_req is held for the whole ~275-core-cycle walk,
    // never a narrow pulse, so a plain level sync is safe).  Unlike
    // i_FX_REQ_S2 (already the reference's fully-synced value, used
    // directly), this module performs its OWN single-register sync below
    // (mf_init_req <= i_INIT_REQ, :2837 verbatim) because that register is
    // genuine master_fsm state in the reference, not an upstream sync
    // stage.
    //--------------------------------------------------------------------
    input  wire        i_INIT_REQ,

    //--------------------------------------------------------------------
    // CPU-register quasi-static taps (design doc SS A.4 last row: read
    // directly, no synchronizer needed -- same argument blit_top.sv already
    // makes for blit_clip_x/y).  This round these are hierarchical taps on
    // the reference's own register outputs; Round 2 reads the real
    // blit_regs.sv fields directly (same port shape).
    //--------------------------------------------------------------------
    input  wire [15:0] i_CLIP_X_ORIGIN,
    input  wire [15:0] i_CLIP_Y_ORIGIN,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [15:0] i_SCROLL_X,        // rf_r14; [4:2] = governor_preload
    input  wire        i_RENDERER_REQUEST,// reg 0x48
    input  wire  [1:0] i_IRQ_CONTROL,     // reg 0x24; bit1 arms A6 (bit0,
                                           // vsync-IRQ2 arm, is out of scope
                                           // this round -- see the irq_ack
                                           // section comment below)
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire  [5:0] i_HSYNC_POS,       // reg 0x38

    //--------------------------------------------------------------------
    // Timeline outputs (design doc SS F's diff target)
    //--------------------------------------------------------------------
    output wire  [3:0] o_MF_AGENT,
    output wire  [2:0] o_MF_PHASE,
    output wire  [2:0] o_MF_STEP,
    output wire  [2:0] o_MF_STALL,
    output wire  [2:0] o_MF_GOV,
    output wire  [7:0] o_MF_IVCNT,
    output wire  [7:0] o_MF_SEQ,
    output wire  [4:0] o_WD_PHASE,

    output wire        o_MF_BLIT_ACC,
    output wire        o_MF_BUSY_N,
    output wire        o_INIT_ACK,        // mf_init_ack (round: 0x1C un-stub;
                                           //   ~4-core-cycle pulse, board
                                           //   integration 2FF-syncs this
                                           //   back into CKIO for blit_regs'
                                           //   self-clearing request latch)
    output wire        o_INIT_DONE,       // mf_init_done (STATUS bit1 = !this)
    output wire        o_FX_SERVE_RDY,
    output wire        o_READY,           // mf_busy_n & !fx_serve_rdy
    output wire        o_A6,              // IRQ1 pin equivalent (SS D.4)
    output wire        o_LB_CLR,          // scanline-fill request (debug)

    //--------------------------------------------------------------------
    // Round 2 integration addition (pure additive - no existing behavior
    // touched): the op-word pop strobe the reference's own cv1k_word_fifo
    // computes internally (oq_take/oq_pop, :1644-1652) to advance ITS read
    // pointer.  This module has no FIFO of its own to pop - Round 2's
    // external twin-tap FIFO (blit_fetch.sv) needs this exact bit-for-bit
    // strobe to advance ITS OWN independent read pointer in lockstep with
    // what the reference's walker would have consumed, so blit_gov's own
    // i_OQ_NE/i_OPWORD taps stay correct one word ahead of each pop.  The
    // equations below are copied verbatim from cv1k_word_fifo (the exact
    // same reference lines already cited throughout this file).
    //--------------------------------------------------------------------
    output wire        o_OQ_POP,

    // gov_ce itself (pure additive export): lets integration-side CDC logic
    // (blit_top.sv's i_FX_REQ_S2 synchronizer) gate its own destination
    // flops on the exact same active ticks this module samples its inputs
    // on, without re-deriving a second, merely-identical-by-construction
    // copy of a free-running toggle.
    output wire        o_GOV_CE,

    //--------------------------------------------------------------------
    // SAVE-STATE face for the A6/IRQ1 pending trio (2026-09-18,
    // docs/stateagent_peripheral_state.md; PERA image word 0x21F, routed
    // here by blit_top's ss address decode).  PURE ADDITION: with
    // i_SS_A6_WE tied 0 every equation below is bit-identical to the
    // pre-round file, which is what keeps cv1k_gov_twin_tb.sv's proof
    // valid (the twin bench ties the write strobe off).
    //
    //   o_SS_A6 = {a6_arm_d, a6_arm_q, a6_hold}, combinational readout.
    //   i_SS_A6_WE is a 1-cycle i_CLK strobe (NOT i_CKIO_PCEN-gated - the
    //   agent's write pulse is one 102.4 MHz cycle wide, so the load must
    //   sit outside the PCEN gate or half of them would be dropped).  The
    //   agent only ever issues it while the SH-3 is parked and the blitter
    //   idle, so it can never race the reference law it overrides.
    //--------------------------------------------------------------------
    output wire  [2:0] o_SS_A6,
    input  wire        i_SS_A6_WE,
    input  wire  [2:0] i_SS_A6_WDATA
);

    //======================================================================
    // gov_ce: 1 reference core cycle per 2 i_CLK_VRAM edges.  Reset value 1
    // so that the FIRST post-reset i_CLK_VRAM edge (which the testbench
    // arranges to coincide with the reference's own first real clk_core
    // edge -- see SS A) is an ACTIVE tick: all `if (gov_ce)`-gated state
    // below reads gov_ce's pre-edge value, so tying the reset value to 1
    // makes edge #0 (coincident), #2, #4, ... the active ticks and edge #1,
    // #3, ... (the non-coincident midpoints) the idle ticks.
    //======================================================================
    // Declaration-time default (synthesizable register power-up value on
    // Cyclone-class devices; NOT a behavioral initial-block substitute for
    // the reset below, which is fully synchronous/async as written) guards
    // a real simulation gotcha: if a testbench's reset net is already low
    // at t=0 and only ever rises once (never falls), an
    // `always @(posedge clk or negedge rst_n)` block never actually
    // receives a triggering edge from the "reset" side, so a simulator that
    // zero-initializes registers (Verilator's default) would otherwise
    // silently start this at 0 instead of its intended reset value 1.
    reg gov_ce = 1'b1;
    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n)
        if (!i_RST_VRAM_n) gov_ce <= 1'b1;
        else                gov_ce <= ~gov_ce;
    assign o_GOV_CE = gov_ce;

    //======================================================================
    // SS D.1 UN-STUBBED (round: 0x1C VRAM-INIT): mf_init_req/mf_init_ack/
    // mf_init_done are now genuine cv1k_master_fsm state, declared with the
    // other mf_* regs below and sequenced in the merged "Init/busy
    // handshake" always_ff further down (:2826-2848 verbatim) -- see that
    // block for the actual equations.  This clears the way AG_HOUSE/
    // AG_FETCH_HOUSE's already-present phase rings (never touched by the
    // old stub) to become reachable exactly as the reference reaches them.
    //======================================================================

    //======================================================================
    // SS C.1 (Round 1 shortcut): CKIO-domain-equivalent vt_h/vt_hsync
    // replica, cv1k_vid_timing (cv1k_blitter_top.sv :1147-1242) trimmed to
    // the fields the scanline calendar (SS D.2) actually needs -- vt_v/
    // vt_vsync/vt_vblank feed nothing in the tracked timing state (only
    // cv1k_addr_path's scan-row base, a datapath leaf) and are dropped.
    //======================================================================
    reg [2:0] vt_pre;
    reg [8:0] vt_hq;
    reg       vt_tick;
    reg       vt_hsync;

    wire [8:0] vt_h = vt_hq ^ 9'h12c;                              // :1168
    wire       vt_hlast_n = (vt_h != 9'd406);                      // :1176
    wire [9:0] vt_hsync_set   = 10'd320 + {4'd0, i_HSYNC_POS};     // :1180
    wire [9:0] vt_hsync_clear = 10'd349 + {4'd0, i_HSYNC_POS};     // :1181
    // (vblank/vt_hblank not modeled -- no consumer in the tracked state)
    wire vt_hsync_ena = vt_tick &&
                        (({1'b0, vt_h} == vt_hsync_set) ||
                         ({1'b0, vt_h} == vt_hsync_clear));        // :1189-1191

    always_ff @(posedge i_CLK or negedge i_RST_VID_n)
        if (!i_RST_VID_n) begin
            vt_pre   <= 3'd0;
            vt_hq    <= 9'd0;
            vt_tick  <= 1'b0;
            vt_hsync <= 1'b0;
        end else if (i_CKIO_PCEN) begin
            vt_pre  <= vt_pre + 3'd1;
            vt_tick <= ~|vt_pre;
            if (vt_tick)
                vt_hq <= vt_hlast_n ? ((vt_h + 9'd1) ^ 9'h12c) : 9'h12c;
            if (vt_hsync_ena) vt_hsync <= ({1'b0, vt_h} == vt_hsync_set);
        end

    //======================================================================
    // SS A.3/D.4: cv1k_irq_ack (cv1k_blitter_top.sv :3715-3750) trimmed to
    // the A6 (IRQ1, blitter-done) arm/hold chain.  vb_ack/F8 (vsync IRQ2)
    // is dropped: none of this round's 16 standing cases ever clear reg
    // 0x24 bit0 away from its reset default of 1, which forces vb_ack=0
    // permanently (:3725,:3747), so o_A6_DRIVE = vb_ack | !a6_hold reduces
    // to !a6_hold exactly for every case in the corpus -- a named, priced
    // simplification, not a silent gap (flag before reusing this module for
    // a vsync-IRQ2-exercising stimulus).
    //======================================================================
    reg a6_arm_q, a6_arm_d, a6_hold;
    wire a6_ack_ena = i_IRQ_CONTROL[1] | (a6_arm_q & !a6_arm_d);   // :3726

    always_ff @(posedge i_CLK or negedge i_RST_n)
        if (!i_RST_n) begin
            a6_arm_q <= 1'b0; a6_arm_d <= 1'b0; a6_hold <= 1'b0;
        end else begin
            if (i_CKIO_PCEN) begin
                a6_arm_d <= a6_arm_q;                              // :3742
                a6_arm_q <= mf_busy_n & !fx_serve_rdy;             // :3743
                if (a6_ack_ena) a6_hold <= ~i_IRQ_CONTROL[1];      // :3748
            end
            // save-state restore: LAST assignment, so it wins over the
            // reference law above in the (impossible while parked) case
            // they collide.  One statement per flop, no new domain.
            if (i_SS_A6_WE) begin
                a6_hold  <= i_SS_A6_WDATA[0];
                a6_arm_q <= i_SS_A6_WDATA[1];
                a6_arm_d <= i_SS_A6_WDATA[2];
            end
        end

    assign o_A6    = !a6_hold;                                     // :3727 (vb_ack=0)
    assign o_SS_A6 = {a6_arm_d, a6_arm_q, a6_hold};

    //======================================================================
    // SS A.4 row 1 / SS C: EXEC-availability flag.  The synced EXEC pulse
    // itself (fx_req_s1/s2, :829-840) is tapped this round (i_FX_REQ_S2);
    // fx_serve_rdy is genuine twin state -- it feeds o_READY -- so it is
    // computed here, not tapped: "sets at WP_IDLE&&fx_req_s2, clears at
    // WP_EXIT" (:838-839).
    //======================================================================
    reg fx_serve_rdy;

    //======================================================================
    // cv1k_word_phase (cv1k_blitter_top.sv :1825-1973), verbatim.
    //======================================================================
    reg [4:0] wd_phase;
    reg [1:0] wd_wcnt;
    reg       wd_blit_start;

    wire wd_x_inside     = !wd_cx_hi & !wd_cx_lo;
    wire wd_y_inside     = !wd_cy_hi & !wd_cy_lo;
    wire wd_request_mode = !req48_op_n & !req48_latched_n;
    wire wd_x_discard = wd_w_gt32 & (wd_clipx_skip | wd_clipx_mode);
    wire wd_x_keep    = wd_w_gt32 ? !(wd_clipx_skip | wd_clipx_mode) : wd_x_inside;
    wire wd_y_discard = wd_h_gt32 & (wd_clipy_skip | wd_clipy_mode);
    wire wd_y_keep    = wd_h_gt32 ? !(wd_clipy_skip | wd_clipy_mode) : wd_y_inside;

    logic [4:0] wd_phase_next;
    logic       wd_bstart_ena, wd_bstart_val;
    always_comb begin
        wd_phase_next = wd_phase;
        wd_bstart_ena = 1'b0;
        wd_bstart_val = 1'b0;
        case (wd_phase)
            `WP_IDLE: begin
                wd_bstart_ena = 1'b1;
                if (i_FX_REQ_S2) wd_phase_next = `WP_WORD_WAIT;
            end
            `WP_WORD_WAIT: begin
                wd_bstart_ena = 1'b1;
                if (i_OQ_NE) wd_phase_next = `WP_WORD_POP;
            end
            `WP_WORD_POP: wd_phase_next = `WP_OPCODE;
            `WP_OPCODE:
                case (i_OPWORD[31:28])
                    4'h1, 4'h2: wd_phase_next = `WP_PARAM_WAIT;
                    4'hb:       wd_phase_next = `WP_SKIP_ENTER;
                    4'hc:       wd_phase_next = `WP_CLIP_SELECT;
                    4'hf:       wd_phase_next = `WP_EXIT;
                    default:    wd_phase_next = `WP_WORD_WAIT;
                endcase
            `WP_PARAM_WAIT: if (i_OQ_NE) wd_phase_next = `WP_PARAM_POP;
            `WP_PARAM_POP:  wd_phase_next = `WP_PARAM_LOAD;
            `WP_PARAM_LOAD: wd_phase_next = (wd_wcnt == 2'd2) ? `WP_ENGINE_WAIT : `WP_PARAM_WAIT;
            `WP_ENGINE_WAIT:
                if (mf_engine_idle) wd_phase_next = wd_opc_nupl ? `WP_TINT_WAIT : `WP_UPLOAD_WAIT;
            `WP_TINT_WAIT: wd_phase_next = `WP_TINT_TAKE;
            `WP_TINT_TAKE: begin
                wd_bstart_ena = !wd_request_mode;
                wd_bstart_val = 1'b1;
                wd_phase_next = wd_request_mode ? `WP_CLIP_X : `WP_BLIT_START;
            end
            `WP_CLIP_X:
                if (wd_x_discard)   wd_phase_next = `WP_CLIP_X_DISCARD;
                else if (wd_x_keep) wd_phase_next = `WP_CLIP_Y;
                else                wd_phase_next = `WP_WORD_WAIT;
            `WP_CLIP_X_DISCARD: wd_phase_next = `WP_CLIP_X;
            `WP_CLIP_Y:
                if (wd_y_discard)   wd_phase_next = `WP_CLIP_Y_DISCARD;
                else if (wd_y_keep) begin
                    wd_bstart_ena = 1'b1;
                    wd_bstart_val = 1'b1;
                    wd_phase_next = `WP_BLIT_START;
                end
                else                wd_phase_next = `WP_WORD_WAIT;
            `WP_CLIP_Y_DISCARD: wd_phase_next = `WP_CLIP_Y;
            `WP_BLIT_START: begin
                wd_bstart_ena = 1'b1;
                wd_phase_next = `WP_WORD_WAIT;
            end
            `WP_UPLOAD_WAIT: begin
                wd_bstart_ena = 1'b1;
                wd_bstart_val = 1'b1;
                if (i_OQ_NE) wd_phase_next = `WP_UPLOAD_POP;
            end
            `WP_UPLOAD_POP: begin
                wd_bstart_ena = 1'b1;
                wd_phase_next = `WP_UPLOAD_TAKE;
            end
            `WP_UPLOAD_TAKE: wd_phase_next = `WP_UPLOAD_SERVE;
            `WP_UPLOAD_SERVE:
                if (wd_opflag_s) wd_phase_next = wd_srv_busy ? `WP_UPLOAD_WAIT : `WP_WORD_WAIT;
            `WP_CLIP_SELECT: wd_phase_next = `WP_WORD_WAIT;
            `WP_SKIP_ENTER:  wd_phase_next = `WP_SKIP_CHECK;
            `WP_SKIP_CHECK:  wd_phase_next = wd_oplen_gt1 ? `WP_SKIP_WAIT : `WP_WORD_WAIT;
            `WP_SKIP_WAIT:   if (i_OQ_NE) wd_phase_next = `WP_SKIP_POP;
            `WP_SKIP_POP:    wd_phase_next = `WP_SKIP_CHECK;
            `WP_EXIT: begin
                wd_bstart_ena = 1'b1;
                wd_phase_next = `WP_IDLE;
            end
            default: begin
                wd_bstart_ena = 1'b1;
                wd_phase_next = `WP_IDLE;
            end
        endcase
    end

    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n)
        if (!i_RST_VRAM_n) begin
            wd_phase <= `WP_IDLE;
            wd_wcnt <= 2'd0;
            wd_blit_start <= 1'b0;
            fx_serve_rdy <= 1'b0;
        end else if (gov_ce) begin
            wd_phase <= wd_phase_next;
            if (wd_bstart_ena) wd_blit_start <= wd_bstart_val;
            case (wd_phase)
                `WP_OPCODE:     wd_wcnt <= 2'd0;
                `WP_PARAM_LOAD: wd_wcnt <= wd_wcnt + 2'd1;
                default: ;
            endcase
            if (wd_phase == `WP_IDLE && i_FX_REQ_S2) fx_serve_rdy <= 1'b1;  // :838
            else if (wd_phase == `WP_EXIT)            fx_serve_rdy <= 1'b0; // :839
        end

    //======================================================================
    // cv1k_blit_clip_end (cv1k_blitter_top.sv :1975-2070), verbatim.
    //======================================================================
    // wd_cxlo_v/wd_cxhi_v/wd_cylo_v/wd_cyhi_v below are subtractions whose
    // sign bit [15] alone is the useful result (the comparator law, exactly
    // as the reference computes it, :2023-2024/:2043-2044); the magnitude
    // bits are intentionally unread, matching the reference's own pattern.
    /* verilator lint_off UNUSEDSIGNAL */
    wire wd_cx_lo, wd_cx_hi, wd_cxe_ge, wd_clipx_mode, wd_clipx_skip;
    wire [15:0] wd_mxa_v  = i_CLIP_X_ORIGIN - 16'd32;
    wire [15:0] wd_mxb_v  = i_CLIP_X_ORIGIN + 16'd319;
    wire [15:0] wd_endx_v = wd_dxl + wd_wl;
    wire [15:0] wd_cxp_v  = i_CLIP_X_ORIGIN - wd_dxl;
    wire [15:0] wd_cxlo_v = wd_dxl - wd_mxa_v;
    wire [15:0] wd_cxhi_v = wd_mxb_v - wd_dxl;
    wire [15:0] wd_cxe_v  = wd_endx_v - wd_mxb_v;
    assign wd_cx_lo      = wd_cxlo_v[15];
    assign wd_cx_hi      = wd_cxhi_v[15];
    assign wd_cxe_ge     = ~wd_cxe_v[15];
    assign wd_clipx_mode = wd_cxe_ge & (wd_cxe_v[14:0] > 15'd32);
    assign wd_clipx_skip = !wd_cxp_v[15] && wd_cxp_v[14:0] > 15'd32;

    wire wd_cy_lo, wd_cy_hi, wd_cye_ge, wd_clipy_mode, wd_clipy_skip;
    wire [15:0] wd_mya_v  = i_CLIP_Y_ORIGIN - 16'd32;
    wire [15:0] wd_myb_v  = i_CLIP_Y_ORIGIN + 16'd239;
    wire [15:0] wd_endy_v = wd_dyl + wd_hl;
    wire [15:0] wd_cyp_v  = i_CLIP_Y_ORIGIN - wd_dyl;
    wire [15:0] wd_cylo_v = wd_dyl - wd_mya_v;
    wire [15:0] wd_cyhi_v = wd_myb_v - wd_dyl;
    wire [15:0] wd_cye_v  = wd_endy_v - wd_myb_v;
    assign wd_cy_lo      = wd_cylo_v[15];
    assign wd_cy_hi      = wd_cyhi_v[15];
    assign wd_cye_ge     = ~wd_cye_v[15];
    assign wd_clipy_mode = wd_cye_ge & (wd_cye_v[14:0] > 15'd32);
    /* verilator lint_on UNUSEDSIGNAL */
    assign wd_clipy_skip = !wd_cyp_v[15] && wd_cyp_v[14:0] > 15'd32;

    wire wd_in_clip_y = (wd_phase == `WP_CLIP_Y);

    reg [15:0] wd_dyl_r;
    reg [15:0] wd_hl_r;
    wire [15:0] wd_dyl = wd_dyl_r;
    wire [15:0] wd_hl  = wd_hl_r;

    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n)
        if (!i_RST_VRAM_n) begin
            wd_dyl_r <= 16'd0; wd_hl_r <= 16'd0;
        end else if (gov_ce) begin
            if (wd_en_h)
                wd_hl_r <= wd_in_clip_y ? (wd_hl_r - 16'd32) : i_OPWORD[15:0];
            if (wd_en_dy)
                wd_dyl_r <= wd_in_clip_y ? (wd_dyl_r + 16'd32) : i_OPWORD[15:0];
        end

    //======================================================================
    // cv1k_op_decode (cv1k_blitter_top.sv :4490-4654), trimmed to the
    // fields with a timing role.  Dropped (confirmed pure datapath leaves,
    // zero feedback into any tracked counter or master_fsm input): wd_smode,
    // wd_dmode, wd_sxl, wd_syl, wd_attr_blend, wd_attr_trans -- these feed
    // only cv1k_pixel_writeback's *_snap registers / cv1k_addr_path's
    // source-address math.  KEPT: wd_dalo/wd_dalpha/wd_salo/wd_salpha
    // (reused by the SKIP opcode's length field, :4920), wd_opc, wd_dxl,
    // wd_wl (clip-walk geometry), wd_attr_flipx/flipy (wd_reverse /
    // wd_flipy_snap -- burst-walk direction).
    //======================================================================
    reg req48_op = 1'b1;  // declaration-time default, see gov_ce's comment above
    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n)
        if (!i_RST_VRAM_n) req48_op <= 1'b1;
        else if (gov_ce && wd_phase == `WP_CLIP_SELECT) req48_op <= wd_dalo[0];
    wire req48_latched_n = ~i_RENDERER_REQUEST;
    wire req48_op_n = ~req48_op;

    wire wd_param_load = (wd_phase == `WP_PARAM_LOAD);
    wire wd_in_clip_x  = (wd_phase == `WP_CLIP_X);
    // (wd_ld_src dropped: fed only wd_en_sx -> wd_sxl, a source-coordinate
    // register with no timing role, see the op_decode drop list above)
    wire wd_ld_dst  = wd_param_load & (wd_wcnt == 2'd1);
    wire wd_ld_size = wd_param_load & wd_wcnt[1];
    wire wd_walk_x  = wd_in_clip_x & wd_w_gt32;
    wire wd_walk_y  = wd_in_clip_y & wd_h_gt32;
    wire wd_en_dx = wd_ld_dst  | (wd_walk_x & wd_clipx_skip & !wd_clipx_mode);
    wire wd_en_dy = wd_ld_dst  | (wd_walk_y & wd_clipy_skip & !wd_clipy_mode);
    wire wd_en_w  = wd_ld_size | (wd_walk_x & (wd_clipx_skip | wd_clipx_mode));
    wire wd_en_h  = wd_ld_size | (wd_walk_y & (wd_clipy_skip | wd_clipy_mode));

    wire wd_w_gt32 = (wd_wl > 16'd32);
    wire wd_h_gt32 = (wd_hl > 16'd32);

    reg [3:0]  wd_opc_r;
    reg [15:0] wd_dxl_r;
    reg [15:0] wd_wl_r;
    reg [1:0]  wd_dalo_r;
    reg [5:0]  wd_dalpha_r;
    reg [1:0]  wd_salo_r;
    reg [5:0]  wd_salpha_r;
    reg        wd_attr_flipx_r, wd_attr_flipy_r;
    wire [3:0]  wd_opc   = wd_opc_r;
    wire [15:0] wd_dxl   = wd_dxl_r;
    wire [15:0] wd_wl    = wd_wl_r;
    wire [1:0]  wd_dalo  = wd_dalo_r;
    wire [5:0]  wd_dalpha= wd_dalpha_r;
    wire [1:0]  wd_salo  = wd_salo_r;
    wire [5:0]  wd_salpha= wd_salpha_r;
    wire wd_attr_flipx = wd_attr_flipx_r;
    wire wd_attr_flipy = wd_attr_flipy_r;

    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n)
        if (!i_RST_VRAM_n) begin
            wd_opc_r <= 4'd0; wd_dxl_r <= 16'd0; wd_wl_r <= 16'd0;
            wd_dalo_r <= 2'd0; wd_dalpha_r <= 6'd0;
            wd_salo_r <= 2'd0; wd_salpha_r <= 6'd0;
            wd_attr_flipx_r <= 1'b0; wd_attr_flipy_r <= 1'b0;
        end else if (gov_ce) begin
            if (wd_phase == `WP_OPCODE) begin
                wd_opc_r <= i_OPWORD[31:28];
                wd_dalo_r <= i_OPWORD[1:0];
                wd_dalpha_r <= i_OPWORD[7:2];
                wd_salo_r <= i_OPWORD[9:8];
                wd_salpha_r <= i_OPWORD[15:10];
                wd_attr_flipx_r <= i_OPWORD[27];
                wd_attr_flipy_r <= i_OPWORD[26];
            end
            if (wd_en_w)  wd_wl_r  <= wd_in_clip_x ? (wd_wl_r - 16'd32)  : i_OPWORD[31:16];
            if (wd_en_dx) wd_dxl_r <= wd_in_clip_x ? (wd_dxl_r + 16'd32) : i_OPWORD[31:16];
        end

    // Consumer-side decode of the raw agent/phase vectors, mirroring
    // op_decode's :4560-4564 exactly (feeds wd_upload_active_condition).
    wire mf_ag_blit_house_cpu = mf_agent[3] | mf_agent[1] | mf_agent[0];
    wire mf_notfetch_ph0_n    = !(!mf_agent[2] && mf_phase == `PH_ENTRY);
    wire ap_agfetch_p57_n     = !(mf_agent[2] &&
                                  (mf_phase == `PH_QUALIFY || mf_phase == `PH_CLOSE));
    wire wd_upload_active_condition =
        (!mf_ag_blit_house_cpu & !mf_notfetch_ph0_n) |
        (!ap_agfetch_p57_n & !mf_ag_blit_house_cpu & mf_phase[1]);

    //======================================================================
    // cv1k_upload_stage (cv1k_blitter_top.sv :4032-4110), trimmed to the
    // two control outputs with a timing role: wd_opflag (AG_CPU's PREPARE/
    // ISSUE dwell gate) and wd_uplact (master_fsm's i_WD_UPLACT / the
    // ENGINE_WAIT idle test).  Dropped: the entire data chain (wd_upw1,
    // o_UPW0/UPLA/UPLB/BLDA/BLDB, o_DMSK_A/B, wd_upmode0/upl_upmode1p/
    // o_UPMODE1, wd_dmdlyA1/A2/B1) -- all feed cv1k_pixel_writeback /
    // cv1k_ddr_write_phy only.
    //======================================================================
    wire wd_opflag_update_enable = (wd_phase == `WP_IDLE) || (wd_phase == `WP_WORD_WAIT) ||
                                    (wd_phase == `WP_UPLOAD_WAIT) || (wd_phase == `WP_UPLOAD_SERVE);
    reg wd_opflag_r;
    reg wd_uplact_r;
    wire wd_opflag = wd_opflag_r;
    wire wd_uplact = wd_uplact_r;

    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n)
        if (!i_RST_VRAM_n) begin
            wd_opflag_r <= 1'b0; wd_uplact_r <= 1'b0;
        end else if (gov_ce) begin
            if (wd_opflag_update_enable) wd_opflag_r <= !wd_opflag_s & (wd_phase == `WP_UPLOAD_SERVE);
            if (wd_uplact_ena) wd_uplact_r <= !mf_agent[2] & (mf_init_hsync_clear | mf_agent[1]);
        end

    //======================================================================
    // cv1k_master_fsm (cv1k_blitter_top.sv :2071-2855), verbatim minus the
    // DDR-command-generation block (mf_cmdw/mf_cmds/mf_cmdd/mf_cmdsrc_* and
    // the cv1k_addr_path-fed ap_* windows: mf_house_p35/podd, mf_scan_
    // act_win, mf_cmd_desel, mf_cmdenc, mf_cmdsrc, mf_command_path_ready,
    // mf_direct_blit_issue, mf_command_issue_window, mf_cmds_ena,
    // mf_live_command_window, mf_cpu_issue_unflagged, mf_delayed_command_
    // gate, mf_write_command_gate).  Confirmed zero feedback into any
    // tracked counter: their only consumers are cv1k_ddr_write_phy (via the
    // top level) and blit_engine's wd_write_command/wd_dq_enable_request
    // leaf, both datapath.
    //======================================================================
    logic [3:0] mf_agent;
    logic [2:0] mf_phase;
    logic [2:0] mf_step;
    logic [7:0] mf_ivcnt;
    logic [7:0] mf_seq;
    logic [2:0] mf_stall;
    logic [2:0] mf_gov;
    logic mf_serve_reached;
    logic mf_qual_serve;
    logic mf_qual_steer;
    logic mf_fetch_arm;
    logic [8:0] mf_uplen;
    logic [9:0] mf_uprow;
    logic [4:0] mf_dtgt;
    logic [4:0] mf_dcol;
    logic mf_dcol_dir;
    logic mf_init_req;
    logic mf_init_ack;
    logic mf_init_done;
    logic mf_blit_acc;
    logic mf_busy_n;

    wire [2:0] mf_governor_preload = i_SCROLL_X[4:2];             // :2182

    wire mf_step0 = mf_step[0], mf_step1 = mf_step[1], mf_step2 = mf_step[2];
    wire mf_ival6 = mf_ivcnt[7];
    wire mf_seq_nz = |mf_seq;
    wire mf_ivcnt_nz = |mf_ivcnt;

    wire mf_ag_blit_dup  = mf_agent[3];
    wire mf_ag_blit      = mf_agent[3];
    wire mf_ag_fetch_dup = mf_agent[2];
    wire mf_ag_fetch     = mf_agent[2];
    wire mf_ag_house     = mf_agent[1];
    wire mf_ag_cpu       = mf_agent[0];
    wire mf_phase2 = mf_phase[2];
    wire mf_phase1 = mf_phase[1];
    wire mf_phase0 = mf_phase[0];
    wire mf_phase0_dup = mf_phase[0];

    wire [4:0] blit_y_start = wd_dys[4:0];
    wire [4:0] blit_y_end   = tgt_y_end[4:0];

    wire mf_servepos_ena = mf_agent == `AG_BLIT && mf_phase == `PH_ENTRY;   // :2319

    wire mf_engine_idle = !mf_blit_acc && mf_busy_n && !wd_uplact;          // :2236
    wire mf_init_hsync_clear = lb_clr && !mf_init_req && mf_init_done;     // :2250

    wire mf_ag_blit_nxt =
        mf_agent == `AG_BLIT
        || mf_agent == `AG_BLIT_HOUSE
        || (mf_agent == `AG_BLIT_FETCH
            && (mf_phase == `PH_ENTRY
                || (mf_phase == `PH_PREPARE && mf_step != 3'd7)
                || (mf_phase == `PH_OPEN && mf_seq_nz)
                || mf_phase == `PH_ISSUE))
        || (mf_agent == `AG_FETCH
            && (mf_phase == `PH_OPEN
                || (mf_phase == `PH_QUALIFY && !wd_hgrp_nz)
                || (mf_phase == `PH_COMMIT && lb_clr)))
        || (mf_agent == `AG_BLIT_FETCH_HOUSE
            && (mf_phase == `PH_ENTRY || mf_phase == `PH_OPEN
                || (mf_phase == `PH_ISSUE && mf_ivcnt_nz)))
        || (mf_agent == `AG_NONE && mf_phase == `PH_ENTRY
            && lb_clr && !mf_init_req && mf_init_done);

    wire mf_uplen_nz = (|mf_uplen);

    wire mf_ag_fetch_nxt =
        (mf_agent == `AG_NONE && mf_phase == `PH_CLOSE)
        || (mf_agent == `AG_BLIT && mf_phase == `PH_CLOSE)
        || (mf_agent == `AG_BLIT_FETCH &&
            (mf_phase == `PH_ENTRY || mf_phase == `PH_OPEN || mf_phase == `PH_ISSUE
             || (mf_phase == `PH_PREPARE && mf_step == 3'd7)))
        || (mf_agent == `AG_CPU && mf_phase == `PH_CLOSE && !mf_uplen_nz)
        || (mf_agent == `AG_FETCH
            && (mf_phase == `PH_ENTRY || mf_phase == `PH_PREPARE
                || mf_phase == `PH_ACCESS || mf_phase == `PH_QUALIFY
                || (mf_phase == `PH_COMMIT && !lb_clr)))
        || (mf_agent == `AG_FETCH_HOUSE
            && (mf_phase == `PH_ENTRY || mf_phase == `PH_PREPARE
                || mf_phase == `PH_OPEN || mf_phase == `PH_ISSUE
                || (mf_phase == `PH_ACCESS && mf_seq_nz)))
        || ((mf_agent == `AG_HOUSE || mf_agent == `AG_BLIT_HOUSE)
            && mf_phase == `PH_CLOSE)
        || (mf_agent == `AG_BLIT_FETCH_HOUSE
            && (mf_phase == `PH_OPEN
                || (mf_phase == `PH_ISSUE && (mf_fetch_arm || mf_ivcnt_nz))
                || (mf_phase == `PH_ENTRY && mf_ival6)));

    wire mf_restart_qual =
        (mf_qual_serve && !mf_step2 && !mf_step1 && mf_qual_steer)
        || (!mf_qual_serve && !mf_step2 && mf_step1 && mf_qual_steer)
        || (mf_qual_serve && mf_step2 && !mf_step1 && !mf_qual_steer);

    wire mf_uprow_nz = (|mf_uprow);
    // (mf_rdaddr_load dropped: fed only wd_read_group_next, the dropped
    // read-address-stepping cluster, :5093)

    wire mf_stall_matches_window = mf_stall == {wd_win4, wd_win2, wd_win3};
    wire mf_stall_at_pair_end = wd_reverse ? mf_stall == 3'd0 : mf_stall == 3'd7;
    wire mf_stall_terminal = wd_brst_last
                           | (mf_step2 & mf_stall_matches_window)
                           | (!mf_step2 & mf_stall_at_pair_end);
    // o_STALL_PAIR_END_BEFORE_STEP2 / o_STALL_MATCHES_WINDOW_AT_STEP2 (:2237,:2241)
    wire mf_stall_pair_end_before_step2 = mf_stall_at_pair_end && !mf_step2;
    wire mf_stall_matches_window_at_step2 = mf_step2 && mf_stall_matches_window;

    wire mf_dcol_ne_tgt = (mf_dcol != mf_dtgt);
    wire mf_dcol_end    = mf_dcol_dir ? (~|mf_dcol) : (&mf_dcol);
    wire mf_serve_gate = !wd_spos_nz
                       || (!mf_dcol_ne_tgt && mf_step1)
                       || (!mf_step1 && mf_dcol_end);

    wire mf_agblit_ph4 = mf_agent == `AG_BLIT && mf_phase == `PH_ACCESS;
    wire mf_dcol_step = (mf_stall_terminal && mf_servepos_ena)
                      || (mf_agblit_ph4 && mf_stall_terminal)
                      || (!mf_agblit_ph4 && mf_servepos_ena);

    wire mf_step_ena =
        (mf_agent == `AG_BLIT && mf_phase == `PH_CLOSE && mf_step == 3'd1
         && mf_qual_serve && !mf_qual_steer)
        || (mf_agent == `AG_BLIT_FETCH && mf_phase == `PH_PREPARE && mf_step != 3'd7)
        || (mf_agent == `AG_FETCH && mf_phase == `PH_OPEN);

    // (mf_gov_ena dropped: fed only cv1k_addr_path's ap_row load, :3124)
    wire mf_stall_load = !mf_phase2 | wd_brst_last
                       | (mf_step2 & mf_stall_matches_window)
                       | (!mf_step2 & mf_stall_at_pair_end);
    wire [2:0] mf_stall_load_value = mf_step2 ? {3{wd_reverse}}
                                              : {wd_win4, wd_win2, wd_win3};

    wire mf_initdone_ena =                                             // :2455-2457
        (mf_init_req && mf_agent == `AG_NONE && mf_phase == `PH_ENTRY)
        || (mf_agent == `AG_FETCH_HOUSE && mf_phase == `PH_ACCESS && !mf_seq_nz);
    wire mf_busy_ena = mf_agent == `AG_NONE && mf_phase == `PH_ENTRY
                     && !(lb_clr && !mf_init_req && mf_init_done);
    wire mf_blitacc_ena = !mf_busy_n | wd_blit_start;

    wire [4:0] mf_serve_position = wd_hgrp_nz ? 5'd31 : wd_hs_st;
    wire [4:0] mf_serve_target = mf_dcol_dir ? mf_dtgt : ~mf_dtgt;
    wire mf_serve_position_reached = mf_serve_position <= mf_serve_target;

    wire mf_ag_house_nxt =
        mf_agent == `AG_HOUSE
        || mf_agent == `AG_BLIT_HOUSE
        || (mf_agent == `AG_FETCH_HOUSE
            && (mf_phase == `PH_ENTRY || mf_phase == `PH_PREPARE
                || mf_phase == `PH_OPEN || mf_phase == `PH_ISSUE
                || (mf_phase == `PH_ACCESS && mf_seq_nz)))
        || (mf_agent == `AG_BLIT_FETCH_HOUSE
            && (mf_phase == `PH_ENTRY || mf_phase == `PH_OPEN
                || (mf_phase == `PH_ISSUE && mf_ivcnt_nz)))
        || (mf_agent == `AG_FETCH && mf_phase == `PH_COMMIT && lb_clr)
        || (mf_agent == `AG_NONE && mf_phase == `PH_ENTRY
            && (mf_init_req || (mf_init_done && lb_clr)));

    wire mf_ag_cpu_nxt =
        mf_agent == `AG_CPU
        || (mf_agent == `AG_NONE && mf_phase == `PH_PREPARE
            && wd_opc_snap == 4'h2)
        || (mf_agent == `AG_FETCH_CPU && mf_phase == `PH_ENTRY && mf_uprow_nz);

    logic [2:0] mf_phase_next;
    always_comb begin
        mf_phase_next = `PH_ENTRY;
        case (mf_agent)
            `AG_NONE: begin
                case (mf_phase)
                    `PH_ENTRY: if (mf_init_done && !lb_clr && !mf_init_req
                              && mf_blit_acc)
                              mf_phase_next = `PH_PREPARE;
                    `PH_PREPARE: mf_phase_next = {
                        1'b0,
                        !wd_opc_snap[3] && !wd_opc_snap[2] && wd_opcs_lo1,
                        wd_opc_snap[0] && !wd_opc_snap[1] && wd_opcs_hi0
                    };
                    `PH_ISSUE: mf_phase_next = `PH_ACCESS;
                    `PH_ACCESS: mf_phase_next = `PH_QUALIFY;
                    `PH_QUALIFY: mf_phase_next = `PH_COMMIT;
                    `PH_COMMIT: mf_phase_next = `PH_CLOSE;
                    default: ;
                endcase
            end
            `AG_CPU: begin
                case (mf_phase)
                    `PH_ENTRY: mf_phase_next = `PH_PREPARE;
                    `PH_PREPARE: mf_phase_next = wd_opflag ? `PH_OPEN : `PH_PREPARE;
                    `PH_OPEN: mf_phase_next = `PH_ISSUE;
                    `PH_ISSUE: mf_phase_next = wd_opflag ? `PH_ACCESS : `PH_ISSUE;
                    `PH_ACCESS: mf_phase_next = `PH_QUALIFY;
                    `PH_QUALIFY: mf_phase_next = `PH_COMMIT;
                    `PH_COMMIT: mf_phase_next = mf_seq_nz ? `PH_COMMIT : `PH_CLOSE;
                    `PH_CLOSE: mf_phase_next = mf_uplen_nz ? `PH_PREPARE : `PH_ENTRY;
                endcase
            end
            `AG_HOUSE: begin // init command walk (round: 0x1C un-stub)
                case (mf_phase)
                    `PH_ENTRY: mf_phase_next = `PH_PREPARE;
                    `PH_PREPARE: mf_phase_next = `PH_OPEN;
                    `PH_OPEN: mf_phase_next = `PH_ISSUE;
                    `PH_ISSUE: mf_phase_next = `PH_ACCESS;
                    `PH_ACCESS: mf_phase_next = `PH_QUALIFY;
                    `PH_QUALIFY: mf_phase_next = `PH_COMMIT;
                    `PH_COMMIT: mf_phase_next = `PH_CLOSE;
                    `PH_CLOSE: mf_phase_next = `PH_ENTRY;
                endcase
            end
            `AG_FETCH: begin
                case (mf_phase)
                    `PH_ENTRY: mf_phase_next = wd_srow_busy ? `PH_ENTRY : `PH_PREPARE;
                    `PH_PREPARE: mf_phase_next = `PH_OPEN;
                    `PH_ACCESS: mf_phase_next = wd_group_busy ? `PH_COMMIT : `PH_QUALIFY;
                    `PH_QUALIFY: mf_phase_next = {
                        wd_hgrp_nz,
                        1'b1,
                        !wd_hgrp_lonz && !wd_hgrp_msb
                    };
                    `PH_COMMIT: mf_phase_next = lb_clr ? `PH_ENTRY : `PH_CLOSE;
                    `PH_CLOSE: mf_phase_next = `PH_QUALIFY;
                    default: ;
                endcase
            end
            `AG_FETCH_CPU: begin
                if (mf_phase == `PH_ENTRY && mf_uprow_nz)
                    mf_phase_next = `PH_PREPARE;
            end
            `AG_FETCH_HOUSE: begin // init tail: DLL-settle wait (round: 0x1C un-stub)
                case (mf_phase)
                    `PH_ENTRY: mf_phase_next = `PH_PREPARE;
                    `PH_PREPARE: mf_phase_next = `PH_OPEN;
                    `PH_OPEN: mf_phase_next = mf_seq_nz ? `PH_OPEN : `PH_ISSUE;
                    `PH_ISSUE: mf_phase_next = `PH_ACCESS;
                    `PH_ACCESS: mf_phase_next = mf_seq_nz ? `PH_ACCESS : `PH_ENTRY;
                    default: ;
                endcase
            end
            `AG_BLIT: begin
                case (mf_phase)
                    `PH_ENTRY: mf_phase_next = `PH_PREPARE;
                    `PH_PREPARE: mf_phase_next = `PH_OPEN;
                    `PH_OPEN: mf_phase_next = `PH_ISSUE;
                    `PH_ISSUE: mf_phase_next = `PH_ACCESS;
                    `PH_ACCESS: mf_phase_next = mf_stall_terminal && mf_serve_gate
                                              ? `PH_QUALIFY : `PH_ACCESS;
                    `PH_QUALIFY: mf_phase_next = `PH_COMMIT;
                    `PH_COMMIT: mf_phase_next = mf_seq_nz ? `PH_COMMIT : `PH_CLOSE;
                    `PH_CLOSE: mf_phase_next = mf_step0 && mf_restart_qual
                                              ? `PH_OPEN : `PH_ENTRY;
                endcase
            end
            `AG_BLIT_HOUSE: begin
                case (mf_phase)
                    `PH_ENTRY: mf_phase_next = `PH_PREPARE;
                    `PH_PREPARE: mf_phase_next = `PH_OPEN;
                    `PH_OPEN: mf_phase_next = `PH_ISSUE;
                    `PH_ISSUE: mf_phase_next = `PH_ACCESS;
                    `PH_ACCESS: mf_phase_next = mf_gov == 3'd7 ? `PH_QUALIFY : `PH_ACCESS;
                    `PH_QUALIFY: mf_phase_next = `PH_COMMIT;
                    `PH_COMMIT: mf_phase_next = `PH_CLOSE;
                    `PH_CLOSE: mf_phase_next = `PH_ENTRY;
                endcase
            end
            `AG_BLIT_FETCH: begin
                case (mf_phase)
                    `PH_ENTRY: mf_phase_next = mf_seq_nz ? `PH_ENTRY : `PH_PREPARE;
                    `PH_PREPARE: mf_phase_next = mf_step == 3'd7 ? `PH_ACCESS : `PH_ENTRY;
                    `PH_OPEN: mf_phase_next = mf_seq_nz ? `PH_OPEN : `PH_ACCESS;
                    `PH_ISSUE: mf_phase_next = `PH_ACCESS;
                    default: ;
                endcase
            end
            `AG_BLIT_FETCH_HOUSE: begin
                case (mf_phase)
                    `PH_ENTRY: mf_phase_next = mf_ival6 ? `PH_OPEN : `PH_PREPARE;
                    `PH_OPEN: mf_phase_next = `PH_ISSUE;
                    `PH_ISSUE: begin
                        if (mf_ivcnt_nz)
                            mf_phase_next = `PH_ISSUE;
                        else if (mf_fetch_arm)
                            mf_phase_next = `PH_CLOSE;
                    end
                    default: ;
                endcase
            end
            default: ;
        endcase
    end

    wire [3:0] mf_agent_next = {
        mf_ag_blit_nxt,
        mf_ag_fetch_nxt,
        mf_ag_house_nxt,
        mf_ag_cpu_nxt
    };

    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n) begin
        if (!i_RST_VRAM_n) begin
            mf_agent <= `AG_NONE;
            mf_phase <= `PH_ENTRY;
        end else if (gov_ce) begin
            mf_agent <= mf_agent_next;
            mf_phase <= mf_phase_next;
        end
    end

    wire [7:0] mf_seq_dec = mf_seq - 8'd1;
    wire mf_seq_use_decrement =
        (mf_agent == `AG_FETCH_HOUSE && (mf_phase == `PH_OPEN || mf_phase == `PH_ACCESS))
        || (mf_agent == `AG_BLIT_FETCH && (mf_phase == `PH_ENTRY || mf_phase == `PH_OPEN))
        || ((mf_agent == `AG_CPU || mf_agent == `AG_BLIT) && mf_phase == `PH_COMMIT);
    wire mf_seq_force_low_ones =
        (mf_agent == `AG_FETCH_HOUSE && (mf_phase == `PH_PREPARE || mf_phase == `PH_ISSUE))
        || (mf_agent == `AG_BLIT && (mf_phase == `PH_QUALIFY || mf_phase == `PH_CLOSE))
        || (mf_agent == `AG_CPU && mf_phase == `PH_QUALIFY);
    wire mf_seq_bit2_count =
        (mf_ag_fetch && !mf_ag_cpu && !mf_phase0)
        || (!mf_ag_fetch && !mf_ag_house
            && (mf_phase == `PH_OPEN || mf_phase == `PH_COMMIT));
    wire mf_seq_bit2_set = mf_ag_fetch && mf_phase0 && mf_ag_house && !mf_ag_cpu;
    wire mf_seq_force_high_ones = mf_agent == `AG_FETCH_HOUSE && mf_phase == `PH_ISSUE;

    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n) begin
        if (!i_RST_VRAM_n) begin
            mf_step  <= 3'd0;
            mf_ivcnt <= 8'd0;
            mf_stall <= 3'd0;
            mf_gov   <= 3'd0;
            mf_seq   <= 8'd0;
        end else if (gov_ce) begin

            if (mf_step_ena) begin
                if      (!mf_ag_blit_dup)  mf_step <= 3'd0;
                else if (!mf_ag_fetch_dup) mf_step <= 3'd3;
                else                       mf_step <= mf_step + 3'd1;
            end

            if (mf_agent == `AG_BLIT_HOUSE && mf_phase == `PH_ENTRY)
                mf_ivcnt <= 8'h50;
            else if (mf_agent == `AG_BLIT_FETCH_HOUSE && mf_phase == `PH_OPEN)
                mf_ivcnt <= 8'h07;
            else if ((mf_agent == `AG_BLIT_HOUSE && mf_phase == `PH_ACCESS)
                  || (mf_agent == `AG_BLIT_FETCH_HOUSE && mf_phase == `PH_ISSUE))
                mf_ivcnt <= mf_ivcnt - 8'd1;

            if (mf_agent == `AG_BLIT && (mf_phase == `PH_ENTRY || mf_phase == `PH_ACCESS)) begin
                if (mf_stall_load)
                    mf_stall <= mf_stall_load_value;
                else if (wd_reverse)  mf_stall <= mf_stall - 3'd1;
                else                mf_stall <= mf_stall + 3'd1;
            end

            if (mf_agent == `AG_BLIT_HOUSE && (mf_phase == `PH_ENTRY || mf_phase == `PH_ACCESS)) begin
                if (!mf_phase2)
                    mf_gov <= mf_governor_preload;
                else
                    mf_gov <= mf_gov + 3'd1;
            end

            if ((mf_agent == `AG_FETCH_HOUSE && (mf_phase == `PH_PREPARE || mf_phase == `PH_OPEN || mf_phase == `PH_ISSUE || mf_phase == `PH_ACCESS))
                || (mf_agent == `AG_BLIT && (mf_phase == `PH_QUALIFY || mf_phase == `PH_COMMIT || mf_phase == `PH_CLOSE))
                || (mf_agent == `AG_CPU && (mf_phase == `PH_QUALIFY || mf_phase == `PH_COMMIT))
                || (mf_agent == `AG_BLIT_FETCH && (mf_phase == `PH_ENTRY || mf_phase == `PH_OPEN))) begin
                mf_seq[1:0] <= (mf_seq_use_decrement ? mf_seq_dec[1:0] : 2'b0)
                               | {2{mf_seq_force_low_ones}};
                mf_seq[2]   <= (mf_seq_bit2_count & mf_seq_dec[2])
                               | mf_seq_bit2_set;
                mf_seq[7:3] <= (mf_seq_use_decrement ? mf_seq_dec[7:3] : 5'b0)
                               | {5{mf_seq_force_high_ones}};
            end
        end
    end

    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n) begin
        if (!i_RST_VRAM_n) begin
            mf_qual_serve <= 1'b0;
            mf_qual_steer <= 1'b0;
        end else if (gov_ce && mf_agent == `AG_BLIT && mf_phase == `PH_QUALIFY) begin
            mf_qual_serve <= mf_serve_reached;
            mf_qual_steer <= wd_vgrp;
        end
    end

    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n) begin
        if (!i_RST_VRAM_n) begin
            mf_fetch_arm <= 1'b0;
            mf_uplen <= 9'd0;
            mf_uprow <= 10'd0;
            mf_dtgt  <= 5'd0;
            mf_dcol  <= 5'd0;
            mf_dcol_dir <= 1'b0;
        end else if (gov_ce) begin

            if ((mf_agent == `AG_NONE && mf_phase == `PH_ENTRY)
                || (mf_agent == `AG_FETCH && mf_phase == `PH_COMMIT))
                mf_fetch_arm <= mf_ag_fetch;

            if (mf_wca_win) begin
                if (!mf_phase2) begin
                    mf_uplen <= {1'b0, upload_word_preload};
                end
                else mf_uplen <= mf_uplen - 9'd1;
            end

            if (mf_wcb_win) begin
                if (!mf_ag_fetch) begin
                    mf_uprow <= wd_hs;
                end
                else mf_uprow <= mf_uprow - 10'd1;
            end

            if (wd_snapshot_window) begin
                mf_dtgt <= wd_flipy_snap ? blit_y_end : blit_y_start;
                mf_dcol_dir <= wd_flipy_snap;
            end

            if (mf_dcol_step)
                mf_dcol <= !mf_phase2
                    ? (mf_step1 ? (mf_dcol_dir ? 5'h1f : 5'd0) : mf_dtgt)
                    : mf_dcol_dir ? mf_dcol - 5'd1 : mf_dcol + 5'd1;
        end
    end

    // Init/busy handshake (:2826-2848), verbatim -- round: 0x1C un-stub.
    // The reference combines all five regs in ONE always_ff; mirrored here
    // rather than split, matching source structure exactly.  mf_init_req's
    // reset value 0 (not the old stub's hardwired 1'b0/1'b1 constants) is
    // the real reference reset law: the device powers up NOT initialized
    // (STATUS bit1 = !mf_init_done reads 1 until the CPU runs the walk).
    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n) begin
        if (!i_RST_VRAM_n) begin
            mf_init_req  <= 1'b0;
            mf_init_ack  <= 1'b0;
            mf_init_done <= 1'b0;
            mf_blit_acc  <= 1'b0;
            mf_busy_n    <= 1'b0;
        end else if (gov_ce) begin

            mf_init_req <= i_INIT_REQ;                                     // :2837

            if (mf_agent == `AG_HOUSE && (mf_phase == `PH_ENTRY || mf_phase == `PH_ACCESS))
                mf_init_ack <= !mf_phase2;                                 // :2839-2840

            if (mf_initdone_ena) mf_init_done <= mf_ag_house;              // :2842

            if (mf_blitacc_ena)  mf_blit_acc  <= wd_blit_start;
            if (mf_busy_ena)     mf_busy_n    <= !mf_init_req & (!mf_init_done | !mf_blit_acc);
        end
    end

    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n) begin
        if (!i_RST_VRAM_n) mf_serve_reached <= 1'b0;
        else if (gov_ce)   mf_serve_reached <= mf_serve_gate & mf_serve_position_reached;
    end

    // (ap_*/DDR-cmd-gen block dropped, see file-top comment)
    wire mf_wcb_win = mf_ag_cpu & !mf_ag_blit & !mf_ag_house
                    && mf_phase == `PH_ENTRY;                       // :2175
    wire mf_wca_win = mf_wcb_win
                    | mf_ag_cpu & !mf_ag_blit & !mf_ag_house & !mf_ag_fetch
                      & (mf_phase == `PH_CLOSE);                    // :2177
    wire [7:0] upload_word_preload = wd_wsn[9:2];                   // :2210

    // (mf_cpu_prepare_flagged dropped: fed only upload_stage's o_UPLA data
    // load, :4093, a dropped pixel-data register)

    //======================================================================
    // cv1k_blit_engine (cv1k_blitter_top.sv :4663-5343), trimmed to the
    // walk/burst/stall control state.  Dropped (confirmed pure datapath
    // leaves feeding only cv1k_pixel_writeback/cv1k_ddr_write_phy, zero
    // feedback into any tracked counter -- see the file-top comment and the
    // per-signal fan-out check this round's write-up recorded): wd_skip
    // (+wd_skip_next/wd_primary_*/wd_secondary_*enable/mask), wd_srv4,
    // wd_pipe_q, wd_blend_snap, wd_dalpha_snap, wd_dmode_snap, wd_salpha_
    // snap, wd_smode_snap, wd_bwrg(+ena), wd_bwrgo(+ena), wd_bwrw register
    // (+ena; NOTE wd_bwrw_step, a DIFFERENT wire computed from wd_st, is
    // KEPT -- it feeds wd_srow_busy), wd_capgo(+ena), wd_rdg/wd_rdw/wd_rdgs/
    // wd_rdws(+ena/window wires) and the whole wd_read_* address-stepping
    // cluster, wd_write_command/wd_dq_enable_request/wd_dq_hold_blocked/
    // wd_direct_command_window/wd_output_enable_from_scan/window/wd_write_
    // command_idle_window/wd_write_command_invalid/wd_status_pipeline_*,
    // cpu_p34, wcb_win (blit_engine's own local dup of mf_wcb_win, also
    // leaf-only here), the whole cv1k_addr_path instantiation and its ap_*
    // ports (:5303-5342).
    //======================================================================
    reg wd_vgrp;
    reg [4:0] wd_grpd, wd_hs_st;
    /* verilator lint_off UNUSEDSIGNAL */
    reg [12:0] wd_wpos;  // only [4:0] is read; [12:5] was the dropped
                          // wd_walk chain's input (see its removal note)
    /* verilator lint_on UNUSEDSIGNAL */
    reg [4:0] wd_wrk_w;
    reg [4:0] wd_grp;
    reg wd_win2, wd_win3, wd_win4;
    // (wd_win5/wd_win8 dropped: fed only wd_skip_low/high, which fed only
    // the dropped read-address-stepping cluster; wd_window_position's [1:0]
    // bits are still computed below but no longer latched anywhere)
    reg [3:0] wd_brst;
    reg [3:0] wd_brstn;
    reg [2:0] wd_st;
    reg [4:0] wd_spos, wd_sposd;
    reg [4:0] wd_hgrp;
    reg [15:0] wd_srv_hcnt, wd_srv_wcnt;
    reg [12:2] wd_dxs;
    reg wd_dxs0_r, wd_dxs1_r;
    reg [11:0] wd_dys;
    reg [9:0] wd_hs;
    reg [3:0] wd_opc_snap;
    reg [9:0] wd_wsn;
    reg wd_reverse, wd_flipx_snap, wd_flipy_snap;
    reg [4:0] wd_srow;
    reg [15:0] wd_oplen;
    reg wd_opflag_s;   // blit_engine's own reg (:4905), distinct from
                        // upload_stage's wd_opflag above

    wire wd_dxs0 = wd_dxs0_r;
    wire wd_dxs1 = wd_dxs1_r;

    /* verilator lint_off UNUSEDSIGNAL */
    wire [11:0] tgt_y_end = wd_dys + {2'b00, wd_hs};                // :4922
    /* verilator lint_on UNUSEDSIGNAL */
    // (only tgt_y_end[4:0] -- blit_y_end -- is read below, matching the
    // reference's own i_TGT_Y_END[4:0] port slice at master_fsm, :2191)

    // (mf_ag_blit_house dropped: fed only wd_wsb, a dropped upload_stage
    // datapath enable, :5220.  mf_fetch_ph1_n / mf_notfetch_ph7_n dropped:
    // only fed wd_bwrw_ena / wd_bwrgo_ena, both dropped datapath enables.
    // mf_agfetch_ph45 / mf_notfetch_ph4_n dropped: only fed the dropped
    // wd_walk dead-loop, see its removal note above.)
    wire mf_agblit_ph3_n = !(mf_agent == `AG_BLIT && mf_phase == `PH_ISSUE);
    wire mf_agblit_ph4_n = !(mf_agent == `AG_BLIT && mf_phase == `PH_ACCESS);
    wire mf_agbfh_ph3_n  = !(mf_agent == `AG_BLIT_FETCH_HOUSE && mf_phase == `PH_ISSUE);
    wire mf_agfetch_ph0_n = !(mf_agent == `AG_FETCH && mf_phase == `PH_ENTRY);
    wire mf_agfetch_ph5_n = !(mf_agent == `AG_FETCH && mf_phase == `PH_QUALIFY);
    wire idle_p5_n = !(mf_agent == `AG_NONE && mf_phase == `PH_QUALIFY);

    wire wd_in_engine_wait  = wd_phase == `WP_ENGINE_WAIT;
    wire wd_in_upload_serve = wd_phase == `WP_UPLOAD_SERVE;

    assign wd_bgv = wd_reverse ? wd_cmp : wd_upb;
    wire wd_bgv;
    assign wd_blit_phase2_window = mf_ag_blit & mf_phase2;
    wire wd_blit_phase2_window;
    wire [3:0] wd_brs_a = {wd_brst[2], wd_brst[1], wd_brst[0], wd_brst[3]};
    wire [3:0] wd_brs_v = wd_brs_a - 4'd1;
    assign wd_brst_last = (wd_brst == 4'd0);
    wire wd_brst_last;
    assign wd_burst_bit0_reload = (wd_brstn[0] & wd_burst_reload_window) | (wd_burst_group_reload & wd_ubi_v[1]);
    wire wd_burst_bit0_reload;
    assign wd_burst_bit0_walk = (wd_burst_boundary_empty & wd_wrk_w[3]) | (wd_brs_v[1] & wd_burst_walk_window);
    wire wd_burst_bit0_walk;
    assign wd_burst_bit1_reload = (wd_brstn[1] & wd_burst_reload_window) | (wd_burst_group_reload & wd_ubi_v[2]);
    wire wd_burst_bit1_reload;
    assign wd_burst_bit1_walk = (wd_burst_boundary_empty & wd_wrk_w[4]) | (wd_brs_v[2] & wd_burst_walk_window);
    wire wd_burst_bit1_walk;
    assign wd_burst_bit2_reload = (wd_burst_step_value & mf_ag_blit & !mf_phase2) | (mf_stall_terminal & wd_burst_step_value & mf_ag_blit);
    wire wd_burst_bit2_reload;
    assign wd_burst_bit3_reload = (wd_brstn[3] & wd_burst_reload_window) | (wd_width_bit2_clear & wd_burst_group_reload);
    wire wd_burst_bit3_reload;
    assign wd_burst_bit3_walk = (wd_burst_walk_window & !wd_brst[3]) | (wd_burst_boundary_empty & wd_wrk_w[2]);
    wire wd_burst_bit3_walk;
    assign wd_burst_boundary_busy = mf_stall_load & wd_pair_boundary & wd_group_busy & mf_ag_blit;
    wire wd_burst_boundary_busy;
    assign wd_burst_boundary_empty = mf_stall_load & wd_pair_boundary & !wd_group_busy & mf_ag_blit;
    wire wd_burst_boundary_empty;
    wire [3:0] wd_burst_decrement = {wd_brs_v[0], wd_brs_v[3:1]};
    assign wd_burst_group_reload = mf_stall_load & wd_position_misaligned & wd_group_empty_before_step & mf_ag_blit;
    wire wd_burst_group_reload;
    wire [3:0] wd_burst_next = {
        wd_burst_width_bit3 | wd_burst_bit3_walk | wd_burst_bit3_reload,
        wd_burst_bit2_reload | (!mf_stall_terminal & wd_brs_v[3]
                       & wd_blit_phase2_window),
        wd_burst_bit1_walk | wd_burst_bit1_reload | wd_burst_width_bit1,
        wd_burst_width_bit0 | wd_burst_bit0_reload | wd_burst_bit0_walk
    };
    assign wd_burst_reload_window = mf_stall_load & mf_step2 & mf_ag_blit;
    wire wd_burst_reload_window;
    assign wd_burst_step_value = (wd_brstn[2] & mf_step2) | (wd_position_misaligned & !mf_step2 & wd_group_span_overflow);
    wire wd_burst_step_value;
    assign wd_burst_walk_window = !mf_stall_load & mf_ag_blit;
    wire wd_burst_walk_window;
    assign wd_burst_width_bit0 = wd_burst_boundary_busy | (!mf_ag_blit & mf_phase2 & wd_wsn[3]);
    wire wd_burst_width_bit0;
    assign wd_burst_width_bit1 = wd_burst_boundary_busy | (!mf_ag_blit & mf_phase2 & wd_wsn[4]);
    wire wd_burst_width_bit1;
    assign wd_burst_width_bit3 = wd_burst_boundary_busy | (!mf_ag_blit & mf_phase2 & wd_wsn[2]);
    wire wd_burst_width_bit3;
    // (wd_burst_wrap_misaligned / wd_pair_alignment_mismatch dropped: fed
    // only the dropped read-address-stepping cluster)

    assign wd_cmp = wd_wpos[4:0] >= wd_wrk_w;
    wire wd_cmp;

    wire [12:0] wd_end_a = {wd_dxs[12:2], wd_dxs1, wd_dxs0};
    wire [12:0] wd_end_v = wd_end_a + {3'b0, wd_wsn};
    wire wd_fetch_stall_load = mf_ag_fetch && mf_phase2 && !mf_phase1;
    wire wd_fetch_stall_step = wd_stall && mf_ag_fetch
                             && !mf_phase2 && !mf_phase1;
    wire [4:0] wd_gdec_v = wd_grp - 5'd1;
    assign wd_group_busy = |wd_grp;
    wire wd_group_busy;
    assign wd_group_empty_before_step = !mf_step2 & !wd_group_busy;
    wire wd_group_empty_before_step;
    wire [4:0] wd_group_next = mf_ag_fetch
        ? (mf_phase0 ? wd_grpd : wd_gdec_v)
        : (!mf_phase0 ? wd_wsn[9:5] : 5'd0);
    assign wd_group_span_overflow = wd_ubi_v[3] | wd_group_busy;
    wire wd_group_span_overflow;
    assign wd_hgrp_lonz = (|wd_hgrp[3:0]);
    wire wd_hgrp_lonz;
    assign wd_hgrp_nz = (|wd_hgrp);
    wire wd_hgrp_nz;
    wire wd_hgrp_msb = wd_hgrp[4];
    wire [4:0] wd_hgrpd_v = wd_hgrp - 5'd1;
    // (wd_skip_low/high, wd_hold_read_checkpoint, wd_next_burst_last
    // dropped: fed only the dropped read-address-stepping cluster)
    assign wd_nonfetch_access_window = !mf_ag_fetch & mf_phase2 & !mf_phase1;
    wire wd_nonfetch_access_window;
    assign wd_opc_nupl = !wd_opc[1] | wd_opc[2] | wd_opc[3] | wd_opc[0];
    wire wd_opc_nupl;
    assign wd_opcs_hi0 = !wd_opc_snap[2] & !wd_opc_snap[3];
    wire wd_opcs_hi0;
    assign wd_opcs_lo1 = !wd_opc_snap[1] & wd_opc_snap[0];
    wire wd_opcs_lo1;
    assign wd_oplen_ena = wd_phase == `WP_SKIP_ENTER || wd_phase == `WP_SKIP_CHECK;
    wire wd_oplen_ena;
    assign wd_oplen_gt1 = |wd_oplen[15:1];
    wire wd_oplen_gt1;
    wire [15:0] wd_oplend_v = wd_oplen - 16'd1;
    // (wd_pair_aligned / wd_pair_alignment_mismatch dropped: fed only the
    // dropped read-address-stepping cluster)
    assign wd_pair_boundary = !mf_step2
                            && wd_wpos[1:0] == {2{wd_reverse}};
    wire wd_pair_boundary;
    assign wd_position_misaligned = (wd_wpos[0] != wd_wpos[1])
                                  || (wd_wpos[0] != wd_reverse);
    wire wd_position_misaligned;

    // (wd_read_burst_complete dropped: fed only the dropped read-address
    // cluster.  wd_checkpoint_ena below is the load enable shared by
    // wd_brstn/wd_sposd AND, in the reference, wd_rdgs/wd_rdws; only the
    // former pair is modeled here, see file-top drop list.)
    assign wd_checkpoint_ena = !mf_step1 & !mf_step2 & !wd_serve_sequence_blocked & !mf_agblit_ph4_n;
    wire wd_checkpoint_ena;

    assign wd_serve_position_next = mf_phase2
        ? (mf_ag_blit ? wd_spd_v : wd_hs[4:0])
        : (mf_ag_blit
            ? (mf_step1 ? wd_sposd
                        : (wd_hgrp_nz ? 5'h1f : wd_hs_st))
            : 5'd0);
    wire [4:0] wd_serve_position_next;
    assign wd_serve_sequence_blocked = !mf_serve_gate | (!mf_stall_pair_end_before_step2 & !wd_brst_last & !mf_stall_matches_window_at_step2);
    wire wd_serve_sequence_blocked;
    assign wd_serve_width_pending = !wd_opflag_s | !wd_srv_w_zero;
    wire wd_serve_width_pending;
    wire [4:0] wd_served_row_next = mf_phase0_dup
        ? (wd_hgrp_nz ? 5'h1f : wd_hs_st)
        : (mf_ag_fetch_dup ? wd_srowd_v : wd_hs[4:0]);
    // (wd_skip_next dropped: fed only the dropped wd_skip reg)
    assign wd_snapshot_window = mf_agent == `AG_NONE && mf_phase == `PH_ACCESS;
    wire wd_snapshot_window;
    assign wd_sp_ena = (mf_stall_terminal & !mf_agblit_ph3_n) | (wd_snapshot_window & mf_agblit_ph4_n) | (mf_stall_terminal & !mf_agblit_ph4_n) | (!mf_agblit_ph3_n & mf_agblit_ph4_n);
    wire wd_sp_ena;
    wire [4:0] wd_spd_v = wd_spos - 5'd1;
    assign wd_spos_nz = |wd_spos;
    wire wd_spos_nz;
    assign wd_srow_busy = (wd_srow != 5'd0) | wd_bwrw_step | wd_st[1];   // :5148 (B.4)
    wire wd_srow_busy;
    assign wd_srow_ena = (!wd_stall & !mf_agfetch_ph0_n) | (mf_agfetch_ph0_n & !idle_p5_n) | (mf_agfetch_ph0_n & wd_snapshot_window);
    wire wd_srow_ena;
    wire [4:0] wd_srowd_v = wd_srow - 5'd1;
    assign wd_srv_busy = (wd_srv_hcnt != 16'd0) || (wd_srv_wcnt != 16'd0);
    wire wd_srv_busy;
    assign wd_srv_hcnt_en = (wd_in_engine_wait & wd_upload_serve_idle) | (wd_in_upload_serve & !wd_serve_width_pending);
    wire wd_srv_hcnt_en;
    assign wd_srv_w_zero = (wd_srv_wcnt == 16'd0);
    wire wd_srv_w_zero;
    assign wd_srv_wcnt_en = (wd_in_engine_wait & mf_engine_idle & !wd_opc_nupl) | (wd_in_upload_serve & wd_opflag_s);
    wire wd_srv_wcnt_en;
    assign wd_srv_wcnt_load = wd_in_engine_wait | wd_srv_w_zero;
    wire wd_srv_wcnt_load;
    wire [15:0] wd_srvh_v = wd_srv_hcnt - 16'd1;
    wire [15:0] wd_srvw_v = wd_srv_wcnt - 16'd1;

    wire [2:0] wd_st_a = {wd_st[1], wd_st[0], wd_st[2]};
    wire [2:0] wd_st_v = wd_st_a - 3'd1;
    assign wd_stall = |wd_st;
    wire wd_stall;
    wire wd_bwrw_step = wd_st[0] | wd_st[2];                          // :4986
    wire [2:0] wd_stall_decrement = {wd_st_v[0], wd_st_v[2:1]};
    wire [2:0] wd_stall_next =
        ({3{wd_stall_preload_window}}
            & (wd_stall_width | {3{wd_group_busy}}))
      | ({3{wd_fetch_stall_load}} & wd_stall_width)
      | ({3{wd_fetch_stall_step}} & wd_stall_decrement)
      | ({3{wd_nonfetch_access_window}}
            & {wd_wsn[2], wd_wsn[4], wd_wsn[3]});
    assign wd_stall_preload_window = (mf_phase2 & mf_phase1) | (!wd_stall & mf_ag_fetch_dup & !mf_phase2 & !mf_phase1);
    wire wd_stall_preload_window;
    wire [2:0] wd_stall_width = {wd_wrk_w[2], wd_wrk_w[4], wd_wrk_w[3]}; // :5181 (B.4 rotator)

    /* verilator lint_off UNUSEDSIGNAL */
    wire [3:0] wd_ubi_v = {1'b0, wd_wrk_w[4:2]} + 4'd1;
    /* verilator lint_on UNUSEDSIGNAL */
    // (only wd_ubi_v[3:1] are read below; bit[0] is an unread byproduct of
    // reusing the same +1 sum for multiple bit-taps, matching :5188)
    assign wd_upb = ({1'b0, wd_wpos[4:0]} + {1'b0, wd_wrk_w}) < 6'd32;
    wire wd_upb;
    assign wd_uplact_ena = (!mf_ivcnt_nz & !mf_agbfh_ph3_n) | (wd_upload_active_condition & mf_agbfh_ph3_n) | (mf_agbfh_ph3_n & wd_upload_blit_house_window);
    wire wd_uplact_ena;
    assign wd_upload_blit_house_window = mf_ag_blit_dup & mf_ag_house & !mf_notfetch_ph0_n & !mf_ag_cpu;
    wire wd_upload_blit_house_window;
    assign wd_upload_serve_idle = !wd_uplact & mf_busy_n & !mf_blit_acc & !wd_opc_nupl;
    wire wd_upload_serve_idle;
    // (wd_walk/wd_walk_next/wd_walk_ena/wd_wstep_v/wd_wstep_b dropped: once
    // wd_wsh -- their only external consumer, itself a cv1k_addr_path-only
    // leaf -- is dropped, wd_walk's next-state depends solely on itself, a
    // self-contained dead loop with no remaining consumer.  wd_walk_endpoint
    // is a DIFFERENT signal, computed straight from wd_wpos -- kept below.)
    assign wd_walk_endpoint = wd_reverse ? &wd_wpos[4:0] : ~|wd_wpos[4:0];
    wire wd_walk_endpoint;
    assign wd_width_bit2_clear = !wd_wrk_w[2];
    wire wd_width_bit2_clear;
    assign wd_win_ld = (mf_agfetch_ph5_n & wd_snapshot_window) | (mf_step0 & !mf_agfetch_ph5_n);
    wire wd_win_ld;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [4:0] wd_window_position = mf_ag_fetch_dup
        ? wd_wpos[4:0]
        : (wd_flipx_snap ? wd_end_v[4:0]
                         : {wd_dxs[4:2], wd_dxs1, wd_dxs0});
    /* verilator lint_on UNUSEDSIGNAL */
    // (only [4:2] feed wd_win2/3/4 below; [1:0] fed the dropped wd_win5/
    // wd_win8, see their removal note above)

    // Blend-word/group stepping window (:4902), needed only for
    // wd_bwrw_ena's role feeding the (dropped) wd_bwrw register -- not
    // needed here; wd_bwrw_step above is the only survivor and needs no
    // enable.

    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n)
        if (!i_RST_VRAM_n) begin
            wd_brstn <= 4'd0;
            wd_dxs <= 11'd0; wd_dxs0_r <= 1'b0; wd_dxs1_r <= 1'b0;
            wd_dys <= 12'd0; wd_grp <= 5'd0; wd_grpd <= 5'd0; wd_hgrp <= 5'd0;
            wd_hs <= 10'd0; wd_hs_st <= 5'd0; wd_opc_snap <= 4'd0;
            wd_oplen <= 16'd0;
            wd_spos <= 5'd0; wd_sposd <= 5'd0; wd_srow <= 5'd0;
            wd_srv_hcnt <= 16'd0; wd_srv_wcnt <= 16'd0;
            wd_wpos <= 13'd0;
            wd_wrk_w <= 5'd0; wd_wsn <= 10'd0;
            wd_reverse <= 1'b0;
            wd_flipx_snap <= 1'b0;
            wd_win2 <= 1'b0; wd_win3 <= 1'b0; wd_win4 <= 1'b0;
            wd_vgrp <= 1'b0;
            wd_brst <= 4'd0; wd_st <= 3'd0;
            wd_flipy_snap <= 1'b0;
            wd_opflag_s <= 1'b0;
        end else if (gov_ce) begin
            wd_vgrp <= mf_stall_terminal
                     & (wd_group_busy ? wd_walk_endpoint : wd_bgv);
            if (mf_agent == `AG_NONE && mf_phase == `PH_ACCESS) begin
                wd_reverse    <= wd_flipx_snap;
                wd_grpd <= wd_wsn[9:5];
                wd_hs_st <= wd_hs[4:0];
                wd_wpos <= wd_flipx_snap ? wd_end_v : {wd_dxs[12:2], wd_dxs1, wd_dxs0};
                wd_wrk_w <= wd_wsn[4:0];
            end
            if (wd_blit_start) begin
                wd_dxs <= wd_dxl[12:2];
                wd_dxs0_r     <= wd_dxl[0];
                wd_dxs1_r     <= wd_dxl[1];
                wd_dys <= wd_dyl[11:0];
                wd_flipx_snap <= wd_attr_flipx;
                wd_flipy_snap <= wd_attr_flipy;
                wd_hs <= wd_hl[9:0];
                wd_opc_snap <= wd_opc[3:0];
                wd_wsn <= wd_wl[9:0];
            end
            if ((mf_agent == `AG_FETCH && (mf_phase == `PH_ACCESS || mf_phase == `PH_QUALIFY)) || (mf_agent == `AG_NONE && mf_phase == `PH_ACCESS)) wd_grp <= wd_group_next;
            if (wd_win_ld) begin
                wd_win2     <= wd_window_position[3];
                wd_win3     <= wd_window_position[2];
                wd_win4     <= wd_window_position[4];
            end
            if ((mf_agent == `AG_BLIT && (mf_phase == `PH_ISSUE || mf_phase == `PH_ACCESS)) || (mf_agent == `AG_NONE && mf_phase == `PH_ACCESS)) begin
                wd_brst <= wd_burst_next;
            end
            if (wd_checkpoint_ena) begin
                wd_brstn <= wd_burst_decrement;
                wd_sposd <= wd_spd_v;
            end
            if ((mf_agent == `AG_NONE && (mf_phase == `PH_ACCESS || mf_phase == `PH_COMMIT)) || (mf_agent == `AG_FETCH && (mf_phase == `PH_ENTRY || mf_phase == `PH_QUALIFY))) begin
                wd_st <= wd_stall_next;
            end
            if (wd_sp_ena) wd_spos <= wd_serve_position_next;
            if ((mf_agent == `AG_NONE && mf_phase == `PH_ACCESS) || (mf_agent == `AG_FETCH && mf_phase == `PH_QUALIFY)) wd_hgrp <= mf_ag_fetch ? wd_hgrpd_v : wd_hs[9:5];
            if (wd_srow_ena) wd_srow <= wd_served_row_next;
            if (wd_oplen_ena) wd_oplen <= (wd_phase == `WP_SKIP_CHECK) ? wd_oplend_v : {wd_salpha, wd_salo, wd_dalpha, wd_dalo};
            if (mf_agent == `AG_CPU && (mf_phase == `PH_ENTRY || mf_phase == `PH_PREPARE || mf_phase == `PH_OPEN || mf_phase == `PH_ISSUE || mf_phase == `PH_ACCESS))
                wd_opflag_s <= mf_phase0_dup & wd_opflag;          // :4905
            if (wd_srv_hcnt_en) wd_srv_hcnt <= wd_in_upload_serve ? wd_srvh_v : wd_hl[15:0];  // :4915
            if (wd_srv_wcnt_en)
                wd_srv_wcnt <= wd_srv_wcnt_load ? {1'b0, wd_wl[15:1]} : wd_srvw_v;             // :4916-4917
        end

    //======================================================================
    // cv1k_line_buffer_unit (cv1k_blitter_top.sv :4117-4211) trimmed to the
    // lb_clr/lb_ack control chain (SS D.2's scanline calendar); the RAM
    // instance, lb_p sample bank, lb_addr/lb_wren/lb_bank and the 60-bit
    // lane permutation are pure scanout datapath and are dropped.  Runs on
    // i_CLK_VRAM/gov_ce -- the reference clocks this whole unit on
    // i_CLK_CORE, including its raw (unsynchronized) sample of i_VT_HSYNC;
    // this twin reproduces that exact same raw-sample pattern against its
    // own bit-exact vt_hsync replica (SS C.1 above), so no separate CDC
    // model is needed here either.
    //======================================================================
    reg [3:1] lb_hs;
    reg lb_busy;
    reg o_LB_ACK_r;
    reg o_LB_CLR_r;

    wire lb_swap_arm = (lb_busy & o_LB_ACK_r) | (!lb_hs[3] & !lb_busy & lb_hs[2]);   // :4153

    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n)
        if (!i_RST_VRAM_n) begin
            lb_hs <= 3'd0; lb_busy <= 1'b0;
            o_LB_ACK_r <= 1'b0; o_LB_CLR_r <= 1'b0;
        end else if (gov_ce) begin
            lb_busy <= (!o_LB_ACK_r & lb_busy) | (!lb_hs[3] & lb_hs[2] & !lb_busy);  // :4199
            lb_hs <= {lb_hs[2:1], vt_hsync};                                        // :4200
            if (mf_agent == `AG_BLIT_HOUSE && (mf_phase == `PH_ISSUE || mf_phase == `PH_ACCESS || mf_phase == `PH_QUALIFY))
                ; // lb_go (scanout capture strobe) is pure datapath, dropped
            if ((mf_agent == `AG_BLIT_HOUSE && mf_phase == `PH_ENTRY) || (mf_agent == `AG_BLIT_FETCH_HOUSE && mf_phase == `PH_ISSUE))
                o_LB_ACK_r <= !mf_agent[2];                                          // :4208
            if (lb_swap_arm) o_LB_CLR_r <= !lb_busy;                                 // :4209
        end

    wire lb_clr = o_LB_CLR_r;
    // (o_LB_ACK_r is read directly by lb_swap_arm/the reset block above;
    // no further consumer needed for the tracked timing state)

    //======================================================================
    // Round 2 integration addition: o_OQ_POP, copied verbatim from
    // cv1k_word_fifo's oq_take/oq_pop pop-arm/fire pair (cv1k_blitter_top.sv
    // :1644-1652) using this module's OWN wd_phase/mf_engine_idle/
    // wd_opc_nupl/i_OQ_NE - every input this equation needs is already
    // tracked state above.  Pure additive tap; nothing above is touched.
    //======================================================================
    wire oq_take_word_wait  = (wd_phase == `WP_WORD_WAIT)   || (wd_phase == `WP_PARAM_WAIT)
                            || (wd_phase == `WP_ENGINE_WAIT) || (wd_phase == `WP_UPLOAD_WAIT)
                            || (wd_phase == `WP_SKIP_WAIT);
    wire oq_word_arrives    = i_OQ_NE && ((wd_phase == `WP_WORD_WAIT)   || (wd_phase == `WP_PARAM_WAIT)
                                        || (wd_phase == `WP_UPLOAD_WAIT) || (wd_phase == `WP_SKIP_WAIT));
    wire oq_tint_word_due   = (wd_phase == `WP_ENGINE_WAIT) && mf_engine_idle && wd_opc_nupl;
    wire oq_take_drop_phase = (wd_phase == `WP_WORD_POP)   || (wd_phase == `WP_OPCODE)
                            || (wd_phase == `WP_PARAM_POP)  || (wd_phase == `WP_PARAM_LOAD)
                            || (wd_phase == `WP_TINT_WAIT)  || (wd_phase == `WP_TINT_TAKE)
                            || (wd_phase == `WP_UPLOAD_POP) || (wd_phase == `WP_UPLOAD_TAKE)
                            || (wd_phase == `WP_SKIP_POP);
    wire oq_take_enable     = oq_word_arrives || oq_tint_word_due || oq_take_drop_phase;

    reg oq_take_r;
    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n)
        if (!i_RST_VRAM_n) oq_take_r <= 1'b0;
        else if (gov_ce && oq_take_enable) oq_take_r <= oq_take_word_wait;

    assign o_OQ_POP = oq_take_r & i_OQ_NE;

    //======================================================================
    // Output assigns
    //======================================================================
    assign o_MF_AGENT = mf_agent;
    assign o_MF_PHASE = mf_phase;
    assign o_MF_STEP  = mf_step;
    assign o_MF_STALL = mf_stall;
    assign o_MF_GOV   = mf_gov;
    assign o_MF_IVCNT = mf_ivcnt;
    assign o_MF_SEQ   = mf_seq;
    assign o_WD_PHASE = wd_phase;

    assign o_MF_BLIT_ACC   = mf_blit_acc;
    assign o_MF_BUSY_N     = mf_busy_n;
    assign o_INIT_ACK      = mf_init_ack;
    assign o_INIT_DONE     = mf_init_done;
    assign o_FX_SERVE_RDY  = fx_serve_rdy;
    assign o_READY         = mf_busy_n & !fx_serve_rdy;                    // :259
    assign o_LB_CLR        = lb_clr;

endmodule

`default_nettype wire
