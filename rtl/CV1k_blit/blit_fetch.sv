`default_nettype none
//============================================================================
// blit_fetch.sv - CV1000-B blitter op-list fetch unit     [H2 -> round 2a]
//
// ROUND 2a (docs/blit_gov2_design.md SS C, docs/blitter_gov_alignment_plan.md
// SS7): repaced from the legacy governed-pacing fetch to the REFERENCE'S
// authentic bus protocol (blit_orig_codex/cv1k_blitter_top.sv's
// cv1k_oplist_fetch, :1370-1577, copied verbatim below - fx_ph/fx_go/
// fx_back/fx_breq/fx_addr/fx_wcnt are the SAME equations, same names).  The
// three runtime pace tables (o_pace_exec2brq/chunk/upld) and the governed
// fetch-window hold (o_fetch_hold/i_hold) are GONE - design doc SS E.3: no
// closed-form analog exists in the reference, so there is nothing to tune.
// The bus backpressure is fx_fifo_full, computed off a REAL 64-deep
// dual-clock FIFO dedicated to the timing twin (blit_gov) - see "TWIN TAP"
// below - matching design doc SS C.1's "the twin's modeled 64-word FIFO
// occupancy (the twin's word-walker consumption instants)" architecture
// note: BREQ cadence is gated by the TWIN's consumption, never by
// blit_draw's, so the data plane stays fully decoupled/native-speed.
// PINKSWTS FIX (docs/pinkswts_gov_regression.md R2): plus dp_afull, the
// data-plane FIFO's own almost-full guard (see fx_stall) - the data
// plane's half of the reference's single-FIFO full law, engaged only when
// blit_draw falls behind the twin's walk; the draw datapath itself is
// still never throttled.
//
// THREE independent consumers of the SAME captured-longword stream
// (cap_fire/cap_data below), matching the reference's three FIFOs
// (cv1k_word_fifo main + cv1k_word_fifo_1clk staging + this round's own
// twin tap standing in for a second read port on the reference's main
// FIFO).  cap_fire/cap_data (section B) - the SAME i_CLK edge i_D_oe (the
// real served-word tick) asserts it (round-2b fix, docs/
// blitter_gov_alignment_plan.md SS7 appendix, 2026-08-25 entries) - is the
// one lossless DATA SOURCE all three read from.  A prior version of this
// fix tried anchoring the twin tap / staging FIFO's PUSH INSTANT to the
// reference's own fixed "oq_push = fx_serve+2 CKIO" protocol offset
// (cv1k_blitter_top.sv :1679-1680) using i_D_oe/i_D DIRECTLY as the source
// at that offset instant; that is wrong because it reads whatever word
// happens to be on the bus 2 CKIO after fx_serve rather than the word
// CAPTURED at that logical position - CV1k_sdram's bursty, faster-than-
// 1/CKIO service (section B) means those are not the same word once the
// controller runs ahead.  ROUND-2c FIX (this round, docs/
// blitter_gov_alignment_plan.md SS7 appendix, 2026-08-25 "twin anchor
// pending" entry): the twin tap alone re-anchors its PUSH/REVEAL instant
// to that same fx_serve+2 CKIO law, but sources the WORD from the already-
// lossless-captured stream (a small physical-capture-vs-reveal pointer
// split inside the twin tap itself, section E) rather than the raw bus -
// this restores blit_gov's Round-1-proven word-arrival cadence (one
// word/CKIO, reference-timed) without reintroducing the stale-word bug.
// DATA PLANE and STAGING READBACK are UNCHANGED: both still sample
// cap_fire/cap_data directly, same edge as capture, at the controller's
// real native (possibly faster-than-1/CKIO) pace.
//   1. DATA PLANE (unchanged from legacy): skid -> 16-bit split -> a large
//      dual-clock gray-pointer FIFO -> blit_draw, at blit_draw's own native,
//      unthrottled pace.  This walker also does the op-framing (END/UPLOAD
//      payload sizing) blit_draw's stream has always depended on - REUSED
//      VERBATIM from the pre-round-2a file, only its cap_fire/cap_data
//      source changed (now the authentic FX_DATA cadence instead of the old
//      governed S_RD state).
//   2. TWIN TAP (new): a real 64-deep, 32-bit-native dual-clock FIFO,
//      CKIO-write / VRAM-read, whose sole consumer is blit_gov (via
//      o_twin_ne/o_twin_word, popped by i_twin_pop = blit_gov's new
//      o_OQ_POP tap).  Its write-side occupancy IS fx_fifo_full - the
//      twin's own word-walker cadence gates the bus, exactly per design
//      doc SS C.1/SS D.2's architecture line.  Round-2c: the FIFO's WRITE
//      (reveal) pointer advances on the reference's oq_push law, not on
//      cap_fire - see section E.
//   3. STAGING READBACK (new, design doc SS E.4 / this round's CS6 gap):
//      a 64-deep single-clock (CKIO) FIFO backing reg 0x20 (REG_STAGING_DATA)
//      and STATUS bits 2/3 (rb_full / !rb_ne), popped by blit_regs on a CPU
//      read of 0x20.
//
// EXEC-while-busy (design doc SS B.5): fx_go fires UNCONDITIONALLY on every
// i_exec pulse (no o_busy gate, no pend_exec queue - the legacy "queue one,
// games never do this" invented behavior is gone).  fx_ph/fx_addr are NOT
// redirected mid-tenure (the new i_list_addr only latches at FX_IDLE, which
// fx_go does not force entry to) - this reproduces the reference's real,
// un-designed corner case.  IMPLEMENTED this round (an earlier version of
// this file wrongly treated it as an out-of-scope simplification - it is
// not optional): the reference's one-CKIO-cycle async FIFO-pointer flush
// on every fx_go (fx_rst = !i_RUN || fx_go, :1421) is reproduced verbatim
// on every FIFO-shaped piece of state in this file (see the "EXEC-
// triggered FIFO flush" block below) - required because the fetch's own
// free-running prefetch (design doc SS C.1) routinely leaves a stale
// post-EXIT tail in the FIFOs even on a perfectly ordinary single-EXEC
// list; without the flush, a second EXEC's walker desyncs on that stale
// tail, permanently loses op framing, and the fetch free-runs forever.
// blit_gov's own wd_phase/master-fsm state is still NOT reset (matching
// the reference exactly), so the corruption this causes remains real and
// un-cleaned-up, per SS B.5 - only the FIFO pointers are disciplined.
//
// Vendor (non-MISTER_SDRAM) SDRAM pin generation is SECONDARY this round:
// it drives the same standard, separately-enabled CS_n/RAS_n/CAS_n/WE_n/A
// pins the pre-round-2a file used (bank=addr[22:21], row=addr[20:10],
// col=addr[11:2]) - proven against the real MT48LC2M32B2 model - retimed to
// the new FX_* phase boundaries (ACT on the FX_OPEN grant edge, READ every
// FX_DATA cycle, PRECHARGE-ALL in FX_POST_DATA).  It is NOT a reproduction
// of the reference's exotic 4-pin shared io_SDR_CMD ASIC pin-sharing scheme
// (cv1k_blitter_top.sv :269-273, :1542-1564) - that encoding multiplexes the
// SAME physical pins between the CPU's own SDRAM controller and the fetch
// unit on the real ASIC, a Cave-silicon-specific concern with no analog in
// either MiSTer target (controller #1 owns the pins outright; the vendor
// chip model has ordinary separate command pins).  Row-crossing mid-chunk
// re-ACT (legacy's run_left/S_RP re-open) is also dropped for this
// secondary arm - named simplifications, neither reachable from the
// MISTER_SDRAM arm (controller #1 handles both internally, unaffected).
//============================================================================
module blit_fetch #(
    parameter int unsigned CAS_LAT       = 3,      // vendor-arm ONLY, see the
                                                   // i_D_oe port comment below
                                                   // - the MISTER_SDRAM arm's
                                                   // own capture (section B)
                                                   // no longer uses a fixed
                                                   // depth at all (round-2b
                                                   // fix: same-edge capture,
                                                   // no delay line to size)
    parameter int unsigned FIFO_WORDS    = 32768   // data-plane (blit_draw)
                                                   // FIFO depth, 16-bit words;
                                                   // unchanged from legacy -
                                                   // design doc SS C.1 item 3
                                                   // retires the WINDOW=512
                                                   // model this depth used to
                                                   // stand in for, but the
                                                   // depth itself is cheap and
                                                   // "today's structures" per
                                                   // the two-plane rule, so it
                                                   // is kept rather than tuned
)(
    input  wire        i_CLK,
    input  wire        i_CKIO_PCEN,      // pulses the i_CLK cycle CKIO rises
    input  wire        i_RST_n,

    // kick from blit_regs
    input  wire        i_exec,           // 1-cycle pulse (i_CLK domain) =
                                         // the reference's i_FX_START_REQ
    input  wire [28:0] i_list_addr,      // byte address of the op list (CS3)

    // SH-3 bus arbitration
    output wire        o_BREQ_n,
    input  wire        i_BACK_n,

    // vendor-arm SDRAM pins (secondary this round - see header)
    output reg  [25:0] o_A,
    output reg         o_CS_n,
    output reg         o_RAS_n,
    output reg         o_CAS_n,
    output reg         o_WE,             // SDRAM WE_n (the RD_WR pin)
    output reg  [3:0]  o_DQM,
    input  wire [31:0] i_D,              // resolved shared data bus
    input  wire        i_D_oe,           // i_D is a served-word tick on THIS
                                         // edge (see section B below):
                                         // MISTER_SDRAM arm wires CV1k_sdram's
                                         // o_G_RDATA_OE here directly (a raw
                                         // i_CLK single-edge pulse, consumed
                                         // same-edge, no delay); vendor arm
                                         // ties it 1 (i_D there is already
                                         // CAS_LAT-delay-matched by the
                                         // caller, no separate tick exists)

    // attribute FIFO consumer (i_CLK_RD = VRAM domain; FWFT face unchanged -
    // o_fifo_word is the head while o_fifo_valid, i_fifo_pop advances) -
    // blit_draw's data plane, byte-for-byte unchanged from legacy
    input  wire        i_CLK_RD,
    input  wire        i_RST_RD_n,
    output wire        o_fifo_valid,
    output wire [15:0] o_fifo_word,
    input  wire        i_fifo_pop,

    // TWIN TAP (round 2a, new): native 32-bit FWFT port, VRAM domain, sole
    // consumer = blit_gov.  Occupancy on the write (CKIO) side of this
    // FIFO is fx_fifo_full - see header.
    output wire        o_twin_ne,
    output wire [31:0] o_twin_word,
    input  wire        i_twin_pop,       // = blit_gov.o_OQ_POP

    // blit_gov's fx_serve_rdy (VRAM/gov_ce domain) - the ONE signal this
    // fetch needs back from the twin (fx_fifo_full's other operand and the
    // FX_BOUNDARY continuation/exit test).  Caught into the CKIO domain
    // below with a single PCEN-gridded flop (fx_serve_rdy is held for an
    // entire op-list walk, never narrow - a toggle CDC is not needed; the
    // reference itself crosses this exact signal with a bare, unsynced
    // level read, and the domains are same-PLL rationally related - see
    // the fsr_s1 comment for why the earlier 2-FF form was trimmed).
    input  wire        i_fx_serve_rdy_vrm,

    // staging readback (round 2a, new: reg 0x20 / STATUS bits 2-3, design
    // doc SS E.4).  Single-clock (CKIO), popped by blit_regs on a CPU read.
    output wire        o_stg_ne,
    output wire        o_stg_full,
    output wire [31:0] o_stg_data,
    input  wire        i_stg_pop,

    // status: o_busy is a STATUS bit4 term again since the pinkswts fix
    // (blit_top.sv three-term busy = ~gov_ready | this | draw busy,
    // docs/pinkswts_gov_regression.md R1); o_done still only feeds the
    // H8p vitals dot.
    output reg         o_busy,
    output reg         o_done,

    // o_MEM_* transaction sideband (docs/blit_mem_port_guide.md; unchanged
    // contract - one outstanding REQ, LEN=16, DE = FIFO pop strobe).  Timed
    // off THIS module's own authentic FX_* cadence now, not a governed pace
    // table; see the port guide for why that is fine (the controller has no
    // REQ-to-DE timing requirement beyond "FWFT head valid by each DE").
    output reg         o_MEM_REQ,       // 1 i_CLK pulse at the BREQ-assert edge
    output wire        o_MEM_WR,        // fetch is read-only: tied 0
    output reg  [28:0] o_MEM_ADDR,      // chunk byte address ([28:26] = area)
    output reg  [4:0]  o_MEM_LEN,       // longword beats this tenure reads
    output wire        o_MEM_DE,        // 1 i_CLK pulse per captured longword
                                        // (= cap_fire, section B - a
                                        // continuous same-edge pop, not a
                                        // registered one; see the FIFO's own
                                        // "pop takes effect at the closing
                                        // edge" contract, CV1k_sdram.sv's
                                        // cv1s_fifo header)

    // H8l bring-up taps (pure exports for the board vitals panel)
    output wire        o_dbg_skidw,     // one pulse per longword into the skid
    output wire        o_dbg_wfault,    // walker parked in W_FAULT

    // H8A list-integrity taps (unchanged semantics - see legacy header)
    output reg  [31:0] o_dbg_hcap,
    output reg  [15:0] o_dbg_ccap,
    output reg  [31:0] o_dbg_hwlk,
    output reg  [15:0] o_dbg_cwlk
);

    //------------------------------------------------------------------
    // A. Authentic fetch protocol (cv1k_oplist_fetch, cv1k_blitter_top.sv
    //    :1370-1577, copied verbatim - CKIO domain).
    //------------------------------------------------------------------
    typedef enum logic [2:0] {
        FX_IDLE         = 3'd0,
        FX_OPEN         = 3'd1,
        FX_DATA         = 3'd2,
        FX_POST_DATA    = 3'd3,
        FX_COMMAND_GAP  = 3'd4,
        FX_WAIT_RELEASE = 3'd5,
        FX_CLOSE        = 3'd6,
        FX_BOUNDARY     = 3'd7
    } fx_ph_e;
    fx_ph_e fx_ph, fx_ph_next;

    reg  [28:0] fx_addr;                 // byte address (legacy addressing
                                         // convention kept; reference uses a
                                         // 21-bit longword/15-bit-CPU-reg
                                         // split specific to its own CS3
                                         // window - not reused here, see
                                         // header)
    reg  [3:0]  fx_wcnt;                 // 0..15, one FX_DATA longword/edge
    reg         fx_go, fx_back, fx_breq;

    // fx_serve_rdy catch: ONE PCEN-gridded flop (pinkswts round, bus-
    // frequency parity vs the reference - law analysis delta D5).  The
    // reference reads its walker's clk_core register RAW in the CKIO
    // domain (cv1k_blitter_top.sv :799 <- :831-840, no synchronizer -
    // same-PLL rationally-related domains); the previous 2-FF form here
    // made the end-of-list stop land 2 CKIO cycles late, occasionally
    // buying a whole extra 64-byte tenure per list, and ate start-of-list
    // margin.  One catch flop is the minimal safe form on the same
    // reasoning as the reference's raw read (the level is held for whole
    // list walks, never narrow).
    reg fsr_s1;
    always_ff @(posedge i_CLK or negedge i_RST_n)
        if (!i_RST_n) fsr_s1 <= 1'b0;
        else if (i_CKIO_PCEN) fsr_s1 <= i_fx_serve_rdy_vrm;
    wire fx_serve_rdy = fsr_s1;

    // fx_fifo_full: occupancy (pushes - synced pops) of the TWIN TAP FIFO
    // (SS C below) at/above 32 words - the SAME i_OQ_WCMP[5] test the
    // reference's fx_fifo_full uses, now against the twin's own real
    // consumption instead of a modeled counter (design doc SS C.1
    // architecture note: these are the same quantity by construction, since
    // the twin's word_phase walk IS the reference's walker).
    wire        fx_fifo_full;

    // Data-plane backpressure (pinkswts fix, docs/pinkswts_gov_regression.md
    // R2): in the reference the ONE word FIFO is both the op queue AND the
    // draw stream, so its >=32 full test throttles the bus by the real
    // consumer's pace.  This file's MiSTer split (twin tap for the walker,
    // big data-plane FIFO for blit_draw) kept only the twin's half of that
    // law; when blit_draw falls behind the twin's reference-timed walk
    // (heavy PS lists) the fetch kept requesting until the data FIFO filled
    // and the skid overflowed.  dp_afull (registered in section D: data
    // FIFO occupancy >= FIFO_WORDS-128 halfwords, the reserve covering one
    // in-flight tenure + a full skid) is the data plane's half, OR-ed in
    // wherever the reference consults its full flag - the pause lands only
    // at tenure boundaries (FX_BOUNDARY park / fx_hold), never mid-tenure,
    // and the draw datapath itself remains unthrottled.
    reg         dp_afull;     // driven in section D (data FIFO write side)
    wire        fx_stall = fx_fifo_full | dp_afull;
    wire        fx_hold = fx_ph[2] & fx_ph[0] & fx_serve_rdy & !fx_stall;
    wire        fx_wlast = &fx_wcnt;

    assign o_BREQ_n = ~fx_breq;

    always_comb begin
        fx_ph_next = fx_ph;
        case (fx_ph)
            FX_IDLE:         if (fx_go)   fx_ph_next = FX_OPEN;
            FX_OPEN:         if (fx_back) fx_ph_next = FX_DATA;
            FX_DATA:         if (fx_wlast) fx_ph_next = FX_POST_DATA;
            FX_POST_DATA:    fx_ph_next = FX_COMMAND_GAP;
            FX_COMMAND_GAP:  fx_ph_next = FX_WAIT_RELEASE;
            FX_WAIT_RELEASE: if (!fx_back) fx_ph_next = FX_CLOSE;
            FX_CLOSE:        fx_ph_next = FX_BOUNDARY;
            FX_BOUNDARY: begin
                if (!fx_serve_rdy)   fx_ph_next = FX_IDLE;
                else if (!fx_stall)  fx_ph_next = FX_OPEN;
            end
            default: fx_ph_next = FX_IDLE;
        endcase
    end

    // i_exec (blit_regs' o_exec) is only ONE i_CLK (c102) cycle wide, not a
    // full CKIO period - it is cleared unconditionally every i_CLK edge in
    // blit_regs, regardless of i_CKIO_PCEN phase.  A PCEN-gated block that
    // samples it directly (`if (i_CKIO_PCEN) fx_go <= i_exec;`) can miss it
    // outright depending on which of the two i_CLK edges per CKIO period it
    // lands on - not a rare corner, a ~50/50 race on every single EXEC,
    // caught here because diag_1k's first (fully deterministic) EXEC always
    // lands on the losing phase while ibara's boot-sequence EXECs happen to
    // win it by chance.  Legacy blit_fetch.sv avoided this by catching
    // i_exec in an UNGATED always-block statement (`if (i_exec) ... pend_exec
    // <= 1'b1; ...`) before any CKIO-domain consumer ever looked at it; this
    // exec_latch reproduces that exact catch-and-hold pattern, decoupled
    // from the authentic fx_go/fx_ph equations below (which stay verbatim).
    reg exec_latch;
    always_ff @(posedge i_CLK or negedge i_RST_n)
        if (!i_RST_n) exec_latch <= 1'b0;
        else if (i_exec)      exec_latch <= 1'b1;  // ungated catch
        else if (i_CKIO_PCEN) exec_latch <= 1'b0;  // consumed into fx_go below

    // CKIO discipline (H2 header rule, carried into round 2a): every
    // bus-facing state advances on i_CLK @ i_CKIO_PCEN only, never a raw
    // i_CLK edge - i_CLK is c102 = 2x CKIO, so an ungated block here would
    // race this FSM at twice the reference's own rate and desync it from
    // the CKIO-rate capture pipeline below (caught by gate 2: a real
    // "pop on empty" $fatal from CV1k_sdram's read FIFO on first EXEC).
    always_ff @(posedge i_CLK or negedge i_RST_n)
        if (!i_RST_n) begin
            fx_addr <= 29'd0;
            fx_ph   <= FX_IDLE;
            fx_wcnt <= 4'd0;
            fx_go   <= 1'b0;
            fx_back <= 1'b0;
            fx_breq <= 1'b0;
        end else if (i_CKIO_PCEN) begin
            fx_back <= !i_BACK_n;         // every CKIO cycle, unconditional
            fx_go   <= exec_latch | i_exec;  // every CKIO cycle, unconditional -
                                             // design doc SS B.5: no busy gate
            fx_ph   <= fx_ph_next;

            if (fx_ph == FX_IDLE)
                fx_addr <= i_list_addr;
            else if (fx_ph == FX_DATA)
                fx_addr <= fx_addr + 29'd4;

            if ((fx_ph == FX_IDLE) || (fx_ph == FX_BOUNDARY))
                fx_wcnt <= 4'd0;
            else if (fx_ph == FX_DATA)
                fx_wcnt <= fx_wcnt + 4'd1;

            if (fx_hold)                       fx_breq <= fx_ph != FX_WAIT_RELEASE;
            else if ((fx_ph == FX_IDLE) && fx_go) fx_breq <= 1'b1;
            else if (fx_ph == FX_WAIT_RELEASE)    fx_breq <= 1'b0;
        end

    // o_busy: EXEC .. (gov retired & fetch wound down).  A READY term
    // again since the pinkswts fix (see port comment): set on the EXEC
    // catch, cleared only once FX_BOUNDARY sees fx_serve_rdy low - a
    // conservative cover of the whole fetch activity window.
    always_ff @(posedge i_CLK or negedge i_RST_n)
        if (!i_RST_n) begin
            o_busy <= 1'b0; o_done <= 1'b0;
        end else if (i_CKIO_PCEN) begin
            o_done <= 1'b0;
            if (exec_latch | i_exec)                        o_busy <= 1'b1;
            else if (fx_ph == FX_BOUNDARY && !fx_serve_rdy) begin
                o_busy <= 1'b0;
                o_done <= 1'b1;
            end
        end

    //------------------------------------------------------------------
    // EXEC-triggered FIFO flush (docs/blit_gov2_design.md SS B.5;
    // cv1k_blitter_top.sv :1421 fx_rst = !i_RUN || fx_go).  The reference
    // async-flushes BOTH its word FIFOs' pointer/occupancy state, in BOTH
    // clock domains, for exactly the one CKIO cycle fx_go is high, on
    // EVERY EXEC (no busy gate) - i_RUN has no MiSTer analog (the core is
    // either in reset or running), so fx_flush = fx_go here.
    //
    // This is NOT an optional simplification (an earlier version of this
    // file treated it as one - wrong, per live review): the fetch
    // legitimately free-runs its prefetch up to ~2 blocks (64 words) past
    // the walker's own EXIT consumption (design doc SS C.1's "free-runs
    // the... window until EXIT is CONSUMED"), so a real, working list
    // commonly leaves a stale tail of already-fetched-but-unconsumed
    // post-EXIT words sitting in the FIFOs.  Without this flush, a SECOND
    // EXEC's walker starts reading that stale tail: it silently
    // reinterprets garbage as a header word, permanently loses op framing,
    // and never finds a real EXIT again - fx_serve_rdy (hence READY) never
    // reasserts and the fetch free-runs forever (a real, reproduced
    // failure: BREQ tenures climbing into the millions, STATUS never
    // returning ready for the game's next EXEC).
    //
    // Applies to every FIFO-shaped piece of state in this file: the data
    // plane's skid queue + framing state + its own dual-clock FIFO
    // pointers (both domains, SS D/E below), the twin-tap FIFO (both
    // domains, SS E), and the single-clock staging FIFO (SS F) - these
    // three constitute the MiSTer-side split of what the reference's
    // single cv1k_word_fifo (+ cv1k_word_fifo_1clk) instance owns.
    //
    // blit_gov's own wd_phase/master-fsm state is deliberately NOT reset
    // here, matching the reference exactly (design doc SS B.5: "wd_phase
    // is NOT reset by fx_rst at all - it keeps whatever wait state it was
    // in and resumes against the freshly-emptied, now-stale-data FIFO").
    // That is the reference's real, un-designed EXEC-while-busy corruption
    // being reproduced verbatim, not a gap.
    //------------------------------------------------------------------
    // ASSERT INSTANT (pinkswts round finding): fx_go is the reference's
    // own fx_rst source, verbatim.  The ordering worry - gov popping the
    // PREVIOUS list's 32..47-word stale over-fetch tail between the EXEC
    // pulse and the flush landing - is closed by the ASYNC delivery below
    // alone, with structural margin: blit_gov's request path (fxs_tog
    // toggle -> 2 gov_ce sync ticks -> WP_WORD_WAIT -> pop arm) needs
    // >= ~5 c102 cycles from the EXEC pulse, while fx_go (and with it the
    // atomic clear) rises at the first PCEN edge, <= 2 c102 - the same
    // shape of margin proof the reference itself rests on (its walker's
    // 2-core-cycle fx_req sync vs an at-the-write fx_rst).  A pre-poned
    // variant (`i_exec | exec_latch | fx_go`) was built and negative-
    // controlled 2026-09-01: behavior identical, stale-pop oracle (below,
    // section E) silent in both forms - influence-free, so the verbatim
    // form stays.  The oracle remains armed permanently: any future
    // change that erodes this margin trips it instead of misframing gov.
    wire fx_flush = fx_go;

    // Flush delivery (pinkswts fix, docs/pinkswts_gov_regression.md R6):
    // the reference's cv1k_word_fifo resets BOTH pointer domains ASYNC off
    // the SAME fx_rst wire - `always @(posedge clk_ckio or posedge fx_rst)`
    // and `always @(posedge clk_core or posedge fx_rst)`
    // (cv1k_blitter_top.sv :1421, :1578-1713) - so the ASSERT instant is
    // atomic across the two domains.  A previous version of this file
    // delivered the flush as a synchronous else-if branch instead (each
    // domain sampling the fx_flush LEVEL on its own clock); with
    // i_CLK/i_CLK_RD rationally related (2:3, coincident edges) the two
    // domains could apply the flush on skewed cycles relative to the
    // in-flight 2-FF gray-pointer synchronizers, leaving the twin tap's
    // pointer sets mutually inconsistent after an EXEC - observed as the
    // Pink Sweets frame-690 wedge: gov walking a stale word prefix,
    // retiring a 19k-word list on a fabricated terminator, fx_fifo_full
    // stuck high, STATUS stuck READY.  Fix: reproduce the reference's
    // scheme verbatim - one async-assert clear net per domain side, both
    // driven by the same fx_flush register, applied to every FIFO-shaped
    // pointer/flag in this file.  Assert is atomic (the fx_go flop's
    // rise); deassert happens on the CKIO grid a full CKIO period later,
    // an ordinary recovery path in both domains.  The memory ARRAYS are
    // exempt: their write ports live in reset-free blocks below (block-RAM
    // inference stays clean); a capture landing inside the flush window
    // writes slot 0 with its pointer held at 0, i.e. is dropped - exactly
    // the pre-fix semantics.
    wire fx_clr_n    = i_RST_n    & ~fx_flush;  // i_CLK-side FIFO state
    wire fx_clr_rd_n = i_RST_RD_n & ~fx_flush;  // i_CLK_RD-side FIFO state

    //------------------------------------------------------------------
    // B. Capture: direct, same i_CLK edge as i_D_oe - shared by every
    //    consumer below (skid queue, twin tap, staging FIFO).  cap_fire
    //    IS the pop request (o_MEM_DE, below), on the SAME edge i_D_oe
    //    asserts it - NOT deferred.
    //
    // FIXED (zero-capture bug, docs/blitter_gov_alignment_plan.md SS7
    // appendix, 2026-08-25 entries): the previous CAS_LAT-deep shift
    // register (meant to delay a PCEN-gridded "rd_issue" guess until the
    // real serve instant) had its shift direction backwards, so it always
    // collapsed to a 1-PCEN-cycle delay regardless of CAS_LAT - captures
    // ran one cycle ahead of the real data, corrupting every word by one
    // slot.  Two further attempts this round, both reverted, narrowed the
    // real fix down:
    //   1. Removing the delay line but keeping the CONSUME-and-POP split
    //      (a deferred, re-paced o_MEM_DE) is wrong at the protocol level,
    //      not just mistimed: i_D_oe (CV1k_sdram's o_G_RDATA_OE) is a
    //      LEVEL while its read-data FIFO (rdf, a real cv1s_fifo) holds
    //      backlog - "rdf_valid" stays 1 and i_D keeps showing the SAME
    //      unconsumed head until popped, per that FIFO's own header
    //      contract ("pushes and pops may coincide; a pop takes effect at
    //      the closing edge of its cycle").  Sampling i_D_oe/i_D without
    //      popping the SAME edge re-reads the identical word on every
    //      later edge it stays asserted, not a new one - confirmed by a
    //      real run: deferring o_MEM_DE tripped CV1k_sdram's own "DE pop
    //      with no serve slot" $fatal once the deferred pop finally landed
    //      after the controller's serve slot had already closed.  Capture
    //      and pop (o_MEM_DE) MUST be the same edge, always - that part of
    //      the original round-2a design was right.
    //   2. Same-edge capture+pop (i_D_oe && bus_own, no delay, no queue)
    //      was tried and IS lossless at the CV1k_sdram interface, but
    //      exposed a separate, real capacity bug one level down: the skid
    //      queue (section D) was only 8 longwords deep because it was
    //      sized for the DOCUMENTED "DE cadence... one per CKIO once
    //      flowing" (docs/blit_mem_port_guide.md) rate; CV1k_sdram can
    //      serve blit words FASTER than that in a burst (confirmed by
    //      direct trace - two, even three, DISTINCT i_D_oe ticks land
    //      inside a single CKIO period once a run is under way, contrary
    //      to that documented assumption), so the 8-deep buffer overflowed
    //      under sustained real-game bursts (`[blit_fetch] skid overflow`,
    //      +ibara FASTBOOT, ~189 ms in).  Fixed by widening the skid queue
    //      itself (section D) rather than throttling capture - the
    //      guard-rail standing for this whole file: the data plane runs
    //      at the controller's real, native speed and absorbs it with
    //      capacity, never by pacing capture down to a fixed assumption.
    //   3. Attribution gate: cap_fire needs an explicit "this i_D_oe tick
    //      is mine" qualifier, because i_D_oe (CV1k_sdram's o_G_RDATA_OE)
    //      is SHARED with ordinary CPU CS3 reads (ikacore_CV1k.sv:
    //      rd_mem's "CS3 read beats" comment) - the old rd_issue-gated
    //      pipe was self-qualifying (armed only during FX_DATA); a direct
    //      passthrough is not.  A count-based variant (open from act_now
    //      until 16 captured, independent of grant-release timing) was
    //      tried and reverted: it can stay armed PAST the instant
    //      CV1k_sdram's own arbiter hands the bus to the CPU, so a late
    //      straggler's o_MEM_DE pulse landed while a CPU write was
    //      already driving the shared bus - a real two-driver contention
    //      (ikacore_CV1k.sv:490 "[dbus] driver overlap", +blitanchor).
    //      bus_own (section C: high for exactly ACT..WAIT_RELEASE-
    //      release, the tenure CV1k_sdram's own service-order guarantee
    //      reserves for blit alone - header comment, "the BSC accepts
    //      nothing during a tenure") tracks that SAME arbiter boundary,
    //      so it cannot outlive the grant the way a pure word-count can -
    //      the right gate even though a stray late straggler beyond
    //      WAIT_RELEASE (not observed; the DATA plane's own 16-word
    //      accounting, section D onward, is unaffected either way since
    //      it simply frames whatever cap_fire delivers) would be dropped
    //      rather than risk contention.
    //------------------------------------------------------------------
    wire        cap_fire = i_D_oe && bus_own;
    wire [31:0] cap_data = i_D;

    assign o_MEM_WR = 1'b0;
    assign o_MEM_DE = cap_fire;

    // o_MEM_REQ: pulses the same CKIO cycle fx_breq first reads 1 (BREQ-
    // assert edge); o_MEM_ADDR/LEN latch fx_addr/16 at that same edge.
    reg fx_breq_d;
    always_ff @(posedge i_CLK or negedge i_RST_n)
        if (!i_RST_n) fx_breq_d <= 1'b0;
        else if (i_CKIO_PCEN) fx_breq_d <= fx_breq;
    wire req_pulse = fx_breq & !fx_breq_d;

    // o_MEM_REQ contract (docs/blit_mem_port_guide.md): "1 i_CLK pulse" - a
    // RAW i_CLK cycle, not a CKIO period.  req_pulse is itself only ever
    // true for the single i_CLK edge coincident with a real i_CKIO_PCEN
    // (AND-qualified with it), so an unconditional clear every edge + a
    // same-cycle set reproduces a true 1-i_CLK pulse - exactly legacy
    // blit_fetch.sv's own two-part structure for this same port.  Wrapping
    // the WHOLE update in `if (i_CKIO_PCEN)` (as an earlier version of this
    // file did) instead holds the asserted value for a full CKIO period (2
    // i_CLK edges), which CV1k_sdram - sampling i_BF_REQ on every raw
    // i_CLK edge, per the port's own single-domain contract - reads as TWO
    // back-to-back REQs against its own just-latched bq_v, tripping
    // "[CV1k_sdram] blit REQ while one pending" on the very first real
    // EXEC of any run whose CKIO/i_CLK phase lands unfavorably.  o_MEM_DE
    // is no longer part of this block (section B: it is now the
    // continuous assign `o_MEM_DE = cap_fire`, on i_D_oe's own raw edge,
    // not the PCEN grid).
    always_ff @(posedge i_CLK or negedge i_RST_n)
        if (!i_RST_n) begin
            o_MEM_REQ  <= 1'b0;
            o_MEM_ADDR <= 29'd0;
            o_MEM_LEN  <= 5'd0;
        end else begin
            o_MEM_REQ <= 1'b0;            // default: one-i_CLK-cycle pulses
            if (i_CKIO_PCEN) begin
                o_MEM_REQ <= req_pulse;
                if (req_pulse) begin
                    o_MEM_ADDR <= fx_addr;
                    o_MEM_LEN  <= 5'd16;
                end
            end
        end

    //------------------------------------------------------------------
    // C. Vendor-arm SDRAM pin generation (secondary - see header).
    //------------------------------------------------------------------
    reg bus_own;
    wire act_now  = (fx_ph == FX_OPEN) && fx_back;
    wire read_now = (fx_ph == FX_DATA);
    wire pall_now = (fx_ph == FX_POST_DATA);

    always_ff @(posedge i_CLK or negedge i_RST_n)
        if (!i_RST_n) begin
            bus_own <= 1'b0;
            o_CS_n  <= 1'b1; o_RAS_n <= 1'b1; o_CAS_n <= 1'b1; o_WE <= 1'b1;
            o_DQM   <= 4'hF; o_A     <= 26'd0;
        end else if (i_CKIO_PCEN) begin
            if (act_now) bus_own <= 1'b1;
            else if (fx_ph == FX_WAIT_RELEASE && !fx_back) bus_own <= 1'b0;

            o_CS_n  <= 1'b1; o_RAS_n <= 1'b1; o_CAS_n <= 1'b1; o_WE <= 1'b1; // NOP default
            o_DQM   <= (bus_own || act_now) ? 4'h0 : 4'hF;

            if (act_now) begin                    // ACTIVATE: bank+row
                o_CS_n <= 1'b0; o_RAS_n <= 1'b0; o_CAS_n <= 1'b1; o_WE <= 1'b1;
                o_A    <= 26'd0;
                o_A[14:13] <= fx_addr[22:21];
                o_A[12:2]  <= fx_addr[20:10];
            end else if (read_now) begin          // READ: column (BL=1)
                o_CS_n <= 1'b0; o_RAS_n <= 1'b1; o_CAS_n <= 1'b0; o_WE <= 1'b1;
                o_A    <= 26'd0;
                o_A[14:13] <= fx_addr[22:21];
                o_A[11:2]  <= fx_addr[11:2];
            end else if (pall_now) begin          // PRECHARGE-ALL
                o_CS_n <= 1'b0; o_RAS_n <= 1'b0; o_CAS_n <= 1'b1; o_WE <= 1'b0;
                o_A[12] <= 1'b1; o_A[11] <= 1'b1;
            end
        end

    //------------------------------------------------------------------
    // D. Op-framing walker (i_CLK domain) - DATA PLANE parser, REUSED from
    //    the pre-round-2a file (see header item 1) with ONE dimension
    //    change: skid widened 8 -> 32 longwords (round-2b fix, section B)
    //    - sized for the documented one-per-CKIO drain rate, it measurably
    //      overflowed (`[blit_fetch] skid overflow`) once capture stopped
    //      assuming that rate and started absorbing CV1k_sdram's real,
    //      occasionally-faster burst service.  The walker logic itself
    //      (pointer/level arithmetic, halfword framing) is unchanged, only
    //      widened to match; cap_fire/cap_data's feed also changed
    //      (section B above).
    //------------------------------------------------------------------
    // 32 x 32 MLAB, asynchronous read at skid_rp.  Same-address read-during-
    // write cannot occur while the read is consumed: wp == rp only at
    // level 0 (skid_avail = 0, nothing pops) or level 32 (overflow, fatal).
    (* ramstyle = "MLAB, no_rw_check" *) reg [31:0] skid [0:31];
    reg  [4:0]  skid_wp, skid_rp;
    reg  [5:0]  skid_lvl;
    reg         skid_half;

    wire        skid_pop_word;

    // skid array write port: reset-free block (RAM-inference-clean; flush-
    // window drop semantics per the fx_clr_n comment above)
    always_ff @(posedge i_CLK)
        if (cap_fire) skid[skid_wp] <= cap_data;

    // fx_clr_n = master reset + the EXEC-triggered flush (async-assert,
    // see the fx_clr_n block above) - the skid queue is pre-FIFO staging
    // for the data plane, logically part of "the FIFO" the reference
    // resets on every EXEC.
    always_ff @(posedge i_CLK or negedge fx_clr_n) begin
        if (!fx_clr_n) begin
            skid_wp  <= 5'd0;
            skid_lvl <= 6'd0;
        end
        else begin
            if (cap_fire) begin
                skid_wp       <= skid_wp + 5'd1;
                skid_lvl      <= skid_lvl + 6'd1
                                 - ((skid_pop_word && skid_half) ? 6'd1 : 6'd0);
`ifndef SYNTHESIS
                if (skid_lvl >= 6'd32) $fatal(1, "[blit_fetch] skid overflow");
`endif
            end
            else if (skid_pop_word && skid_half)
                skid_lvl <= skid_lvl - 6'd1;
        end
    end

    wire [31:0] skid_lw    = skid[skid_rp];
    wire        skid_avail = (skid_lvl != 6'd0);
    wire [15:0] skid_word  = skid_half ? skid_lw[15:0] : skid_lw[31:16];

    typedef enum logic [1:0] { W_HDR, W_BODY, W_END, W_FAULT } wstate_e;
    wstate_e    wst;
    reg  [25:0] w_need;
    reg  [3:0]  w_idx;
    reg         w_upl;
    reg  [13:0] w_dimx1;
    reg  [12:0] w_dimy1;
    reg         w_dx1_is1, w_dy1_is1;
    reg         w_dx1_is2, w_dy1_is2;
    reg         w_pxpend;
    reg         w_is1;
    reg         w_z8;

    wire end_seen   = (wst == W_END);
    wire walk_fault = (wst == W_FAULT);

    assign o_dbg_skidw  = cap_fire;
    assign o_dbg_wfault = walk_fault;

    localparam int unsigned FAW = $clog2(FIFO_WORDS);
    // dp_afull threshold (see the fx_stall comment, section A): reserve =
    // one in-flight 16-longword tenure (32 halfwords) + a full 32-longword
    // skid (64 halfwords) + slack.  Once dp_afull pauses the fetch at a
    // tenure boundary, at most reserve-worth of halfwords are still bound
    // for the FIFO, so f_free_q can no longer drop and the skid drains -
    // the skid-overflow $fatal becomes unreachable instead of load-borne.
    localparam [15:0] DP_AFULL_TH = FIFO_WORDS[15:0] - 16'd128;
    reg  [15:0] fmem [0:FIFO_WORDS-1];
    reg  [15:0] f_wp, f_rp;
    reg  [15:0] f_wg, f_rg;
    reg  [15:0] rg_s1, rg_s2;
    reg  [15:0] wg_s1, wg_s2;
    reg         f_nz_q;
    reg         f_free_q;

    function automatic [15:0] gray2bin(input [15:0] g);
        integer i;
        begin
            gray2bin[15] = g[15];
            for (i = 14; i >= 0; i = i - 1)
                gray2bin[i] = gray2bin[i+1] ^ g[i];
        end
    endfunction

    assign o_fifo_valid = f_nz_q;
    assign o_fifo_word  = fmem[f_rp[FAW-1:0]];

    assign skid_pop_word = skid_avail && f_free_q && (wst != W_FAULT);
    wire fifo_push      = skid_pop_word && (wst != W_END);

    wire [15:0] f_wp_nx   = f_wp + (fifo_push ? 16'd1 : 16'd0);
    wire [15:0] w_used_nx = f_wp_nx - gray2bin(rg_s2);

    wire        rd_pop  = i_fifo_pop && f_nz_q;
    wire [15:0] f_rp_nx = f_rp + (rd_pop ? 16'd1 : 16'd0);

    // fx_clr_rd_n = master reset + EXEC flush, VRAM-domain read side -
    // the reference's own both-domain async reset of cv1k_word_fifo,
    // delivered async for domain-atomicity (fx_clr comment above).
    always_ff @(posedge i_CLK_RD or negedge fx_clr_rd_n) begin
        if (!fx_clr_rd_n) begin
            f_rp   <= 16'd0;
            f_rg   <= 16'd0;
            wg_s1  <= 16'd0;
            wg_s2  <= 16'd0;
            f_nz_q <= 1'b0;
        end
        else begin
            f_rp   <= f_rp_nx;
            f_rg   <= f_rp_nx ^ (f_rp_nx >> 1);
            wg_s1  <= f_wg;
            wg_s2  <= wg_s1;
            f_nz_q <= (gray2bin(wg_s2) != f_rp_nx);
        end
    end

    wire [26:0] w_pxm  = w_dimx1 * w_dimy1;
    wire [26:0] w_pxm1 = w_pxm - 27'd1;

    // data-plane FIFO array write port: reset-free block (RAM-inference-
    // clean; fifo_push is dead during a flush since skid_lvl clears to 0)
    always_ff @(posedge i_CLK)
        if (fifo_push) fmem[f_wp[FAW-1:0]] <= skid_word;

    // fx_clr_n = master reset + the EXEC-triggered flush (async-assert,
    // every EXEC, matching fx_go - no busy gate, no "new list only"
    // restriction; see the fx_clr_n block above).  Resets the walker's
    // framing state AND the data-plane FIFO's write-side pointers/
    // occupancy flag - together these are the MiSTer-side split of what
    // the reference's cv1k_word_fifo instance owns, all reset by the same
    // fx_rst pulse in the reference.  The w_* framing temps are dead until
    // W_HDR rewrites them, so clearing them alongside is harmless.
    always_ff @(posedge i_CLK or negedge fx_clr_n) begin
        if (!fx_clr_n) begin
            wst       <= W_HDR;
            w_need    <= 26'd0;
            w_idx     <= 4'd0;
            w_upl     <= 1'b0;
            w_dimx1   <= 14'd0;
            w_dimy1   <= 13'd0;
            w_dx1_is1 <= 1'b0;
            w_dy1_is1 <= 1'b0;
            w_dx1_is2 <= 1'b0;
            w_dy1_is2 <= 1'b0;
            w_pxpend  <= 1'b0;
            w_is1     <= 1'b0;
            w_z8      <= 1'b0;
            skid_half <= 1'b0;
            skid_rp   <= 5'd0;
            f_wp      <= 16'd0;
            f_wg      <= 16'd0;
            rg_s1     <= 16'd0;
            rg_s2     <= 16'd0;
            f_free_q  <= 1'b1;
            dp_afull  <= 1'b0;
        end
        else begin
            if (skid_pop_word) begin
                skid_half <= ~skid_half;
                if (skid_half) skid_rp <= skid_rp + 5'd1;

                case (wst)
                    W_HDR: begin
                        w_idx <= 4'd1;
                        case (skid_word[15:12])
                            4'h0, 4'hF: wst <= W_END;
                            4'hC: begin w_need <= 26'd1;  w_is1 <= 1'b1; w_z8 <= 1'b1; w_upl <= 1'b0; wst <= W_BODY; end
                            4'h1: begin w_need <= 26'd9;  w_is1 <= 1'b0; w_z8 <= 1'b1; w_upl <= 1'b0; wst <= W_BODY; end
                            4'h2: begin w_need <= 26'd7;  w_is1 <= 1'b0; w_z8 <= 1'b1; w_upl <= 1'b1; wst <= W_BODY; end
                            default: begin
                                wst <= W_FAULT;
`ifndef SYNTHESIS
                                $display("[blit_fetch] WALK FAULT: op %04x", skid_word);
`endif
                            end
                        endcase
                    end
                    W_BODY: begin
                        w_idx  <= (w_idx == 4'hF) ? 4'hF : w_idx + 4'd1;
                        w_need <= w_need - 26'd1;
                        w_z8   <= w_z8 || (w_need == 26'd256);
                        w_is1  <= w_z8 && (w_need[7:0] == 8'd2);
                        if (w_upl && w_idx == 4'd6) begin
                            w_dimx1   <= {1'b0, skid_word[12:0]} + 14'd1;
                            w_dx1_is1 <= (skid_word[12:0] == 13'd0);
                            w_dx1_is2 <= (skid_word[12:0] == 13'd1);
                        end
                        if (w_pxpend) begin
                            w_pxpend <= 1'b0;
                            w_need   <= w_pxm1[25:0];
                            w_z8     <= (w_pxm1[25:8] == 18'd0);
                            w_is1    <= (w_dx1_is2 && w_dy1_is1)
                                     || (w_dx1_is1 && w_dy1_is2);
                            if (w_dx1_is1 && w_dy1_is1)
                                wst <= W_HDR;
                        end
                        else if (w_upl && w_idx == 4'd7) begin
                            w_dimy1   <= {1'b0, skid_word[11:0]} + 13'd1;
                            w_dy1_is1 <= (skid_word[11:0] == 12'd0);
                            w_dy1_is2 <= (skid_word[11:0] == 12'd1);
                            w_pxpend  <= 1'b1;
                        end
                        else if (w_is1)
                            wst <= W_HDR;
                    end
                    W_END, W_FAULT: ;
                    default: ;
                endcase
            end

            f_wp  <= f_wp_nx;
            f_wg  <= f_wp_nx ^ (f_wp_nx >> 1);
            rg_s1 <= f_rg;
            rg_s2 <= rg_s1;
            f_free_q    <= (w_used_nx != FIFO_WORDS[15:0]);
            dp_afull    <= (w_used_nx >= DP_AFULL_TH);
        end
    end

    always_ff @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) begin
            o_dbg_hcap <= 32'd0; o_dbg_ccap <= 16'd0;
            o_dbg_hwlk <= 32'd0; o_dbg_cwlk <= 16'd0;
        end
        else if (i_exec && !o_busy) begin
            o_dbg_hcap <= 32'd0; o_dbg_ccap <= 16'd0;
            o_dbg_hwlk <= 32'd0; o_dbg_cwlk <= 16'd0;
        end
        else begin
            if (cap_fire) begin
                o_dbg_hcap <= {o_dbg_hcap[30:0], o_dbg_hcap[31]} ^ cap_data;
                o_dbg_ccap <= o_dbg_ccap + 16'd1;
            end
            if (fifo_push) begin
                o_dbg_hwlk <= {o_dbg_hwlk[30:0], o_dbg_hwlk[31]}
                              ^ {16'd0, skid_word};
                o_dbg_cwlk <= o_dbg_cwlk + 16'd1;
            end
        end
    end

`ifndef SYNTHESIS
    always @(posedge i_CLK)
        if (i_RST_n && wst == W_BODY && w_is1 != (w_need == 26'd1))
            $fatal(2, "[blit_fetch] r4 w_is1 diverged (is1=%b need=%0d) t=%0t",
                   w_is1, w_need, $time);
    always @(posedge i_CLK)
        if (i_RST_n && wst == W_BODY && w_z8 != (w_need[25:8] == 18'd0))
            $fatal(2, "[blit_fetch] r7 w_z8 diverged (z8=%b need=%0d) t=%0t",
                   w_z8, w_need, $time);
`endif

    //------------------------------------------------------------------
    // E. Twin tap: 64-deep, native-32-bit dual-clock FWFT FIFO.  i_CLK-
    //    domain write side, VRAM read side popped by i_twin_pop.  A clean,
    //    standard binary+gray-pointer FWFT dual-clock FIFO - this is a NEW
    //    structure (not a netlist replica), so it is written for
    //    correctness/clarity rather than mirroring the reference's
    //    specific gray-counter recipe cell-for-cell.
    //
    // PUSH/REVEAL INSTANT (round-2c fix, docs/blitter_gov_alignment_plan.md
    // SS7 appendix 2026-08-25 "twin anchor pending" entry): this FIFO's
    // WRITE (reveal) pointer does NOT advance on cap_fire.  It advances on
    // the reference's own op-queue push law - fx_serve delayed 2 CKIO
    // cycles (cv1k_blitter_top.sv oq_srv_d<=fx_serve; oq_srv<=oq_srv_d;
    // oq_push=!oq_full&oq_srv; :1642/1679-1680) - reproduced below as
    // fx_srv/fx_srv_d1/fx_srv_d2/tw_push, clocked on the SAME CKIO grid as
    // fx_ph (i_CLK @ i_CKIO_PCEN).  This restores blit_gov's
    // ROUND-1-proven one-word/CKIO arrival cadence regardless of how fast
    // CV1k_sdram actually served the underlying bytes - the prior version
    // of this file shared cap_fire directly with this FIFO's push (see
    // section B's header for why that was tried first: this exact
    // fx_serve+2-CKIO law was tried and reverted BEFORE the zero-capture
    // bug was found, wrongly blamed for it); now that capture itself is
    // proven lossless (section B), the reference's push law is the
    // correct, minimal remaining fix, applied ONLY to this consumer.
    //
    // The DATA a push instant writes still comes from the lossless
    // cap_fire capture (section B) - CV1k_sdram can serve a chunk's 16
    // words faster than the 16-CKIO-cycle push window drains them
    // (section B's burst finding), so capture must be free to run ahead of
    // reveal.  This FIFO is therefore addressed by TWO pointers over the
    // SAME tw_mem array: tw_cap_wp (physical fill, advances on every
    // cap_fire, exactly as the old single-pointer design did) and
    // tw_wp_bin (reveal, advances on tw_push only).  Both count the
    // identical 1:1 event sequence - every captured word is revealed
    // exactly once, in order - so tw_wp_bin's value at any tw_push instant
    // always addresses a tw_mem slot tw_cap_wp already wrote earlier;
    // correctness depends only on the two pointers' shared count/order,
    // not their time alignment, and capture leading reveal is exactly the
    // faster-than-real-hardware property section B measured.  Per-chunk
    // backlog (tw_cap_wp minus tw_wp_bin) is bounded by 16 words (one
    // FX_DATA chunk) and always drains before the next chunk's capture
    // starts (FX_POST_DATA/COMMAND_GAP/WAIT_RELEASE/CLOSE/BOUNDARY/OPEN
    // cost several more CKIO cycles than the push window's 2-cycle
    // overhang past FX_DATA), well inside TW_DEPTH=64 - no depth change
    // needed.  fx_fifo_full (below) is computed off tw_wp_bin (the REVEAL
    // count), matching the reference's own
    // oq_wcmp<=oq_wcnt-oq_rp_bin exactly (oq_wcnt increments on oq_push,
    // not on the served-word tick) - "the twin's own word-walker
    // consumption instants" gate the bus, never raw DRAM speed.  The
    // reference's own near-full push guard (oq_full, oq_wcmp>=61) is not
    // separately modeled here, same as before this round: this file's
    // existing fx_fifo_full/fx_hold pairing (>=32) already bounds
    // worst-case occupancy (<=48, see above) well under TW_DEPTH, so
    // tw_push is gated on fx_srv_d2 alone, matching the reference's timing
    // law without inventing a second threshold this file never had.
    //
    // FRESHNESS ORACLE (sim-only): a tw_push instant with no captured-but-
    // unrevealed word waiting (tw_cap_wp == tw_wp_bin) would mean capture
    // fell behind the reference's push law - the one failure mode this
    // design assumes cannot happen (capture always leads).  $fatal's if it
    // ever does, rather than silently pushing stale/duplicate data.
    //------------------------------------------------------------------
    localparam int unsigned TW_DEPTH = 64;
    localparam int unsigned TW_AW    = 6;   // $clog2(64)

    reg  [31:0] tw_mem [0:TW_DEPTH-1];
    reg  [TW_AW:0] tw_cap_wp;                    // physical fill pointer
    reg  [TW_AW:0] tw_wp_bin, tw_rp_bin;         // TW_AW+1 bits: wrap-aware
    reg  [TW_AW:0] tw_wp_gray, tw_rp_gray;
    reg  [TW_AW:0] tw_wg_s1, tw_wg_s2;           // write gray -> read domain
    reg  [TW_AW:0] tw_rg_s1, tw_rg_s2;           // read gray  -> write domain
    reg  [31:0] tw_rdata;                        // registered read-data latch
                                                  // (see the tw_rd_pop always
                                                  // block below for why this
                                                  // exists)

    // fx_srv: reference's fx_serve register (cv1k_blitter_top.sv :1497/
    // 1570-1572) - high throughout FX_DATA, registered on the SAME CKIO
    // grid edge as fx_ph (case keyed off the same pre-edge fx_ph value the
    // "CKIO discipline" always block above reads - separate always blocks
    // triggered by the same posedge i_CLK see the same pre-edge register
    // values, so this reproduces the reference's single-always-block
    // timing exactly).  NOT reset by fx_flush - matches the reference,
    // where fx_serve lives in the top-level fetch FSM and is reset only by
    // the master reset, never by fx_rst/EXEC (only its downstream 2-deep
    // delay is fx_rst-reset there, reproduced as fx_srv_d1/fx_srv_d2
    // below).
    reg fx_srv;
    always_ff @(posedge i_CLK or negedge i_RST_n)
        if (!i_RST_n) fx_srv <= 1'b0;
        else if (i_CKIO_PCEN) begin
            case (fx_ph)
                FX_DATA: fx_srv <= 1'b1;
                FX_IDLE, FX_POST_DATA, FX_COMMAND_GAP, FX_WAIT_RELEASE:
                    fx_srv <= 1'b0;
                default: ;
            endcase
        end

    // oq_srv_d/oq_srv equivalent: 2-CKIO delay of fx_srv, giving the
    // twin-tap push instant "fx_serve + 2 CKIO" (cv1k_blitter_top.sv
    // :1679-1680).  Reset by fx_clr_n (master reset + the EXEC flush),
    // matching the reference's cv1k_word_fifo submodule reset (posedge
    // clk_ckio or posedge fx_rst) - the per-EXEC flush must drop any
    // in-flight serve window exactly like the reference's oq_srv/oq_srv_d.
    reg fx_srv_d1, fx_srv_d2;
    always_ff @(posedge i_CLK or negedge fx_clr_n)
        if (!fx_clr_n) begin
            fx_srv_d1 <= 1'b0; fx_srv_d2 <= 1'b0;
        end else if (i_CKIO_PCEN) begin
            fx_srv_d1 <= fx_srv;
            fx_srv_d2 <= fx_srv_d1;
        end

    // twin-tap push/reveal beat: reference's oq_push = !oq_full & oq_srv
    // (cv1k_blitter_top.sv :1642) - one reveal per CKIO cycle across the
    // 16-cycle window, 2 CKIO cycles after fx_serve (see header above for
    // the omitted oq_full near-full guard).
    wire tw_push = fx_srv_d2;

    wire [TW_AW:0] tw_cap_wp_nx  = tw_cap_wp + {{TW_AW{1'b0}}, cap_fire};
    wire [TW_AW:0] tw_wp_bin_nx  = tw_wp_bin + {{TW_AW{1'b0}}, tw_push};
    wire [TW_AW:0] tw_wp_gray_nx = (tw_wp_bin_nx >> 1) ^ tw_wp_bin_nx;

    // i_twin_pop (blit_gov.o_OQ_POP) is a COMBINATIONAL function of
    // gov_ce-gated state: it is asserted for one gov_ce-active tick's
    // worth of *logical* time, but since gov_ce only toggles every other
    // i_CLK_VRAM edge, the underlying registers (and therefore this wire)
    // hold their value across the FOLLOWING idle tick too.  This FIFO's
    // read side runs on every raw i_CLK_RD edge (correctly - it is a real
    // VRAM-domain consumer with no gov_ce concept of its own), so a naive
    // level read would advance the read pointer TWICE per logical pop
    // (once on the active tick, once again on the idle tick where the
    // level is merely still-held) - edge-detect it instead, exactly once
    // per assertion window.
    reg tw_pop_d;
    always_ff @(posedge i_CLK_RD or negedge i_RST_RD_n)
        if (!i_RST_RD_n) tw_pop_d <= 1'b0;
        else             tw_pop_d <= i_twin_pop;
    wire tw_rd_pop = i_twin_pop && !tw_pop_d && o_twin_ne;
    wire [TW_AW:0] tw_rp_bin_nx = tw_rp_bin + {{TW_AW{1'b0}}, tw_rd_pop};
    wire [TW_AW:0] tw_rp_gray_nx = (tw_rp_bin_nx >> 1) ^ tw_rp_bin_nx;

    function automatic [TW_AW:0] tw_gray2bin(input [TW_AW:0] g);
        integer i;
        begin
            tw_gray2bin[TW_AW] = g[TW_AW];
            for (i = TW_AW-1; i >= 0; i = i - 1)
                tw_gray2bin[i] = tw_gray2bin[i+1] ^ g[i];
        end
    endfunction

    // occupancy on the WRITE (CKIO) side, against the SYNCED read pointer -
    // this is fx_fifo_full's source (design doc SS C.1 architecture note)
    wire [TW_AW:0] tw_rp_bin_synced = tw_gray2bin(tw_rg_s2);
    wire [TW_AW:0] tw_occ_w = tw_wp_bin - tw_rp_bin_synced;
    assign fx_fifo_full = tw_occ_w[5];   // >= 32 words, matching i_OQ_WCMP[5]

    // Physical capture (tw_cap_wp) runs on every raw i_CLK edge (round-2b
    // fix, section B) - NOT gated to i_CKIO_PCEN, since cap_fire
    // (=i_D_oe && bus_own) can land on either phase and, in a burst, on
    // consecutive edges.  It fills tw_mem AHEAD of the reveal pointer
    // (header above).  The reveal pointer (tw_wp_bin/tw_wp_gray) only
    // advances on tw_push, which IS PCEN-gated - the CKIO grid the
    // reference's oq_push law lives on.
    // tw_mem write port: reset-free block (RAM-inference-clean; flush-
    // window drop semantics per the fx_clr_n comment above)
    always_ff @(posedge i_CLK)
        if (cap_fire) tw_mem[tw_cap_wp[TW_AW-1:0]] <= cap_data;

    // fx_clr_n = master reset + EXEC flush, write side (async-assert,
    // see the fx_clr_n block above) - the reference's own both-domain
    // async reset of cv1k_word_fifo.
    always_ff @(posedge i_CLK or negedge fx_clr_n) begin
        if (!fx_clr_n) begin
            tw_cap_wp <= '0;
            tw_wp_bin <= '0; tw_wp_gray <= '0;
            tw_rg_s1  <= '0; tw_rg_s2  <= '0;
        end else begin
            tw_cap_wp <= tw_cap_wp_nx;

            if (i_CKIO_PCEN) begin
`ifndef SYNTHESIS
                // Freshness oracle (header above): a push/reveal beat must
                // always find a captured-but-unrevealed word waiting -
                // capture is proven (section B) to always lead the
                // protocol beat.  tw_cap_wp==tw_wp_bin means no backlog.
                if (tw_push && (tw_cap_wp == tw_wp_bin))
                    $fatal(1, "[blit_fetch] twin-tap push beat with no fresh word (cap_wp=%0d wp=%0d) t=%0t",
                           tw_cap_wp, tw_wp_bin, $time);
`endif
                tw_wp_bin  <= tw_wp_bin_nx;
                tw_wp_gray <= tw_wp_gray_nx;
            end
            tw_rg_s1   <= tw_rp_gray;
            tw_rg_s2   <= tw_rg_s1;
        end
    end

    // o_twin_word read timing (round-2d fix, docs/blitter_gov_alignment_
    // plan.md SS7 appendix, 2026-08-25 "diag-1k upload corruption" entry):
    // the reference's op-queue RAM (cv1k_blitter_top.sv :1610-1619
    // u_payload_ram, a cv1k_inferred_ram with the default OUTPUT_REGISTER=0
    // - see :3277-3307) is a SYNCHRONOUS-READ memory: o_RDATA is a
    // registered output that latches mem[i_RADDR] only when i_REN(=oq_pop)
    // fires, using i_RADDR's PRE-increment value, and HOLDS that word until
    // the next pop.  blit_gov's wd_phase walker (verbatim from the
    // reference) is built against that contract: it pops during a *_WAIT
    // state, then spends one settle tick (*_POP) before actually reading
    // i_OPWORD (WP_OPCODE / WP_PARAM_LOAD), by which time the real RAM's
    // one-cycle latency has caught up with the freshly-popped word.  This
    // FIFO's read port was a plain combinational array read
    // (tw_mem[tw_rp_bin]), which reflects the ALREADY-ADVANCED pointer
    // immediately - one word too far ahead by the time WP_OPCODE looks -
    // so blit_gov decoded whatever word trails the true op header instead
    // of the header itself.  On diag_1k's very first EXEC (an 8x8 upload
    // whose payload is mostly zero/near-zero antialiased pixels), that
    // stray decode eventually lands on a payload longword whose upper
    // halfword is 0xFFFF, whose top nibble (0xF) reads as the END/EXIT
    // opcode: blit_gov declares the list done after ~14 words instead of
    // ~13,877, o_READY asserts early, the CPU's blit_ready_wait() (which
    // does correctly poll STATUS bit4 before every EXEC) is fooled into
    // firing EXEC #2 while EXEC #1's list is still mid-fetch, and the
    // reference-accurate EXEC-triggered flush (fx_flush, above) discards
    // the remainder of EXEC #1 - losing the list's second upload entirely
    // and corrupting the tail of the first - poisoning the two source
    // sprites every one of the list's later DRAW ops samples from.  Fix:
    // give this FIFO's read port the same one-cycle registered-output
    // latency as the reference's real RAM, latching on tw_rd_pop with the
    // PRE-increment address (mirrors :3303-3305's g_unregistered_output
    // exactly).  blit_gov.sv itself is untouched.
    // fx_clr_rd_n = master reset + EXEC flush, VRAM-domain read side
    // (async-assert, see the fx_clr_n block above).
    always_ff @(posedge i_CLK_RD or negedge fx_clr_rd_n) begin
        if (!fx_clr_rd_n) begin
            tw_rp_bin <= '0; tw_rp_gray <= '0;
            tw_wg_s1  <= '0; tw_wg_s2  <= '0;
            tw_rdata  <= '0;
        end else begin
            if (tw_rd_pop) tw_rdata <= tw_mem[tw_rp_bin[TW_AW-1:0]];
            tw_rp_bin  <= tw_rp_bin_nx;
            tw_rp_gray <= tw_rp_gray_nx;
            tw_wg_s1   <= tw_wp_gray;
            tw_wg_s2   <= tw_wg_s1;
        end
    end

    wire [TW_AW:0] tw_wp_bin_synced = tw_gray2bin(tw_wg_s2);
    assign o_twin_ne   = (tw_wp_bin_synced != tw_rp_bin);
    assign o_twin_word = tw_rdata;

`ifndef SYNTHESIS
    // Stale-tail pop oracle (pinkswts flush fix, negative-control
    // instrument): a twin-tap pop while the EXEC flush window is in
    // flight (i_exec .. fx_go's fall) would hand blit_gov a PRE-flush
    // word - the previous list's over-fetch tail - and misframe the
    // whole walk.  With the pre-poned async assert this is impossible
    // by construction (the clear holds both pointer sets at 0 for the
    // entire window, so o_twin_ne=0 and tw_rd_pop cannot arm); a pop
    // seen here means the flush lost the race again.  The window is
    // sampled through one i_CLK_RD flop so the benign pop coincident
    // with the EXEC instant itself (the reference's own one-cycle
    // ambiguity) is not flagged.
    reg tw_exw_q;
    always @(posedge i_CLK_RD)
        tw_exw_q <= i_exec | exec_latch | fx_go;
    always @(posedge i_CLK_RD)
        if (i_RST_RD_n && tw_rd_pop && tw_exw_q)
            $fatal(1, "[blit_fetch] twin-tap pop inside the EXEC flush window (stale-tail word, rp=%0d) t=%0t",
                   tw_rp_bin, $time);
`endif

    //------------------------------------------------------------------
    // F. Staging readback FIFO: 64-deep, single-clock (CKIO), FWFT.
    //    reg 0x20 / STATUS bits 2-3 (design doc SS E.4).  Mirrors the SAME
    //    cap_fire/cap_data events as the twin tap (every fetched longword,
    //    END included - matches the reference's rb_push=!rb_full&oq_srv,
    //    the SAME oq_srv event that feeds the main FIFO's push).
    //------------------------------------------------------------------
    localparam int unsigned SG_DEPTH = 64;
    localparam int unsigned SG_AW    = 6;

    reg  [31:0] sg_mem [0:SG_DEPTH-1];
    reg  [SG_AW:0] sg_wp, sg_rp;

    wire        sg_pop = i_stg_pop && o_stg_ne;
    wire [SG_AW:0] sg_occ = sg_wp - sg_rp;
    assign o_stg_ne   = (sg_wp != sg_rp);
    assign o_stg_full = (sg_occ >= 7'd61);  // reference threshold (rb_full,
                                            // cv1k_blitter_top.sv :1676)
    assign o_stg_data = sg_mem[sg_rp[SG_AW-1:0]];

    // sg_mem write port: reset-free block (RAM-inference-clean)
    always_ff @(posedge i_CLK)
        if (cap_fire && (sg_occ != SG_DEPTH[SG_AW:0]))
            sg_mem[sg_wp[SG_AW-1:0]] <= cap_data;

    // fx_clr_n = master reset + EXEC flush - single-clock FIFO, matches
    // the reference's cv1k_word_fifo_1clk reset (same fx_rst wire).
    always_ff @(posedge i_CLK or negedge fx_clr_n) begin
        if (!fx_clr_n) begin
            sg_wp <= '0; sg_rp <= '0;
        end else begin
            if (cap_fire && (sg_occ != SG_DEPTH[SG_AW:0])) sg_wp <= sg_wp + 1'b1;
            if (sg_pop) sg_rp <= sg_rp + 1'b1;
        end
    end

endmodule
`default_nettype none
