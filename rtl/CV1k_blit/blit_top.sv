`default_nettype none
//============================================================================
// blit_top.sv - CV1000 blitter core top                        [H7 / I-4.3]
//
// Integration wrapper for the FROZEN H0-H6 blitter core: blit_regs (CS6
// register file) + blit_fetch (BREQ/BACK op-list bus master) + blit_gov
// (cycle-stepped reference-twin governor) + blit_draw (native-speed
// draw engine) + blit_video (sync gen / line fetch / scanout) + the
// IRQ1/IRQ2 pulse shapers.  Pure code motion from ikacore_CV1k.sv -
// no logic, state or timing change; the H6 conformance run and the
// FASTBOOT board regression are the accept for this file.
//
// Platform-agnostic by construction: everything below this boundary is the
// same RTL on the Verilator board sim and on the MiSTer core.  The memory
// side is exported as the H3 beat channels (read-stall i_rd_vld protocol,
// per-pixel-lane masked writes, no RMW) - since H7b.2 the board top wires
// them to blit_batch (K=8-objline trains) in front of the swappable
// CV1k_ddr3_harness; the H6 unit rigs keep the fixed-latency
// blit_vram_beh (i_rd_vld tied 1, PREFETCH=0).  blit_fetch stays on the
// SH-3 shared bus (authentic BREQ/BACK) and never touches the DDR3 stack.
//
// Steal arbitration (H5 semantics, unchanged): while the line fetcher owns
// the memory (o_steal), the draw engine's write channel backpressures on
// its i_wr_rdy port and o_wr_req is gated off - scanout owns the memory.
// Engine reads keep flowing (pipe prefetch); command-level read
// arbitration is the DDR3 harness's job behind these same channels.
//
// c102 merge (2026-07-26): two-domain wrapper.  i_CLK is the c102/CKIO
// domain (regs, fetch, gov, video timing, IRQ shapers - every CKIO-grid
// instant unchanged, the CPU-facing timeline is single-domain with the
// SH-3); i_CLK_VRAM is the 153.6 MHz VRAM domain (draw engine + video fill
// + the board-level batch/harness stack).  Crossings: the dual-clock
// attribute FIFO inside blit_fetch, the dual-clock line store inside
// blit_video, and the exec/busy syncs in the CDC block below (the steal
// window is generated VRAM-side since P6 and needs no sync at all).
//============================================================================
module blit_top #(
    // H7b.2: PREFETCH=1 selects blit_video's 1-hline train prefetch (the
    // o_lf_* face below, served by CV1k_ddr3_harness) instead of the
    // beat-wise o_vrd channel - the tb_h7-proven target configuration.
    // Default 0 keeps the H6 fixed-latency rigs bit-identical.
    parameter bit PREFETCH = 1'b0
)(
    input  wire [3:0]  i_DSW_S2,       // DIP S2 (H7b: runtime input from the
                                       // MiSTer OSD; was a parameter)
    // H9b OSD picture-position trim, straight through to blit_video's sync
    // face (presentation only - nothing else in the blitter sees it)
    input  wire [4:0]  i_HS_OFS,
    input  wire [4:0]  i_VS_OFS,
    // R9 screen flip (OSD "Rotation,180"), straight through to blit_video's
    // scanout re-index (presentation only, same contract as the trims)
    input  wire        i_FLIP,
    input  wire        i_CLK,          // CKIO-side clock: c102 = 2x CKIO since
                                       // the c102 merge (2026-07-26) - regs,
                                       // fetch, gov, video timing, IRQ shapers.
                                       // Same rate the H6 rigs proved the core
                                       // at; every CKIO-grid instant is
                                       // unchanged (PCEN-qualified state).
    input  wire        i_CKIO_PCEN,    // pulses the i_CLK cycle CKIO rises
    input  wire        i_RST_n,
    // H9 video time base rail: the sync generator (blit_video's counters +
    // sync face + line events + line store, and blit_gov's replica of the
    // very same reference raster counter) resets on THIS instead of
    // i_RST_n, so the MiSTer framework keeps getting sync while an MRA
    // download or an OSD/button reset holds the rest of the blitter.
    // Everything CPU-facing - registers, fetch, governor state, draw,
    // IRQs, pixel data - stays on i_RST_n.  Tie to i_RST_n in rigs.
    input  wire        i_RST_VID_n,
    input  wire        i_CLK_VRAM,     // VRAM/draw domain: 153.6 MHz - draw
                                       // engine + video fill side (the DDR3
                                       // stack behind the beat channels stays
                                       // in this domain at the board level)
    input  wire        i_RST_VRAM_n,   // reset synchronized into that domain
    input  wire        i_RST_VID_VRAM_n, // vid rail, same domain

    //------------------------------------------------------------------
    // CS6 register-file slave (SH-3 shared bus, decoded by U13)
    //------------------------------------------------------------------
    input  wire        i_CPU_CS_n,     // U13 o_BLITTER_n (= CS6_n)
    input  wire        i_CPU_RD_n,
    input  wire [3:0]  i_CPU_WE_n,
    input  wire        i_CPU_RD_WR,
    input  wire [6:2]  i_CPU_A,
    input  wire [31:0] i_CPU_D,        // SH-3 write-data view of the bus (D_O)
    output wire [31:0] o_CPU_D,        // CS6 read data onto the shared bus
    output wire        o_CPU_D_OE,

    //------------------------------------------------------------------
    // op-list bus mastering (BREQ/BACK tenure + U1 SDRAM command pins;
    // bus ownership is CPU status - i_BACK_n low = fetch tenure, and the
    // fetch's registered pins hold NOP/deselect through the grant tails)
    //------------------------------------------------------------------
    output wire        o_BREQ_n,
    input  wire        i_BACK_n,
    output wire [25:0] o_SDRAM_A,
    output wire        o_SDRAM_CS_n,
    output wire        o_SDRAM_RAS_n,
    output wire        o_SDRAM_CAS_n,
    output wire        o_SDRAM_WE_n,
    output wire [3:0]  o_SDRAM_DQM,
    input  wire [31:0] i_SDRAM_DQ,     // resolved shared bus (fetch read data)
    input  wire        i_SDRAM_DQ_OE,  // i_SDRAM_DQ served-word tick this
                                       // edge (round-2a phase-alignment fix
                                       // - see blit_fetch.sv section B)

    //o_MEM_* transaction sideband
    output wire        o_MEM_REQ,
    output wire        o_MEM_WR,
    output wire [28:0] o_MEM_ADDR,
    output wire [4:0]  o_MEM_LEN,
    output wire        o_MEM_DE,

    //------------------------------------------------------------------
    // interrupts (falling-edge sources, INTC-visible shapes)
    //------------------------------------------------------------------
    input  wire        i_IRQ1_EN,      // sim A/B knob (+noirq1); tie 1 on target
    output wire        o_IRQ1_n,       // blitter done (governor retirement)
    output wire        o_IRQ2_n,       // vblank (real vsync)

    //------------------------------------------------------------------
    // VRAM beat channels (H3 contract: reads serve a 4-px beat one cycle
    // after the request cycle and hold; writes are per-pixel masked)
    //------------------------------------------------------------------
    output wire        o_srd_req,      // draw src read
    output wire [24:0] o_srd_addr,
    input  wire [63:0] i_srd_data,
    output wire        o_drd_req,      // draw dst read (blend)
    output wire [24:0] o_drd_addr,
    input  wire [63:0] i_drd_data,
    output wire        o_wr_req,       // draw/upload write (steal-gated here)
    output wire [24:0] o_wr_addr,
    output wire [63:0] o_wr_data,
    output wire [3:0]  o_wr_mask,
    input  wire        i_wr_rdy,
    input  wire        i_rd_vld,       // read-stall (H7): tie 1 on fixed-latency backends
    output wire        o_vrd_req,      // video line fetch (PREFETCH=0 only)
    output wire [24:0] o_vrd_addr,
    input  wire [63:0] i_vrd_data,
    output wire        o_lf_req,       // PREFETCH=1 line-train face
    output wire [11:0] o_lf_y,         // (CV1k_ddr3_harness video client;
    output wire [12:0] o_lf_x0,        //  idle when PREFETCH=0)
    input  wire        i_lf_dvld,
    input  wire [63:0] i_lf_data,
    output wire        o_steal,        // scanout-owns-memory window (VRAM-domain
                                       // synced copy; blit_batch consumes it)
    output wire        o_rq_v,         // r4: raw request legs (blit_draw taps;
    output wire        o_rq_wr,        //  backend-side request rebuild --
    output wire        o_rq_blend,     //  leave open on fixed-latency backends)

    //------------------------------------------------------------------
    // descriptor sideband (H7): blit_draw's output-only geometry taps,
    // consumed by blit_batch for K=8-objline train formation.  Leave
    // open on fixed-latency backends (board sim / blit_vram_beh).
    //------------------------------------------------------------------
    output wire        o_dsc_vld,
    output wire [12:0] o_dsc_sx_lo,
    output wire [12:0] o_dsc_sx_hi,
    output wire [11:0] o_dsc_sy0,
    output wire [12:0] o_dsc_rows,
    output wire [13:0] o_dsc_npx,
    output wire [31:0] o_dsc_dst0,
    output wire        o_dsc_flipx,
    output wire        o_dsc_flipy,
    output wire        o_dsc_blend,
    output wire        o_dsc_strict,
    output wire        o_dsc_px1,
    output wire        o_dsc_wait,
    output wire        o_dsc_upl,
    output wire [24:0] o_dsc_upl_addr,
    output wire [13:0] o_dsc_upl_dimx,
    output wire [12:0] o_dsc_upl_dimy,

    //------------------------------------------------------------------
    // video timing + pixel stream (o_px valid on the o_px_de strobe)
    //------------------------------------------------------------------
    output wire        o_hline,        // 1-cycle pulse per line (steal point)
    output wire        o_vsync,        // 1-cycle pulse at VSYNC_LINE start
    output wire        o_px_de,
    output wire [15:0] o_px,
    output wire        o_ce_pix,       // H7b.6 MiSTer face: 6.4 MHz dot CE +
    output wire        o_hs,           // porch-split sync pulses (see
    output wire        o_vs,           // blit_video header; o_px_de = DE)
    output wire        o_hb,           // blanking levels on the same grid
    output wire        o_vb,           // (emu video_mixer chain)
    output wire [4:0]  o_contrast,     // reg 0x30, scanout DAC (color
                                       //   campaign Phase 1; consumed at
                                       //   the core-top DAC law)
    output wire [3:0]  o_brightness,   // reg 0x34, scanout DAC (ditto)
    output wire [15:0] o_scroll_x,     // live SCROLL_X/Y faces (R10: the
    output wire [15:0] o_scroll_y,     //   rotscan per-frame shadow tap)

    //------------------------------------------------------------------
    // H8i bring-up taps: pure combinational exports of existing internal
    // nets for the board vitals panel.  No new state, no logic change -
    // the datum gate is the accept.  Unloaded (and pruned) on any build
    // that leaves them dangling.
    //------------------------------------------------------------------
    output wire        o_dbg_exec,     // blit_exec: CS6 EXEC trigger pulse
    output wire        o_dbg_opush,    // round 2a: blit_gov's op-word pop
                                       //   beat (o_OQ_POP), replaces the
                                       //   legacy blit_snoop_push tap
    output wire [15:0] o_dbg_oword,    // round 2a: that word (low 16 bits
                                       //   of blit_gov's native 32-bit tap)
    output wire [28:0] o_dbg_list,     // blit_list: LIST_ADDR latched at EXEC
    output wire        o_dbg_skidw,    // H8l: one pulse per longword into the skid
    output wire        o_dbg_wfault,   // H8l: walker parked in W_FAULT
    //------------------------------------------------------------------
    // save-state snapshot port (docs/stateagent_peripheral_state.md).
    // Words 0..6 are blit_regs' CPU register file; word 7 (PERA image word
    // 0x21F, image v1.1) is the IRQ-pending word decoded HERE, because its
    // flops live in blit_gov (A6/IRQ1) and blit_video (F8/IRQ2), not in
    // the register file.
    //------------------------------------------------------------------
    input  wire [2:0]  i_SS_ADDR,
    output wire [31:0] o_SS_RDATA,
    input  wire        i_SS_WE,
    input  wire [31:0] i_SS_WDATA,

    output wire        o_dbg_busy,     // H8p: the STATUS.ready complement (the
                                       // exact i_busy term u_regs gates bit4
                                       // with) - freeze forensics dot
    output wire [31:0] o_dbg_late      // R4 gov-lateness meter (VRAM domain):
                                       // {events[15:0], late c153 cycles[15:0]}
                                       // - counts only when the DDR3 datapath
                                       // outlives the governed end.  0 forever
                                       // = the speed invariant holds
);
// (controller-#1 switchover: the H8l registered return port i_BF_RVLD/
//  i_BF_RWORD retired with the pump - the fetch's one capture path is the
//  D bus, served by CV1k_sdram's FWFT head.)

//------------------------------------------------------------------
// internal nets (names kept from ikacore_CV1k.sv for tap continuity)
//------------------------------------------------------------------
wire        blit_exec;
wire [28:0] blit_list;

// H8i taps (declared here so they sit next to the nets they mirror; the
// snoop pair is assigned after its own declaration further down; o_dbg_busy
// is assigned below the CDC block - its draw term is the synced copy)
assign o_dbg_exec = blit_exec;
assign o_dbg_list = blit_list;
wire        blit_busy, blit_done;
wire        blit_fifo_valid, blit_fifo_pop;
wire [15:0] blit_fifo_word;

wire [15:0] blit_clip_x, blit_clip_y;
wire        blit_draw_busy, blit_draw_done;

wire [31:0] blit_dbg_hcap, blit_dbg_hwlk;   // H8A list-integrity taps
wire [15:0] blit_dbg_ccap, blit_dbg_cwlk;

// round 2a (blit_gov twin + repaced blit_fetch) nets ------------------
wire        gov2_ready, gov2_a6, gov2_oq_pop, gov2_ce;
wire        gov2_oq_ne;
wire [31:0] gov2_opword;
wire        fx_serve_rdy_vrm;             // blit_gov's o_FX_SERVE_RDY,
                                          //   VRAM domain, synced into CKIO
                                          //   by blit_fetch itself
wire        gov2_stg_ne, gov2_stg_full, gov2_stg_pop;
wire [31:0] gov2_stg_data;
wire [15:0] blit_clip_x_live, blit_clip_y_live;
wire [1:0]  blit_irq_control;
wire [4:0]  blit_contrast;           // reg 0x30 (color campaign Phase 1)
wire [3:0]  blit_brightness;         // reg 0x34 (color campaign Phase 1)
wire [5:0]  blit_hsync_pos;
wire [3:0]  blit_vsync_pos;          // P4 (reg 0x3c)
wire        blit_renderer_request;
wire        blit_vb_ack;             // P5: blit_video's F8/vb_ack level
wire        blit_init_req;           // round: 0x1C un-stub (blit_regs' o_init_req)
wire        gov2_init_ack, gov2_init_done;   // blit_gov's VRAM-domain outputs
assign o_dbg_opush = gov2_oq_pop;       // H8i tap (op-word beat, round 2a
assign o_dbg_oword = gov2_opword[15:0]; //   source: the twin's own consume)

wire [15:0] blit_scroll_x, blit_scroll_y;
wire        blit_steal, blit_hline, blit_vsync;

wire        bv_wr_req_raw;

assign o_hline = blit_hline;
assign o_vsync = blit_vsync;
assign o_contrast   = blit_contrast;
assign o_brightness = blit_brightness;
assign o_scroll_x   = blit_scroll_x;      // R10 rotscan shadow tap
assign o_scroll_y   = blit_scroll_y;

//------------------------------------------------------------------
// c102 <-> VRAM domain crossings (the c102 merge, 2026-07-26).  The
// CKIO side (regs/fetch/gov/video-timing/IRQ) runs on i_CLK; the draw
// engine runs on i_CLK_VRAM behind the dual-clock attribute FIFO
// (inside blit_fetch).  Everything else that crosses:
//   exec: 1-cycle c102 pulse -> toggle + 2-FF + edge decode.  The clip
//     registers ride along unsynced: the CPU wrote them at least one
//     CS6 bus cycle before EXEC and they hold until the next list, so
//     they are settled at the synced instant (quasi-static).
//   steal: NO crossing here since P6.  blit_video counts the window
//     (350-2p cycles = the reference's exact 175-p core clocks) in the
//     VRAM domain itself, beside its consumers - this wrapper's write
//     gating and blit_batch's i_steal, both VRAM-plane.  The old 2-FF
//     of a CKIO-domain level is gone with the CKIO counter.
//   draw busy: level -> 2-FF back into c102.  Only a belt-and-braces
//     floor under the governed BUSY (the governed end >= the datapath
//     end by construction, so the sync lag never surfaces in STATUS).
//------------------------------------------------------------------
reg        exec_t;
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if (!i_RST_n) exec_t <= 1'b0;
    else          exec_t <= exec_t ^ blit_exec;
end

reg [2:0]  exec_s;
always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n) begin
    if (!i_RST_VRAM_n) exec_s <= 3'b000;
    else               exec_s <= {exec_s[1:0], exec_t};
end
wire draw_exec = exec_s[2] ^ exec_s[1];
wire steal_vrm = blit_steal;            // already VRAM-domain (P6)

reg [1:0]  dbusy_s;
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if (!i_RST_n) dbusy_s <= 2'b00;
    else          dbusy_s <= {dbusy_s[0], blit_draw_busy};
end

assign o_steal = steal_vrm;

//------------------------------------------------------------------
// round 2a additions: two more crossings the blit_gov twin needs,
// following the exact same recipes as the pair above (design doc
// SS A.4's table).
//   i_FX_REQ_S2 (EXEC -> the twin's core-domain-equivalent, gov2_ce):
//     the reference syncs fx_start_req into clk_core with a bare 2-FF
//     (fx_start_req is >=1 clk_core-period wide there, no toggle
//     needed) - but blit_exec here is only 1 i_CLK (c102) cycle wide
//     (blit_regs' write-commit pulse), the SAME width class draw_exec
//     above needs a toggle for, so this crossing reuses that toggle+
//     edge-detect topology, gated on the twin's OWN gov_ce ticks
//     (blit_gov.o_GOV_CE) rather than every i_CLK_VRAM edge - gov2
//     only samples inputs on active gov_ce ticks, so the destination
//     flops must live on that same enable or a same-i_CLK_VRAM-tick-
//     wide edge-detected pulse could land on an idle tick and be missed.
//   o_READY (VRAM/gov_ce -> CKIO, into blit_regs' STATUS bit4): a plain
//     2-FF level sync - o_READY is held for many cycles either way
//     (never a narrow pulse), and the reference itself reads this raw,
//     unsynchronized ("benign for a polled bit", census SS7); this is
//     strictly more careful than that, at zero cost.
//------------------------------------------------------------------
reg fxs_tog;
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if (!i_RST_n) fxs_tog <= 1'b0;
    else          fxs_tog <= fxs_tog ^ blit_exec;
end

reg [1:0] fxs_s;
always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n) begin
    if (!i_RST_VRAM_n) fxs_s <= 2'b00;
    else if (gov2_ce)  fxs_s <= {fxs_s[0], fxs_tog};
end
wire gov2_fx_req_s2 = fxs_s[1] ^ fxs_s[0];

reg [1:0] ready_s;
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if (!i_RST_n)      ready_s <= 2'b00;
    else if (i_CKIO_PCEN) ready_s <= {ready_s[0], gov2_ready};
end
wire gov2_ready_ckio = ready_s[1];

//------------------------------------------------------------------
// round: 0x1C VRAM-INIT un-stub -- three more crossings, ALL plain 2-FF
// level syncs (no toggle needed, unlike the exec crossing above): every
// signal here is held far longer than one destination-domain period --
// blit_regs' request latch for the whole ~275-core-cycle walk, gov2's
// ack for ~4 core cycles (~2.6 CKIO periods) and its done level for as
// long as no new init is requested -- so a 2-FF catch is safe, exactly
// the o_READY/steal recipe just above.
//   i_INIT_REQ  (CKIO -> VRAM, blit_regs.o_init_req -> gov2): gated on
//     gov2_ce like the fx_req_s2 crossing (gov2 only samples state on
//     active gov_ce ticks).
//   o_INIT_ACK / o_INIT_DONE (VRAM -> CKIO, gov2 -> blit_regs): plain
//     i_CKIO_PCEN-clocked 2-FF, same shape as ready_s above.
//------------------------------------------------------------------
reg [1:0] init_req_s;
always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n) begin
    if (!i_RST_VRAM_n) init_req_s <= 2'b00;
    else if (gov2_ce)  init_req_s <= {init_req_s[0], blit_init_req};
end
wire gov2_init_req_vrm = init_req_s[1];

reg [1:0] init_ack_s;
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if (!i_RST_n)          init_ack_s <= 2'b00;
    else if (i_CKIO_PCEN)  init_ack_s <= {init_ack_s[0], gov2_init_ack};
end
wire gov2_init_ack_ckio = init_ack_s[1];

reg [1:0] init_done_s;
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if (!i_RST_n)          init_done_s <= 2'b00;
    else if (i_CKIO_PCEN)  init_done_s <= {init_done_s[0], gov2_init_done};
end
wire gov2_init_done_ckio = init_done_s[1];

assign o_dbg_busy = ~gov2_ready_ckio | blit_busy | dbusy_s[1];   // H8p tap (c102)

//------------------------------------------------------------------
// R4 gov-lateness meter.  The design invariant is "the governed end
// >= the datapath end by construction" (the CDC note above): the DDR3
// datapath must always finish BEFORE blit_gov's timing twin retires
// the list.  This meter measures that invariant natively in the VRAM
// domain (gov2_ready and blit_draw_busy both live here - a c102-side
// compare of the 2-FF synced copies would bake ~2 cycles of false
// lateness into every reading).  At each governed end (gov2_ready
// rise): if the draw engine is still busy, count one event and
// accumulate c153 cycles (6.51 ns each) until the draw goes idle - or
// until the governor opens the next list, past which attribution is
// ambiguous.  Both halves saturate.  Pure observer, display-only
// (the LOAD panel row L7); nothing feeds back.  Not covered: posted
// writes still draining in blit_batch after draw-busy falls -
// blit_draw_busy is the design's own datapath-end floor (dbusy_s
// above), and the strict last-write-accepted variant stays a
// documented option.
//------------------------------------------------------------------
reg        late_rdy_z, late_run;
reg [15:0] late_ev, late_cyc;
always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n) begin
    if (!i_RST_VRAM_n) begin
        late_rdy_z <= 1'b0;
        late_run   <= 1'b0;
        late_ev    <= 16'd0;
        late_cyc   <= 16'd0;
    end
    else begin
        late_rdy_z <= gov2_ready;
        if (gov2_ready && !late_rdy_z && blit_draw_busy) begin
            late_run <= 1'b1;
            if (late_ev != 16'hFFFF) late_ev <= late_ev + 16'd1;
        end
        else if (late_run) begin
            if (!blit_draw_busy || !gov2_ready) late_run <= 1'b0;
            else if (late_cyc != 16'hFFFF)      late_cyc <= late_cyc + 16'd1;
        end
    end
end
assign o_dbg_late = {late_ev, late_cyc};

// H5 steal arbitration: gate both faces of the write channel with the
// steal window (identical to the board-top wiring it replaces; the
// behavioral backend's wr_rdy is constant 1, so gating order is inert).
// VRAM-domain form of the window since the c102 merge.
assign o_wr_req = bv_wr_req_raw && !steal_vrm;

//==================================================================
//  Save-state address decode (docs/stateagent_peripheral_state.md).
//
//  The agent drives ONE 3-bit address at the blitter.  Words 0..6 are
//  blit_regs' own register image; word 7 is the IRQ-PENDING word, whose
//  four flops are elsewhere:
//
//    [0] a6_hold   blit_gov  - the IRQ1/A6 level itself (o_IRQ1_n = ~this)
//    [1] a6_arm_q  blit_gov  - "blitter idle" edge detector, stage 1
//    [2] a6_arm_d  blit_gov  - ditto, stage 2 (the pair is what makes the
//                              NEXT idle edge a non-event; restoring 0/0
//                              under a restored-idle blitter would forge
//                              a retirement the saved game never had)
//    [3] vb_ack    blit_video- the IRQ2/F8 level (o_IRQ2_n = ~this)
//
//  Everything else on the two IRQ pins is combinational (the two assigns
//  at the bottom of this file), so these four flops ARE "an interrupt is
//  raised and the CPU has not acknowledged it" for both lines.
//==================================================================
wire [31:0] regs_ss_rdata;
wire  [2:0] gov2_ss_a6;
wire        ss_irq_sel = (i_SS_ADDR == 3'd7);

`ifndef SYNTHESIS
// +no_ss_irq: the round's NEGATIVE CONTROL - drop the word-7 restore write
// so the bench can show the pending interrupt being LOST across a load.
// Sim-only, default enabled; a run without the plusarg is bit-identical.
reg ss_irq_we_en = 1'b1;
initial if ($test$plusargs("no_ss_irq")) begin
    ss_irq_we_en = 1'b0;
    $display("[blit] +no_ss_irq: PERA word 0x21F restore DISABLED");
end
`else
wire ss_irq_we_en = 1'b1;
`endif

wire ss_irq_we = i_SS_WE & ss_irq_sel & ss_irq_we_en;

assign o_SS_RDATA = ss_irq_sel ? {28'd0, blit_vb_ack, gov2_ss_a6}
                               : regs_ss_rdata;

//==================================================================
//  Register file (CS6 0x18000000, blitter_detail.md §3)  [H0/I-1.1]
//==================================================================
blit_regs u_blit_regs (
    .i_DSW_S2    (i_DSW_S2),
    .i_CLK       (i_CLK),
    .i_CKIO_PCEN (i_CKIO_PCEN),
    .i_RST_n     (i_RST_n),
    .i_ss_addr   (i_SS_ADDR),
    .o_ss_rdata  (regs_ss_rdata),
    .i_ss_we     (i_SS_WE),        // word 7 has no decode in blit_regs
    .i_ss_wdata  (i_SS_WDATA),
    .i_BLIT_n    (i_CPU_CS_n),
    .i_RD_n      (i_CPU_RD_n),
    .i_WE_n      (i_CPU_WE_n),
    .i_RD_WR     (i_CPU_RD_WR),
    .i_A         (i_CPU_A),
    .i_D         (i_CPU_D),
    .o_D         (o_CPU_D),
    .o_D_OE      (o_CPU_D_OE),
    // pinkswts fix (docs/pinkswts_gov_regression.md R1): STATUS bit4 is
    // the three-term busy law again - governor READY *and* fetch idle
    // *and* draw idle (the same terms o_dbg_busy carries above).  gov2's
    // model can retire a heavy list up to ~1.5 ms before the DDR3
    // datapath finishes (the R4 late meter measures exactly this); a
    // READY built on the model alone let the CPU EXEC into a still-
    // draining list, and the EXEC's fx_flush then truncated it mid-op -
    // the PS attract freeze/shear.  blit_busy covers the fetch (CKIO
    // domain, in-domain for blit_regs), dbusy_s[1] the draw (2-FF sync).
    .i_busy      (~gov2_ready_ckio | blit_busy | dbusy_s[1]),
    .o_exec      (blit_exec),
    .o_list_addr (blit_list),
    .o_clip_x    (blit_clip_x),
    .o_clip_y    (blit_clip_y),
    .o_clip_x_live (blit_clip_x_live), // round 2a: live copy for blit_gov
    .o_clip_y_live (blit_clip_y_live),
    .o_scroll_x  (blit_scroll_x),
    .o_scroll_y  (blit_scroll_y),
    .o_irq_control      (blit_irq_control),      // round 2a
    .o_contrast         (blit_contrast),          // color campaign Phase 1
    .o_brightness       (blit_brightness),        // color campaign Phase 1
    .o_hsync_pos        (blit_hsync_pos),         // round 2a
    .o_vsync_pos        (blit_vsync_pos),         // P4
    .o_renderer_request (blit_renderer_request),  // round 2a
    .i_stg_ne    (gov2_stg_ne),        // round 2a: reg 0x20 staging FIFO
    .i_stg_full  (gov2_stg_full),
    .i_stg_data  (gov2_stg_data),
    .o_stg_pop   (gov2_stg_pop),
    .i_init_ack  (gov2_init_ack_ckio), // round: 0x1C un-stub
    .i_init_done (gov2_init_done_ckio),
    .o_init_req  (blit_init_req),
    .i_dbg_hcap  (blit_dbg_hcap),      // H8A list-integrity debug window
    .i_dbg_ccap  (blit_dbg_ccap),
    .i_dbg_hwlk  (blit_dbg_hwlk),
    .i_dbg_cwlk  (blit_dbg_cwlk)
);

//==================================================================
//  Op-list fetch unit (H2 / I-4.1 + I-2.4)
//==================================================================
blit_fetch u_blit_fetch (
    .i_CLK        (i_CLK),
    .i_CKIO_PCEN  (i_CKIO_PCEN),
    .i_RST_n      (i_RST_n),
    .i_exec       (blit_exec),
    .i_list_addr  (blit_list),
    .o_dbg_skidw  (o_dbg_skidw),
    .o_dbg_wfault (o_dbg_wfault),
    .o_BREQ_n     (o_BREQ_n),
    .i_BACK_n     (i_BACK_n),
    .o_A          (o_SDRAM_A),
    .o_CS_n       (o_SDRAM_CS_n),
    .o_RAS_n      (o_SDRAM_RAS_n),
    .o_CAS_n      (o_SDRAM_CAS_n),
    .o_WE         (o_SDRAM_WE_n),
    .o_DQM        (o_SDRAM_DQM),
    .i_D          (i_SDRAM_DQ),
    .i_D_oe       (i_SDRAM_DQ_OE),
    .i_CLK_RD     (i_CLK_VRAM),        // dual-clock attribute FIFO pop side
    .i_RST_RD_n   (i_RST_VRAM_n),
    .o_fifo_valid (blit_fifo_valid),
    .o_fifo_word  (blit_fifo_word),
    .i_fifo_pop   (blit_fifo_pop),
    // round 2a: the twin tap (blit_gov's own op-stream taps, native
    // 32-bit) and the fx_serve_rdy crossing it needs back
    .o_twin_ne    (gov2_oq_ne),
    .o_twin_word  (gov2_opword),
    .i_twin_pop   (gov2_oq_pop),
    .i_fx_serve_rdy_vrm (fx_serve_rdy_vrm),
    // round 2a: staging readback (reg 0x20 / STATUS bits 2-3)
    .o_stg_ne     (gov2_stg_ne),
    .o_stg_full   (gov2_stg_full),
    .o_stg_data   (gov2_stg_data),
    .i_stg_pop    (gov2_stg_pop),
    .o_busy       (blit_busy),
    .o_done       (blit_done),
    .o_MEM_REQ    (o_MEM_REQ),         // transaction sideband (pure exports)
    .o_MEM_WR     (o_MEM_WR),
    .o_MEM_ADDR   (o_MEM_ADDR),
    .o_MEM_LEN    (o_MEM_LEN),
    .o_MEM_DE     (o_MEM_DE),
    .o_dbg_hcap   (blit_dbg_hcap),     // H8A list-integrity taps -> blit_regs
    .o_dbg_ccap   (blit_dbg_ccap),
    .o_dbg_hwlk   (blit_dbg_hwlk),
    .o_dbg_cwlk   (blit_dbg_cwlk)
);

//==================================================================
//  Timing governor - round 2a: blit_gov, the cycle-stepped reference
//  twin (docs/blit_gov2_design.md), replacing the retired closed-form
//  governor (blit_gov, dead-swept).  Lives in i_CLK_VRAM/gov_ce
//  (VRAM-plane-clocked, per the design doc SS A.3 - "no derived
//  clocks": gov_ce is a plain toggle enable on the real i_CLK_VRAM
//  edge) for its master-FSM/word-phase state, and i_CLK/i_CKIO_PCEN
//  for the handful of registers the reference itself keeps
//  CKIO-domain (vt_hsync replica, the A6 arm/hold chain).
//  o_READY/o_A6 are this round's CPU-visible timing authority - see
//  the STATUS/IRQ1 wiring above/below.
//==================================================================
blit_gov u_blit_gov (
    .i_CLK              (i_CLK),
    .i_CKIO_PCEN        (i_CKIO_PCEN),
    .i_RST_n            (i_RST_n),
    .i_RST_VID_n        (i_RST_VID_n),    // SS C.1 vt_h replica: same raster
                                          // rail as blit_video's counters
    .i_CLK_VRAM         (i_CLK_VRAM),
    .i_RST_VRAM_n       (i_RST_VRAM_n),

    .i_OQ_NE            (gov2_oq_ne),      // blit_fetch's twin-tap FIFO
    .i_OPWORD           (gov2_opword),
    .i_FX_REQ_S2        (gov2_fx_req_s2),  // EXEC synced into gov_ce (above)
    .i_INIT_REQ         (gov2_init_req_vrm), // round: 0x1C un-stub, synced above

    .i_CLIP_X_ORIGIN    (blit_clip_x_live),// LIVE clip regs (blit_regs)
    .i_CLIP_Y_ORIGIN    (blit_clip_y_live),
    .i_SCROLL_X         (blit_scroll_x),
    .i_RENDERER_REQUEST (blit_renderer_request),
    .i_IRQ_CONTROL      (blit_irq_control),
    .i_HSYNC_POS        (blit_hsync_pos),

    .o_MF_AGENT (), .o_MF_PHASE (), .o_MF_STEP  (), .o_MF_STALL (),
    .o_MF_GOV   (), .o_MF_IVCNT (), .o_MF_SEQ   (), .o_WD_PHASE (),
                                       // (state-diff taps: hierarchical,
                                       // per docs/blit_gov2_design.md SS F -
                                       // left open here, not board-port
                                       // plumbing)
    .o_MF_BLIT_ACC  (),
    .o_MF_BUSY_N    (),
    .o_INIT_ACK     (gov2_init_ack),   // round: 0x1C un-stub, synced above
    .o_INIT_DONE    (gov2_init_done),
    .o_FX_SERVE_RDY (fx_serve_rdy_vrm),
    .o_READY        (gov2_ready),
    .o_A6           (gov2_a6),
    .o_LB_CLR       (),
    .o_OQ_POP       (gov2_oq_pop),
    .o_GOV_CE       (gov2_ce),

    .o_SS_A6        (gov2_ss_a6),      // {a6_arm_d, a6_arm_q, a6_hold}
    .i_SS_A6_WE     (ss_irq_we),
    .i_SS_A6_WDATA  (i_SS_WDATA[2:0])
);

//==================================================================
//  Draw engine (H3 / I-1.5/6/7) - native speed, never throttled
//==================================================================
blit_draw u_blit_draw (
    .i_CLK        (i_CLK_VRAM),        // native-speed domain (c102 merge)
    .i_RST_n      (i_RST_VRAM_n),
    .i_exec       (draw_exec),         // toggle-synced EXEC (CDC block above)
    .i_clip_x     (blit_clip_x),       // quasi-static at the synced instant
    .i_clip_y     (blit_clip_y),
    .i_fifo_valid (blit_fifo_valid),
    .i_fifo_word  (blit_fifo_word),
    .o_fifo_pop   (blit_fifo_pop),
    .o_srd_req    (o_srd_req),
    .o_srd_addr   (o_srd_addr),
    .i_srd_data   (i_srd_data),
    .o_drd_req    (o_drd_req),
    .o_drd_addr   (o_drd_addr),
    .i_drd_data   (i_drd_data),
    .o_wr_req     (bv_wr_req_raw),
    .o_wr_addr    (o_wr_addr),
    .o_wr_data    (o_wr_data),
    .o_wr_mask    (o_wr_mask),
    .i_wr_rdy     (i_wr_rdy && !steal_vrm),    // H5: scanout owns VRAM
    .i_rd_vld     (i_rd_vld),                  // H7: tie 1 on fixed-latency backends
    .o_rq_v       (o_rq_v),                    // r4 raw request legs
    .o_rq_wr      (o_rq_wr),
    .o_rq_blend   (o_rq_blend),
    .o_dsc_vld    (o_dsc_vld),                 // H7 descriptor sideband
    .o_dsc_sx_lo  (o_dsc_sx_lo),
    .o_dsc_sx_hi  (o_dsc_sx_hi),
    .o_dsc_sy0    (o_dsc_sy0),
    .o_dsc_rows   (o_dsc_rows),
    .o_dsc_npx    (o_dsc_npx),
    .o_dsc_dst0   (o_dsc_dst0),
    .o_dsc_flipx  (o_dsc_flipx),
    .o_dsc_flipy  (o_dsc_flipy),
    .o_dsc_blend  (o_dsc_blend),
    .o_dsc_strict (o_dsc_strict),
    .o_dsc_px1    (o_dsc_px1),
    .o_dsc_wait   (o_dsc_wait),
    .o_dsc_upl    (o_dsc_upl),
    .o_dsc_upl_addr (o_dsc_upl_addr),
    .o_dsc_upl_dimx (o_dsc_upl_dimx),
    .o_dsc_upl_dimy (o_dsc_upl_dimy),
    .o_busy       (blit_draw_busy),
    .o_done       (blit_draw_done)
);

//==================================================================
//  Video scanout (H5 / I-3.1/2/3, provisional params)
//==================================================================
blit_video #(
    .PREFETCH    (PREFETCH)
) u_blit_video (
    .i_CLK       (i_CLK),
    .i_CKIO_PCEN (i_CKIO_PCEN),
    .i_RST_n     (i_RST_n),
    .i_RST_VID_n (i_RST_VID_n),
    .i_CLK_VRAM  (i_CLK_VRAM),         // PREFETCH=1 fill side
    .i_RST_VID_VRAM_n(i_RST_VID_VRAM_n),
    .i_RST_VRAM_n(i_RST_VRAM_n),       // "blitter is live" qualifier
    .i_scroll_x  (blit_scroll_x),
    .i_scroll_y  (blit_scroll_y),
    .i_hsync_pos (blit_hsync_pos),        // P3
    .i_vsync_pos (blit_vsync_pos),        // P4
    .i_hs_ofs    (i_HS_OFS),              // H9b OSD trim (sync face only)
    .i_vs_ofs    (i_VS_OFS),
    .i_flip      (i_FLIP),                // R9 screen flip (scanout re-index)
    .i_irq_ack   (blit_irq_control[0]),   // P5: LIVE reg 0x24 bit0 level
    .o_vrd_req   (o_vrd_req),
    .o_vrd_addr  (o_vrd_addr),
    .i_vrd_data  (i_vrd_data),
    .o_lf_req    (o_lf_req),
    .o_lf_y      (o_lf_y),
    .o_lf_x0     (o_lf_x0),
    .i_lf_dvld   (i_lf_dvld),
    .i_lf_data   (i_lf_data),
    .o_steal     (blit_steal),
    .o_hline     (blit_hline),
    .o_vsync     (blit_vsync),
    .o_px_de     (o_px_de),
    .o_px        (o_px),
    .o_ce_pix    (o_ce_pix),
    .o_hs        (o_hs),
    .o_vs        (o_vs),
    .o_hb        (o_hb),
    .o_vb        (o_vb),
    .o_vb_ack    (blit_vb_ack),         // P5
    .i_SS_VB_WE  (ss_irq_we),
    .i_SS_VB_WDATA(i_SS_WDATA[3])
);

//==================================================================
//  Vblank IRQ2  [round P5 - REFERENCE F8 LAW, LEVEL-HELD]
//
//  DEVIATION FROM THE PRE-P5 DESIGN, DOCUMENTED PER
//  docs/video_timing_comparison.md row 13: the old code armed a fixed
//  IRQ2_LOW_CKIO=64 low pulse every blit_vsync edge unconditionally,
//  regardless of reg 0x24 - a MiSTer-side convenience ("wide enough to
//  catch") with no hardware analog.  The reference F8 pin (cv1k_irq_ack,
//  cv1k_blitter_top.sv :3715-3736) is NOT a pulse at all: it idles HIGH
//  (armed, IRQ_CONTROL[0]=0), FALLS on the synced VSYNC RISING edge, and
//  STAYS low (a held level) until the CPU re-arms it by writing reg 0x24
//  bit0=1 - blit_video's o_vb_ack output (fed by the LIVE reg-0x24
//  register, blit_irq_control[0], and this module's own physical o_vs
//  pin) already reproduces this entire arm/load/hold law verbatim (P5),
//  so no pulse-shaping is needed or performed here.  SH-3 IRQs are
//  level-sensitive (task brief, same reasoning as A6/IRQ1 below) - a
//  genuine held level is the MORE faithful choice, not a deviation this
//  file is choosing to work around.
//==================================================================
assign o_IRQ2_n = ~blit_vb_ack;

//==================================================================
//  Blitter-done IRQ1  [round 2a - REFERENCE A6 LAW, LEVEL-HELD]
//
//  DEVIATION FROM THE PRE-ROUND-2a DESIGN, DOCUMENTED PER THE INTEGRATION
//  BRIEF: the legacy governor fired a single-cycle "retire" event that this
//  file stretched into a fixed IRQ1_LOW_CKIO=64 pulse to give the INTC
//  something wide enough to catch (a MiSTer-side convenience with no
//  hardware analog, design doc SS E.3's IRQ1_LOW_CKIO row).  The reference
//  A6 pin (cv1k_irq_ack, cv1k_blitter_top.sv :3715-3750) is NOT a pulse at
//  all: it idles HIGH (armed), FALLS exactly 2 core cycles after the
//  internal READY instant, and STAYS low (a held level) until the CPU
//  re-arms it by writing reg 0x24 bit1 - blit_gov's o_A6 output (fed by
//  the LIVE reg-0x24 register, blit_irq_control) already reproduces this
//  entire arm/fall/hold law verbatim (SS D.4), so no pulse-shaping is
//  needed or performed here.  SH-3 IRQs are level-sensitive (task brief) -
//  a genuine held level is the MORE faithful choice, not a deviation this
//  file is choosing to work around; the deviation is versus the OLD
//  MiSTer-only pulse convention, not versus the reference.  i_IRQ1_EN (the
//  +noirq1 sim knob) still forces the pin inactive when clear.
//==================================================================
assign o_IRQ1_n = gov2_a6 | ~i_IRQ1_EN;

endmodule
`default_nettype none
