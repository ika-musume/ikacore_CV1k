`default_nettype none
//============================================================================
// CV1k_sdram.sv - SDRAM controller #1 (CKIO-single-clock redesign)
//
// Replaces CV1k_sdram_control (the double pump).  One 128 MB MiSTer SDRAM
// module hosts U1 work RAM (CS3) and the U4 NOR window (CS0), but unlike
// the pump this controller NEVER decodes the SH-3 pin protocol: every unit
// arrives on a Transaction Port -
//
//   * SH-3 o_MEM_* (HS3/docs/HS3_Transaction_Port_Guide.md): REQ pulse +
//     held fields at the accept edge; DE = read pop / write push; WDATA
//     rides the pushes.  Read data returns as the read FIFO's FWFT head
//     parked on the D bus (o_G_RDATA / o_N_RDATA + OE) - the BSC samples
//     at its own architecturally fixed instants and each DE confirms one
//     beat.  DE pulses are attributed by the HELD fields (every pulse in
//     [REQ(N), REQ(N+1)) belongs to unit N); a write head's first push
//     coincides with its REQ, so the attribution muxes to the live fields
//     under REQ.
//   * blit_fetch o_MEM_* (docs/blit_mem_port_guide.md): REQ fires at the
//     BREQ-assert edge (advance notice); the ACT launches the clock after
//     the GRANT is observed (i_BACK_n low).  16 DE pops per chunk, data
//     parked on the same D bus (the fetch samples at its own CL2 CKIO
//     instants).
//
// Service order: all queued CPU units strictly in REQ order, and always
// BEFORE a granted blit unit - the BSC accepts nothing during a tenure,
// so every co-queued CPU unit predates the grant on the bus; draining
// them first is exactly bus order (this is the RAW guard for op lists
// written by posted CPU writes).
//
// Chip schedule (board-qualified by benchmarks/MiSTerSDRAMTest-CV1k, see
// docs/sdram_experiments.md): CL = 3, BL = 2 (MRS 0x0031 - the CL3
// respin: AS4C32M16SB rates CL2 at tCK >= 10 ns on BOTH grades, so the
// old CL2 @ 9.766 ns over-clocked the read pipeline every cycle = the
// bug-#3 out-of-spec discovery, bug3_audit_report "CL3 RESPIN").
// RCD = 2 edges (19.5 ns board-true - KEPT: out of spec on -7 paper but
// explicitly soak-qualified by the eye instrument, and tRCD is a
// CL-independent analog row-open parameter.  The CL edge is paid by the
// Lever-1 accept-edge dispatch below; a second edge does NOT exist -
// the measured command-setup wall at phi +4.4 ns kills any phase
// advance, see report PHASE 0c).  One CAS per 32-bit word at 2-edge
// pitch, explicit PRE (uniform tRAS - no auto-precharge), strictly
// serial ops (all banks closed between ops; ACTs never overlap
// in-flight data beats, so the A[12:11]-as-DQM module quirk cannot
// bite).
//
// THE one sampling instant - capture tap CAP_TAP (rise bank): a CAS
// padded at edge k has beat b in the rise-bank register dq_h during
// cycle (k+CAP_TAP+b, k+CAP_TAP+1+b].  Silicon: +4.0 at CL3 (the CL2
// eye qualification carries over UNCHANGED - the transport eye is
// CL-independent, data arrives one chip cycle later in the same
// intra-cycle position; SDRAM_CLK phase untouched), captured by
// altddio_in (inference cannot build the IOE cell).  Sim: +3.0 - the
// stock jtframe chip model drives data one cycle earlier than the real
// chip (the model/board beat shift the pump carried as cap_c).  One
// constant per target, no runtime ladder; the only hardware freedom
// left is the SDRAM_CLK (PLL C2) static phase, +2.44 ns, with an OSD
// DPS nudge (measured command-setup wall at phi +4.4 ns - do NOT
// advance it to chase capture cycles, report PHASE 0c).
//
// Command-edge timeline of a CPU read (REQ pulse sampled at edge r,
// sim tap, CL3 respin): fast dispatch AT r (Lever 1) . ACT pads r .
// CAS pads r+2 . dq_h=beat0 (r+5,r+6] . beat1 + early-serve arm
// (r+6,r+7] . FIFO head from r+7 - cycle positions IDENTICAL to the
// old CL2/RCD-at-r+1 schedule: the accept-edge dispatch pays exactly
// the CL3 cycle.  The BSC's capture edge is r+8 in the TIGHTEST
// measured case (re-measured 2026-07-27: min REQ->DE = 9 print-edges,
// 3157 hits in the boot copy/check loops ~290 us => capture rise +8).
// The tight case is ACCEPT-PHASE ALIGNMENT in back-to-back unit
// streams under the one BSC programming (the boot block writes MCR
// 0x543C/WCR2 0xFDD7 before any CS3 access exists - there is no
// "early MCR"); the o_MEM_REQ still precedes every pin edge of its
// unit (TP guide rule), the alignment just spends the lead.  The
// accept-edge dispatch rule (ACT pads AT the REQ-sample edge - the
// information-theoretic floor, i_MEM_REQ rises at the accept) is what
// makes that deadline, with the early-serve arm as the last-cycle
// margin; typical phases have 2-3 edges of slack.  Units whose
// dispatch a guard blocks at the REQ edge fall back to the queued
// path (+1 edge) - the Phase 0b census proved every such class has
// the margin EXCEPT refresh-held ones, handled by the CBR-class
// removal + the blit grant mask (o_REF_COOL).
//
// Refresh: the controller owns row maintenance COMPLETELY (the BSC's CBR
// refresh is port-silent pin activity; its bus stall stays CPU-visible
// timing, untouched).  AREF pairs - chip 0 then chip 1, the dual-CS
// discipline the eye instrument proved - are REQUESTED one per REF_INT
// cycles (2.5 us = ~3x demand; see the param note: over-requesting is
// monotone because dispatch is window-capped) and DISPATCHED only where
// a colliding read is provably impossible:
//   * the shadow of an ordinary unit (CS0/CS4/5/6 accesses are >= 8 CKIO
//     of guaranteed SDRAM silence by WCR programming; CS0 after its NOR
//     fetch has closed) - bounded by w_ord_ctr, +2-edge worst margin;
//   * the BSC's own CBR refresh window - REMOVED 2026-07-31 (CL3
//     respin): the post-refresh CPU REQ lands at detect+6 with its ACT
//     deadline now detect+6 (accept-edge dispatch), while a detect+0
//     AREF launch - the earliest information-theoretic edge - releases
//     tRFC at detect+7 = one edge late, deterministically (Phase 0b:
//     36/36 such units at zero margin).  Supply share was MEASURED at
//     1.8% (word shadows 71%, owned steals 27%); cached-idle droughts
//     ride the steal, which is CPU-invisible there (cached spin, no
//     bus use).  +refage owns the supply verdict, the datum gate owns
//     the no-new-CPU-stall verdict.
//   * while the CPU is held (POR wait / RESETM downloads - flush high);
//   * any gap while the download loader is live.
// A pending blit REQ (bq_v) blocks every class.  A blit REQ arriving
// just AFTER a launch is the residual (unknowable at launch time):
// under CL3 the grant path no longer fully absorbs tRFC, so o_REF_COOL
// exports the cooldown and the WRAPPER masks the blitter's grant view
// while it holds (the o_MNT_OWN mask mechanism; the blit virtual
// machine anchors at its grant observation, so the delay is
// deadline-safe by construction).  Max 7 edges, ~5 events/118 ms
// measured.
// (An op-close site after CS3 units was tried and REMOVED - the math is
// in the note at the ref_disp qualifier.  A blind/emergency idle arm was
// likewise tried and REMOVED - no forward guarantee.)  Sufficiency is
// judged by the TB's +refage oracle across the acceptance corpus.
//
// ioctl download (u4 NOR sub-stream, rebased to 0 by CV1k_ioctl): one
// strobe per {odd,even} halfword (hps_io WIDE=1 delivers the bus
// halfword ready-made - NOR_BSWAP=0 convention: "3d,df" -> 0xdf3d)
// straight into a small FIFO; once LD_THRESH halfwords wait (or the
// stream ends), the engine opens the target row and streams BL2
// pair-writes at one pair per 2 edges - per-halfword cost ~1 edge vs
// the pump loader's ~12+, so o_LD_WAIT never throttles the HPS.
//
// Memory map (identical to the pump - array images interchangeable):
//   work RAM (CS3): BA = a[22:21], row = {2'b00, a[20:10]},
//                   col10 = {a[23], a[9:2], a[1]}         (1 KB half-rows;
//                   col[9] carries a[23] so the 128 Mbit boards' full 16 MB
//                   is addressable - CV1000-D ddpsdoj stacks at 0x0CFFFFxx.
//                   64 Mbit games never drive a[23]: bit-identical there)
//   NOR (CS0), F = a[21:1]: BA 0, row = {2'b10, F[20:10]},
//                   col10 = F[9:0]                        (2 KB rows)
//   CS_n is a chip-address bit on the module: idle = NOP with CS low,
//   chip 1 is selected only by init/refresh.  Chip DQM rides A[12:11]
//   (00 except write beats).  CPU 16-byte BURST units use wrap-order
//   longword columns (a[3:2] + k mod 4) - the pop order the BSC consumes.
//
// Consumer rule R10: any CPU reset (incl. the RESETM download hold)
// flushes queues and FIFOs; a chip op in flight completes with its data
// returns discarded.
//============================================================================
module CV1k_sdram (
    input  wire         i_CLK,            // c102 = 2x CKIO
    input  wire         i_RST_n,          // memory-subsystem reset (INITRST)
    input  wire         i_CPU_RST_n,      // CPU manual reset: flush (R10)

    //------------------------------------------------------------------
    // SH-3 Transaction Port (consumer side)
    //------------------------------------------------------------------
    input  wire         i_MEM_REQ,
    input  wire         i_MEM_WR,
    input  wire [28:0]  i_MEM_ADDR,
    input  wire         i_MEM_EREQ,       // COMBINATIONAL early notice: high
                                          // during the cycle whose closing
                                          // edge is the accept (EREQ sampled
                                          // at E <=> REQ high [E,E+1)).  The
                                          // late-settling accept cone: sample
                                          // at the edge ONLY, one AND-OR level
                                          // max, never into HS3-input logic.
    input  wire [28:0]  i_MEM_EADDR,      // live address under EREQ (== the
    input  wire         i_MEM_EWR,        //   REQ cycle's ADDR/WR next cycle)
    input  wire [4:0]   i_MEM_LEN,        // physical beat count
    input  wire         i_MEM_BURST,      // 16-byte unit: wrap-order columns
    input  wire         i_MEM_SADDR,      // single-address DMAC (WDATA unsourced)
    input  wire [3:0]   i_MEM_WSTRB,      // active-high 32-bit-lane byte enables
    input  wire         i_MEM_DE,         // read pop / write push
    input  wire [31:0]  i_MEM_WDATA,

    //------------------------------------------------------------------
    // blit_fetch Transaction Port + the grant it is serviced under
    //------------------------------------------------------------------
    input  wire         i_BF_REQ,
    input  wire [28:0]  i_BF_ADDR,
    input  wire [4:0]   i_BF_LEN,
    input  wire         i_BF_DE,
    input  wire         i_BACK_n,         // bus grant (low = blit tenure)
    input  wire         i_BLIT_BREQ_n,    // the blitter's own bus request
    output wire         o_MNT_BREQ_n,     // maintenance bus steal request
    output reg          o_MNT_OWN,        // steal owned: wrapper masks the
                                          // blitter's grant while high
    output wire         o_REF_COOL,       // AREF tRFC cooldown live: wrapper
                                          // masks the blitter's grant view
                                          // (delays its deadline anchor) so a
                                          // grant given inside the cooldown
                                          // cannot squeeze the fetch serve
                                          // (CL3 respin, report PHASE 0b #5)
    input  wire         i_MEM_PEND,       // HS3 head waiting valid-but-not-
                                          //   ready (incl. our own hold)
    output wire         o_MEM_HOLD,       // consumer accept-hold -> HS3
                                          //   i_MEM_HOLD (deferred-accept
                                          //   refresh, docs/hs3_mem_hold_
                                          //   request.md; hold-class
                                          //   carrier at the steal FSM)
    output wire         o_HOLD_COOL,      // blit grant-view mask twin while
                                          //   a hold-launched pair is open
    input  wire [2:0]   i_REF_PACE,       // OSD refresh-pacing preset, JEDEC
                                          //   multiple m = {0.32 (default),
                                          //   1.0, 1.5, 2.0, 4.0}; quasi-
                                          //   static, re-synced here
    output wire         o_SRL_TRIG,       // H8B SR-literal victim watch:
    output wire [31:0]  o_SRL_GOT,        //   sticky trip / bad word as
    output wire [31:0]  o_SRL_CNT,        //   served / {cnt, 0, phase}
    // The save-state copy engine owns the CPU transaction port (its mux is
    // in the wrapper).  While it does, the HS3 port rails no longer describe
    // who is using the SDRAM, so the two scheduler terms that are DERIVED
    // from them are re-based on this bit:
    //   * the maintenance ACT/PRE pair walker is held off.  Its site-I
    //     forward lockout is the NOR ordinary-unit shadow (w_ord_ctr) and the
    //     accept-hold - both of which say "the CPU cannot need an SDRAM ACT
    //     for MNT_TAIL edges".  That is FALSE while the copy engine is
    //     injecting back-to-back units, and a pair's PRE would then close the
    //     bank under a live train.
    //   * the AREF free-window qualifier gains this bit: the copy engine has
    //     no fixed pin deadline (it waits for the engine to go idle before
    //     every unit), so an idle cycle during a copy IS a free window.
    // Low in every other run: both terms reduce to their old expressions.
    input  wire         i_SS_OWN,
    input  wire         i_CBR,            // 1-clk pulse: the BSC issued its own
                                          // CBR refresh on the pins (port-silent
                                          // spec-R2 activity, decoded by the top
                                          // level) - its TRAS+TPC lockout is a
                                          // guaranteed CPU-quiet window

    //------------------------------------------------------------------
    // D-bus serve faces (top level resolves the shared bus)
    //------------------------------------------------------------------
    output wire [31:0]  o_G_RDATA,        // CS3 + blit words
    output wire         o_G_RDATA_OE,
    output wire [15:0]  o_N_RDATA,        // CS0 (NOR window) halfwords
    output wire         o_N_RDATA_OE,

    //------------------------------------------------------------------
    // HPS ioctl download loader (u4 sub-stream from CV1k_ioctl)
    //------------------------------------------------------------------
    input  wire         i_LD_DOWNLOAD,
    input  wire         i_LD_WR,          // 1-cycle pulse per halfword
    input  wire [26:0]  i_LD_ADDR,        // even NOR byte address, rebased to 0
    input  wire [15:0]  i_LD_DATA,        // {odd,even} = the bus halfword
    output wire         o_LD_WAIT,        // FIFO nearly full (never at HPS pace)
    output wire         o_LD_BUSY,        // drain in flight (holds the CPU)

    // status
    output wire         o_INIT_DONE,
    // engine-quiet view for the save-state copy engine's injected write
    // units (CV1k_sscopy): the previous unit is fully retired when the
    // dispatch FSM is back at idle with an empty CPU queue and no serve
    // slot open.  PURELY OBSERVATIONAL - nothing inside this file reads it.
    output wire         o_ENG_IDLE,

    //------------------------------------------------------------------
    // module pins (pad tristate + SDRAM_CLK phase live in the wrapper/TB)
    //------------------------------------------------------------------
    output reg  [12:0]  o_S_A,            // A[12:11] double as chip DQM
    output reg  [1:0]   o_S_BA,
    output reg          o_S_nCS,
    output reg          o_S_nRAS,
    output reg          o_S_nCAS,
    output reg          o_S_nWE,
    output wire [1:0]   o_S_DQM,          // connector DQML/H (unrouted on 128MB)
    output reg          o_S_CKE,
    output reg  [15:0]  o_S_DQ_O,
    output reg          o_S_DQ_OE,
    input  wire [15:0]  i_S_DQ_I
);

assign o_S_DQM = o_S_A[12:11];            // the 128MB module routes DQM here

//----------------------------------------------------------------------------
// constants (c102 edges of 9.766 ns).  Guard counters use the load-then-
// count-down convention: a guard loaded to V at pad edge e first reads 0
// during cycle (e+V+1, e+V+2], so the earliest dependent pad edge is
// e+V+2.  Values below bake that in - the chip model's timing checkers
// re-prove every one on every sim run.
//----------------------------------------------------------------------------
`ifdef SYNTHESIS
localparam [20:0] INIT_WAIT = 21'd20480;  // ~200 us power-up wait
`else
localparam [20:0] INIT_WAIT = 21'd200;    // sim: the pump's proven short wait
`endif
localparam [9:0]  REF_INT   = 10'd256;    // AREF pair REQUEST pitch (2.5 us =
                                          // 3.05x the 8192-rows/64 ms demand).
                                          // Option A drought fix 2026-07-27:
                                          // dispatch stays window-capped in the
                                          // same proven-sound sites, so faster
                                          // requests only fill DEAD windows -
                                          // monotone: sweep = 8192 x max(2.5 us,
                                          // window pitch), never slower than the
                                          // old 720 (57.6 ms) shape.  Steady
                                          // sweep 20.5 ms; drought envelope =
                                          // L + sweep - L/10 (a CBR-only drought
                                          // dispatches 1 AREF/31.25 us): the
                                          // 35 ms boot loop measured 53.9 ms
                                          // < 64; breach needs ~48 ms of ZERO-
                                          // window idle (was ~7 ms headroom).
                                          // A second AREF per CBR window can
                                          // NOT fit (tRFC holds 7 edges vs the
                                          // measured detect+6 REQ; TAIL RULE
                                          // at ref_disp) - more drought supply
                                          // needs the PALL-decode window
                                          // extension (blitter_todo Part V).
localparam [3:0]  G_RAS     = 4'd4;       // ACT e -> PRE >= e+5  (48.8 ns)
localparam [2:0]  G_RP      = 3'd3;       // PRE e -> ACT/REF >= e+4 (chip gap
                                          //  >= 3 edges = 29.3 >= tRP 21)
localparam [3:0]  G_RFC     = 4'd6;       // REF0 pad edge u -> ACT pads >= u+7
                                          //  (chip gap 7 edges = 68.4 >= 63)
localparam [2:0]  G_RRD     = 3'd2;       // ACT -> ACT other bank
localparam [2:0]  G_RC      = 3'd6;       // ACT -> ACT same bank (>= 68 ns)
localparam [3:0]  G_WR      = 4'd3;       // WR beat1 pad -> PRE (tWR 14 ns)
localparam [6:0]  LD_THRESH = 7'd32;      // loader burst threshold (halfwords)
localparam [4:0]  W_ORD_NOR = 5'd18;      // refresh shadow after a NOR read REQ
localparam [4:0]  W_ORD_FGN = 5'd10;      // ... after a foreign (CS4/5/6) REQ

// Capture tap: beat b of a CAS padded at edge k is in dq_h during cycle
// (k+TAP+b, k+TAP+1+b].  Silicon: +4.0 at CL3 (was +3.0 at CL2; the
// eye-instrument qualification carries over - transport is
// CL-independent, phase untouched).  Sim: +3.0 - the stock jtframe
// model drives data one cycle earlier than the real chip (the known
// model/board beat shift the pump carried as cap_c; verified against
// the ROM head at bring-up).  ONE constant per target - no runtime
// ladder exists.
`ifdef SYNTHESIS
localparam integer CAP_TAP = 4;
`elsif BOARD_TAP
localparam integer CAP_TAP = 4;   // board-true sim: see the BOARD_TAP note
                                  // at the DQ capture below
`else
localparam integer CAP_TAP = 3;
`endif

//----------------------------------------------------------------------------
// DQ capture - the ONE sampling instant (tap +3.0, rise bank)
//----------------------------------------------------------------------------
wire [15:0] dq_h;
`ifdef SYNTHESIS
wire [15:0] dq_l_nc;
altddio_in #(
    .intended_device_family("Cyclone V"),
    .invert_input_clocks("OFF"),
    .lpm_type("altddio_in"),
    .power_up_high("OFF"),
    .width(16)
) u_dq_ddin (
    .datain   (i_S_DQ_I),
    .inclock  (i_CLK),
    .dataout_h(dq_h),
    .dataout_l(dq_l_nc),
    .aclr(1'b0), .aset(1'b0), .inclocken(1'b1)
);
`else
reg [15:0] ddin_h;
`ifdef BOARD_TAP
// Board-true transport (2026-07-28 collision hunt): the stock jtframe
// chip model drives DQ one cycle EARLIER than the real chip, and the
// stock sim tap (+2) compensates - which re-times the WHOLE serve path
// one cycle early vs silicon against the BSC's fixed capture deadline.
// BOARD_TAP restores silicon truth in sim: one extra register on the
// read path (= the chip's real drive instant) + CAP_TAP = 3 (the
// silicon capture constant), with every `ifndef SYNTHESIS oracle kept
// alive.  Every serve-margin bound in this file was trace-calibrated
// at the stock tap; a class that is sound by exactly one edge there is
// UNSOUND on the board - under BOARD_TAP such a class trips the
// pop-on-empty $fatal instead of silently serving foreign data.
reg [15:0] ddin_d;
always @(posedge i_CLK) begin
    ddin_d <= i_S_DQ_I;
    ddin_h <= ddin_d;
end
`else
always @(posedge i_CLK) ddin_h <= i_S_DQ_I;
`endif
assign dq_h = ddin_h;
`endif

//----------------------------------------------------------------------------
// CPU intake: area filter + held-field mirror (DE attribution)
//----------------------------------------------------------------------------
wire [2:0] cpu_area   = i_MEM_ADDR[28:26];
wire       cpu_is_cs3 = (cpu_area == 3'd3);
wire       cpu_is_cs0 = (cpu_area == 3'd0);
wire       cpu_take_r = !i_MEM_WR && (cpu_is_cs3 || cpu_is_cs0);   // reads served
wire       cpu_take_w =  i_MEM_WR && cpu_is_cs3 && !i_MEM_SADDR;   // writes banked
wire       cpu_take   = i_MEM_REQ && (cpu_take_r || cpu_take_w);
                        // CS0 writes + CS4/5/6 + SADDR: never queued

reg  h_wr, h_wmine, h_rmine;
always @(posedge i_CLK) begin
    if (!i_RST_n) begin
        h_wr <= 1'b0; h_wmine <= 1'b0; h_rmine <= 1'b0;
    end
    else if (i_MEM_REQ) begin
        h_wr    <= i_MEM_WR;
        h_wmine <= cpu_take_w;
        h_rmine <= cpu_take_r;
    end
end
// a write head's first push coincides with its REQ: attribute by the live
// fields under the pulse, the held mirror otherwise
wire eh_wpush = i_MEM_REQ ? cpu_take_w : (h_wr && h_wmine);
wire de_wpush = i_MEM_DE && eh_wpush;
wire de_rpop  = i_MEM_DE && !i_MEM_REQ && !h_wr && h_rmine;

wire flush = !i_CPU_RST_n;                // R10 (covers RESETM downloads)

//----------------------------------------------------------------------------
// CPU unit queue (ring of 4) + blit pending slot
//----------------------------------------------------------------------------
reg        cq_wr   [0:3];
reg        cq_nor  [0:3];
reg        cq_nline[0:3];
reg        cq_burst[0:3];
reg [28:0] cq_addr [0:3];
reg [4:0]  cq_len  [0:3];
reg [3:0]  cq_strb [0:3];
reg [4:0]  cq_wcnt [0:3];                 // write beats pushed for this unit
reg        cq_wfin [0:3];                 // push stream closed (next REQ seen)
reg [1:0]  cq_wp, cq_rp;
reg [2:0]  cq_n;
reg [1:0]  cq_lw;                         // slot of the newest write unit
reg        cq_lwv;

reg        bq_v;
reg [28:0] bq_addr;
reg [4:0]  bq_len;

wire cq_empty = (cq_n == 3'd0);

reg  eng_take_c, eng_take_b;              // engine dispatch strobes (registered)

always @(posedge i_CLK) begin
    if (!i_RST_n || flush) begin
        cq_wp <= 2'd0; cq_rp <= 2'd0; cq_n <= 3'd0;
        cq_lwv <= 1'b0; cq_lw <= 2'd0;
        bq_v <= 1'b0;
    end
    else begin
        // a new REQ closes the previous write unit's push stream; a push
        // NOT under a REQ counts into it
        if (i_MEM_REQ && cq_lwv) begin
            cq_wfin[cq_lw] <= 1'b1;
            cq_lwv <= 1'b0;
        end
        if (de_wpush && cq_lwv && !i_MEM_REQ)
            cq_wcnt[cq_lw] <= cq_wcnt[cq_lw] + 5'd1;

        if (cpu_take) begin
            cq_wr   [cq_wp] <= cpu_take_w;
            cq_nor  [cq_wp] <= cpu_is_cs0;
            cq_nline[cq_wp] <= i_MEM_BURST && cpu_is_cs0;
            cq_burst[cq_wp] <= i_MEM_BURST && (i_MEM_LEN == 5'd4) && cpu_is_cs3;
            cq_addr [cq_wp] <= i_MEM_ADDR;
            cq_len  [cq_wp] <= (i_MEM_LEN == 5'd0) ? 5'd1 : i_MEM_LEN;
            cq_strb [cq_wp] <= cpu_take_w ? i_MEM_WSTRB : 4'hF;
            cq_wcnt [cq_wp] <= (cpu_take_w && i_MEM_DE) ? 5'd1 : 5'd0;
            cq_wfin [cq_wp] <= !cpu_take_w;
            if (cpu_take_w) begin
                cq_lw  <= cq_wp;
                cq_lwv <= 1'b1;
            end
            cq_wp <= cq_wp + 2'd1;
        end
        if (eng_take_c) cq_rp <= cq_rp + 2'd1;
        cq_n <= cq_n + (cpu_take ? 3'd1 : 3'd0) - (eng_take_c ? 3'd1 : 3'd0);

        if (i_BF_REQ) begin
            bq_v    <= 1'b1;
            bq_addr <= i_BF_ADDR;
            bq_len  <= (i_BF_LEN == 5'd0) ? 5'd16 : i_BF_LEN;
        end
        else if (eng_take_b) bq_v <= 1'b0;
    end
end

`ifndef SYNTHESIS
// --- phantom-fetch forensics ring: last 1024 CPU-port events, dumped on
// the CS0-wrap fatal.  Tags: 1=REQ {wr,burst,saddr,len,addr}, 2=served
// read beat (o_G_RDATA under OE), 3=DE write-data beat.  fr_cyc stamps
// every event so drain-vs-refill pairs line up.
reg [63:0] fr_ring [0:1023];
reg [9:0]  fr_wp  = 10'd0;
reg [31:0] fr_cyc = 32'd0;
always @(posedge i_CLK) begin
    fr_cyc <= fr_cyc + 32'd1;
    if (i_MEM_REQ) begin
        fr_ring[fr_wp] <= {2'd1, i_MEM_WR, i_MEM_BURST, i_MEM_SADDR,
                           i_MEM_LEN, fr_cyc[24:0], i_MEM_ADDR};
        fr_wp <= fr_wp + 10'd1;
    end
    else if (o_G_RDATA_OE) begin
        fr_ring[fr_wp] <= {2'd2, fr_cyc[29:0], o_G_RDATA};
        fr_wp <= fr_wp + 10'd1;
    end
    else if (eh_wpush) begin
        fr_ring[fr_wp] <= {2'd3, fr_cyc[29:0], i_MEM_WDATA};
        fr_wp <= fr_wp + 10'd1;
    end
end
task fr_dump;
    integer fi;
    reg [63:0] fe;
    begin
        $display("[fr] ---- CPU-port forensics ring (oldest first) ----");
        for (fi = 0; fi < 1024; fi = fi + 1) begin
            fe = fr_ring[(fr_wp + fi[9:0]) & 10'h3FF];
            case (fe[63:62])
                2'd1: $display("[fr] c=%07x REQ  %s%s%s len=%0d addr=%08x",
                               fe[53:29], fe[61] ? "WR" : "RD",
                               fe[60] ? " BURST" : "", fe[59] ? " SADDR" : "",
                               fe[58:54], {3'd0, fe[28:0]});
                2'd2: $display("[fr] c=%07x RDAT %08x", fe[61:32], fe[31:0]);
                2'd3: $display("[fr] c=%07x WDAT %08x", fe[61:32], fe[31:0]);
                default: ;
            endcase
        end
        $display("[fr] ---- end ring ----");
    end
endtask

reg        eo_q;
reg [28:0] eo_addr_q;
reg        eo_wr_q;
reg [1:0]  eo_arm;
always @(posedge i_CLK) begin
    if (!i_RST_n || flush) eo_arm <= 2'd0;
    else if (eo_arm != 2'd3) eo_arm <= eo_arm + 2'd1;
    eo_q      <= i_MEM_EREQ && i_RST_n && !flush;
    eo_addr_q <= i_MEM_EADDR;
    eo_wr_q   <= i_MEM_EWR;
end

always @(posedge i_CLK) if (i_RST_n && !flush) begin
    if (cq_n > 3'd4)
        $fatal(2, "[CV1k_sdram] CPU unit queue overflow t=%0t", $time);
    if (i_BF_REQ && bq_v)
        $fatal(2, "[CV1k_sdram] blit REQ while one pending t=%0t", $time);
    if (i_MEM_REQ && i_MEM_WR && i_MEM_SADDR && cpu_is_cs3)
        $fatal(2, "[CV1k_sdram] SADDR DMAC write to SDRAM - WDATA is not sourced t=%0t", $time);
    // EREQ contract (Step A): EREQ sampled at edge E <=> REQ high during
    // [E,E+1), fields matching.  Armed a few cycles clear of reset/flush
    // (the R10 window may tear a pairing at the boundary).
    if (eo_arm == 2'd3) begin
        if (eo_q && !i_MEM_REQ)
            $fatal(2, "[CV1k_sdram] EREQ announced but no REQ followed t=%0t", $time);
        if (eo_q && (i_MEM_ADDR != eo_addr_q || i_MEM_WR != eo_wr_q))
            $fatal(2, "[CV1k_sdram] EREQ field mismatch: addr=%08x/%08x wr=%b/%b t=%0t",
                   {3'd0, i_MEM_ADDR}, {3'd0, eo_addr_q}, i_MEM_WR, eo_wr_q, $time);
        if (i_MEM_REQ && !eo_q)
            $fatal(2, "[CV1k_sdram] REQ without EREQ announce: addr=%08x wr=%b len=%0d burst=%b saddr=%b (EREQ now=%b eaddr=%08x ewr=%b) t=%0t",
                   {3'd0, i_MEM_ADDR}, i_MEM_WR, i_MEM_LEN, i_MEM_BURST, i_MEM_SADDR,
                   i_MEM_EREQ, {3'd0, i_MEM_EADDR}, i_MEM_EWR, $time);
    end
    if (i_MEM_REQ && !i_BACK_n)
        $display("[CV1k_sdram] WARNING: CPU REQ during a blit tenure t=%0t", $time);
    // NOR multi-beat units are served linearly from the aligned container;
    // a 16-byte BURST with a non-line-aligned critical word would wrap
    // (p.110) and needs the wrap walk - fatal until observed and handled
    if (i_MEM_REQ && cpu_take_r && cpu_is_cs0 && i_MEM_BURST)
        $display("[CV1k_sdram] NOTE: CS0 cacheable fill addr=%08x len=%0d crit=%0d t=%0t",
                 {3'd0, i_MEM_ADDR}, i_MEM_LEN, i_MEM_ADDR[3:1], $time);
    // a wrapped critical word is SERVED (op_nline walk above) - espgal2's
    // NULL-list deref at 0c06266e reads 0x1c through P0 on real hardware
    // too (MAME-confirmed, docs/espgal2_sim_restart_divergence.md), so this
    // is legal traffic and not a fault
    if (i_MEM_REQ && cpu_take_r && cpu_is_cs0 && i_MEM_BURST
        && (i_MEM_LEN > 5'd2) && (i_MEM_ADDR[3:1] != 3'd0))
        $display("[CV1k_sdram] NOTE: CS0 wrapped-crit fill addr=%08x len=%0d crit=%0d t=%0t",
                 {3'd0, i_MEM_ADDR}, i_MEM_LEN, i_MEM_ADDR[3:1], $time);
end
`endif

// head view (CPU queue)
wire        hd_v     = !cq_empty;
wire        hd_wr    = cq_wr   [cq_rp];
wire        hd_nor   = cq_nor  [cq_rp];
wire        hd_nline = cq_nline[cq_rp];
wire        hd_burst = cq_burst[cq_rp];
`ifdef CV1K_RDW_HOSTILE
//tb-only ADVERSARIAL silicon model (never synthesized): cq_addr is the ONE
//pump array the fitter turns into a real RAM (altsyncram cq_addr_rtl_0,
//mixed-port RDW = DONT_CARE in the map tables - the sibling cq_* arrays
//become registers).  A push while cq_wp == cq_rp (push-to-empty, constant
//in normal traffic; push-to-full is barred by flow control) makes the
//combinational head read DONT_CARE on silicon.  Serve an inverted address
//on exactly those cycles: hd_v is registered 0 through the collision
//cycle and every hd_addr consumer is gated by disp_c = hd_v && ... - if
//that claim is total, no trace moves.
wire        cq_col   = cpu_take && (cq_wp == cq_rp);
wire [28:0] hd_addr  = cq_col ? ~cq_addr[cq_rp] : cq_addr[cq_rp];
`ifndef SYNTHESIS
longint unsigned cq_col_cnt;
always @(posedge i_CLK) if (cq_col) cq_col_cnt <= cq_col_cnt + 1;
final $display("[rdwc] %m cq_addr head collisions=%0d", cq_col_cnt);
`endif
`else
wire [28:0] hd_addr  = cq_addr [cq_rp];
`endif
wire [4:0]  hd_len   = cq_len  [cq_rp];
wire [3:0]  hd_strb  = cq_strb [cq_rp];

//----------------------------------------------------------------------------
// write-data FIFO (early pushes, REQ-ordered drain)
//----------------------------------------------------------------------------
wire        wd_pop_c;                     // comb: consumed at the WR CAS slot
wire [31:0] wd_head;
wire        wd_valid;
cv1s_fifo #(.W(32), .D(16)) u_wdf (
    .i_CLK(i_CLK), .i_RST_n(i_RST_n), .i_FLUSH(flush),
    .i_PUSH(de_wpush), .i_DATA(i_MEM_WDATA),
    .i_POP(wd_pop_c),
    .o_HEAD(wd_head), .o_VALID(wd_valid), .o_CNT()
);

//----------------------------------------------------------------------------
// read FIFO + serve slot (one read unit on the bus at a time; OE covers
// head-valid through the last pop)
//----------------------------------------------------------------------------
wire        rdf_push_c;
wire [31:0] rdf_din_c;
wire [31:0] rdf_head;
wire        rdf_valid;
wire [5:0]  rdf_cnt;
wire        rdf_pop = de_rpop | i_BF_DE;
cv1s_fifo #(.W(32), .D(32)) u_rdf (
    .i_CLK(i_CLK), .i_RST_n(i_RST_n), .i_FLUSH(flush),
    .i_PUSH(rdf_push_c), .i_DATA(rdf_din_c),
    .i_POP(rdf_pop),
    .o_HEAD(rdf_head), .o_VALID(rdf_valid), .o_CNT(rdf_cnt)
);

reg        sv_active;
reg        sv_nor;
reg [4:0]  sv_pops;
reg        sv_load;                       // engine pulse at read dispatch
reg [4:0]  sv_load_len;
reg        sv_load_nor;

always @(posedge i_CLK) begin
    if (!i_RST_n || flush) begin
        sv_active <= 1'b0; sv_nor <= 1'b0; sv_pops <= 5'd0;
    end
    else if (sv_load) begin
        sv_active <= 1'b1;
        sv_nor    <= sv_load_nor;
        sv_pops   <= sv_load_len;
    end
    else if (rdf_pop) begin
        sv_pops <= sv_pops - 5'd1;
        if (sv_pops == 5'd1) sv_active <= 1'b0;
    end
end

`ifndef SYNTHESIS
always @(posedge i_CLK) if (i_RST_n && !flush) begin
    if (rdf_pop && !rdf_valid && !rdf_push_c)
        $display("[CV1k_sdram] POP-ON-EMPTY CONTEXT: de_rpop=%b bf_de=%b cnt=%0d sv_active=%b sv_nor=%b sv_pops=%0d sv_load=%b sv_load_len=%0d t=%0t",
                 de_rpop, i_BF_DE, rdf_cnt, sv_active, sv_nor, sv_pops, sv_load, sv_load_len, $time);
    if (rdf_pop && !sv_active)
        $fatal(2, "[CV1k_sdram] DE pop with no serve slot t=%0t", $time);
    if (de_rpop && i_BF_DE)
        $fatal(2, "[CV1k_sdram] CPU and blit DE on one edge t=%0t", $time);
end
`endif

//----------------------------------------------------------------------------
// H8B SR-literal victim watch, v3 (SYNTHESIZABLE board instrument).  Two
// static literal lines from ibara's crash loop are watched:
//   line 0: phys 0x0C04A0D0, beat phase 1 (0x0C04A0D4) = 0x40000000
//           (mov.l @(0C04A0D4),r0 ; ldc r0,SR - per-frame helper)
//   line 1: phys 0x0C002A70, beat phase 3 (0x0C002A7C) = 0x50000000
//           (mov.l @(0C002A7C),r1 ; or r1,r0 ; ldc r0,SR - critical-
//           section enter helper at 0c002a44)
// Any CPU read unit covering a watched line gets its literal beat compared
// as it is SERVED.  v3 compares o_G_RDATA - the exact net the BSC samples,
// INCLUDING the empty-FIFO early-serve/absorb bypass ({hi_hold, dq_h}) -
// so the pop-on-empty stale-head hole of v2 is closed: whatever word the
// CPU consumes is the word compared.  srl_ebyp records whether a tripping
// beat came through the bypass arm (memory-side decode gold).  A hit means
// the memory side delivered the corruption (SignalTap anchors on
// srl_trig); the game wedging while this NEVER fires proves the
// corruption arises INSIDE the CPU - the silicon bisect between the pump
// domain and HS3.  Wrap fills walk the beat phase mod 4 from the unit's
// start address (critical-word-first).  Pure observer: no term feeds any
// decision cone.
//----------------------------------------------------------------------------
reg        srl_arm;                       // serving a watched line
reg        srl_line;                      // which line is armed (0/1 above)
reg [1:0]  srl_ph;                        // addr[3:2] of the NEXT CPU pop
reg        srl_trig /*verilator public_flat_rd*/;   // sticky since reset
reg [15:0] srl_cnt;                       // bad-beat events
reg [31:0] srl_got;                       // first/last bad word as served
reg [1:0]  srl_phat;                      // phase position of the bad beat
reg        srl_lat;                       // line of the bad beat
reg        srl_ebyp;                      // bad beat served by the empty bypass
`ifndef SYNTHESIS
longint unsigned srl_units /*verilator public_flat_rd*/;  // sim: arms seen
`endif

wire srl_hit0 = op_addr[28:4] == 25'h0C04A0D;
wire srl_hit1 = op_addr[28:4] == 25'h0C002A7;

always @(posedge i_CLK) begin
    if (!i_RST_n) begin
        srl_arm <= 1'b0; srl_line <= 1'b0; srl_ph <= 2'd0;
        srl_trig <= 1'b0; srl_cnt <= 16'd0;
        srl_got <= 32'd0; srl_phat <= 2'd0;
        srl_lat <= 1'b0; srl_ebyp <= 1'b0;
    end
    else begin
        if (sv_load && eng_take_c && !op_wr) begin
            srl_arm  <= !op_nor && (srl_hit0 || srl_hit1);
            srl_line <= srl_hit1;
            srl_ph   <= op_addr[3:2];
`ifndef SYNTHESIS
            if (!op_nor && (srl_hit0 || srl_hit1)) begin
                srl_units <= srl_units + 1;
                $display("[srl] ARM #%0d line=%0d start_ph=%0d len=%0d t=%0t",
                         srl_units + 1, srl_hit1, op_addr[3:2], sv_load_len, $time);
            end
`endif
        end
        else if (srl_arm && de_rpop) begin
            if (srl_line ? (srl_ph == 2'd3 && o_G_RDATA != 32'h5000_0000)
                         : (srl_ph == 2'd1 && o_G_RDATA != 32'h4000_0000)) begin
                srl_trig <= 1'b1;
                srl_cnt  <= srl_cnt + 16'd1;
                srl_got  <= o_G_RDATA;
                srl_phat <= srl_ph;
                srl_lat  <= srl_line;
                srl_ebyp <= !rdf_valid;
`ifndef SYNTHESIS
                $display("[srl] TRIP #%0d line=%0d got=%08x ph=%0d ebyp=%0d t=%0t",
                         srl_cnt + 1, srl_line, o_G_RDATA, srl_ph, !rdf_valid, $time);
`endif
            end
            srl_ph <= srl_ph + 2'd1;      // wrap-burst beat walk
            if (sv_pops == 5'd1) srl_arm <= 1'b0;
        end
    end
end

assign o_SRL_TRIG = srl_trig;
assign o_SRL_GOT  = srl_got;
// panel L5 after a trip: NNNN000X - count[15:0], 12 zero bits, then
// X = {ebyp, line, phase[1:0]}.  Old v2 line-0 trips read 0x...1 as before;
// line-1 trips read 0x...7; bit 3 set = the beat came through the bypass.
assign o_SRL_CNT  = {srl_cnt, 12'd0, srl_ebyp, srl_lat, srl_phat};

//----------------------------------------------------------------------------
// loader ingress: halfword strobes -> FIFO (hps_io WIDE=1 delivers the
// {odd,even} bus halfword ready-made; the byte-pairing hold registers
// and the lone-even-byte masked tail of the byte-stream era are gone -
// a 16-bit stream cannot end mid-halfword)
//----------------------------------------------------------------------------
reg  [26:0] ld_next;                      // sequence oracle only
reg  [20:0] ld_f;                         // halfword addr of the FIFO head

wire        ldf_pop_c;                    // comb, from the engine
wire [15:0] ldf_head;
wire        ldf_valid;
wire [6:0]  ldf_cnt;

cv1s_fifo #(.W(16), .D(64)) u_ldf (
    .i_CLK(i_CLK), .i_RST_n(i_RST_n), .i_FLUSH(1'b0),
    .i_PUSH(i_LD_WR),
    .i_DATA(i_LD_DATA),
    .i_POP(ldf_pop_c),
    .o_HEAD(ldf_head), .o_VALID(ldf_valid), .o_CNT(ldf_cnt)
);

assign o_LD_WAIT = (ldf_cnt >= 7'd60);
assign o_LD_BUSY = ldf_valid || i_LD_DOWNLOAD;

// stream fully delivered into the FIFO
wire ld_flush_cond = !i_LD_DOWNLOAD && ldf_valid;

always @(posedge i_CLK) begin
    if (!i_RST_n) ld_next <= 27'd0;
    else if (i_LD_WR) begin
        ld_next <= i_LD_ADDR + 27'd2;
`ifndef SYNTHESIS
        if (i_LD_ADDR[0])
            $fatal(2, "[CV1k_sdram] loader halfword at odd address %07x t=%0t",
                   i_LD_ADDR, $time);
        if ((i_LD_ADDR != 27'd0) && (i_LD_ADDR != ld_next))
            $fatal(2, "[CV1k_sdram] loader stream not sequential (%07x exp %07x) t=%0t",
                   i_LD_ADDR, ld_next, $time);
`endif
    end
end

//----------------------------------------------------------------------------
// refresh pacing + window qualifiers
//----------------------------------------------------------------------------
// OSD refresh-pacing preset (2026-08-04, JEDEC-multiple ladder m = {0.32,
// 1.0, 1.5, 2.0, 4.0}; docs/refresh_scheduler_osd_round.md).  All five map
// to EXACT c102 cycle counts (JEDEC x1 = 7.8125 us pair pitch = 800
// cycles at 102.4 MHz); MNT_INT scales by the same m.  Quasi-static OSD
// input: 2-FF sync, then a registered value mux.  A mid-flight change
// costs at most one odd-length interval (the ref_ctr compare is >=, the
// walker tick reloads at wrap) - launch soundness is window/hold-class
// gated downstream, never pitch-gated.  Default (3'd0) reproduces the
// REF_INT/MNT_INT constants bit-exactly: datum byte-identical.  Values
// above 3'd0 exceed JEDEC tREF and rely on real silicon retention margin;
// each entered the OSD list only after a deep +refage run (bound m*64ms).
reg [2:0]  rp_s = 3'd0, rp_q = 3'd0;
reg [11:0] ref_int_q = 12'd256, mnt_int_q = 12'd320;
always @(posedge i_CLK) begin
    rp_s <= i_REF_PACE;  rp_q <= rp_s;
    case (rp_q)
        3'd1:    begin ref_int_q <= 12'd800;  mnt_int_q <= 12'd1000; end
        3'd2:    begin ref_int_q <= 12'd1200; mnt_int_q <= 12'd1500; end
        3'd3:    begin ref_int_q <= 12'd1600; mnt_int_q <= 12'd2000; end
        3'd4:    begin ref_int_q <= 12'd3200; mnt_int_q <= 12'd4000; end
        default: begin ref_int_q <= 12'd256;   // == REF_INT (m = 0.32)
                       mnt_int_q <= 12'd320; end // == MNT_INT
    endcase
end

reg [11:0] ref_ctr;
reg [12:0] ref_due;                       // pairs behind demand.  Droughts are
                                          // NORMAL (a cache-flush sweep is a
                                          // ~300 us pure-CS3 stretch with no
                                          // safe window; the 64 ms row budget
                                          // absorbs it) - the deficit simply
                                          // waits for the next shadow, where
                                          // catch-up runs ~20x faster than
                                          // demand.  Cap = half a full pass.
reg        ref_dec;                       // engine pulse: pair issued
reg        init_done;
assign o_INIT_DONE = init_done;

always @(posedge i_CLK) begin
    if (!i_RST_n) begin
        ref_ctr <= 12'd0; ref_due <= 13'd0;
    end
    else if (init_done) begin
        if (ref_ctr >= ref_int_q - 12'd1) begin
            ref_ctr <= 12'd0;
            if (!ref_dec && ref_due != 13'd4095) ref_due <= ref_due + 13'd1;
        end
        else begin
            ref_ctr <= ref_ctr + 12'd1;
            if (ref_dec && ref_due != 13'd0) ref_due <= ref_due - 13'd1;
        end
    end
end
wire ref_pend  = (ref_due != 13'd0);
// NO blind/emergency arm exists (pump parity): every launch class below is
// deterministically collision-free.  A workload with no windows at all
// (an IRQ-disabled sim wedge - no target equivalent) simply accumulates
// deficit; the TB's +refage oracle reports it honestly, and real-workload
// sufficiency is the acceptance (the pump shipped on the same envelope
// with LESS supply - it lacked the CBR piggyback class).

// ordinary-unit shadow: bounded window after a REQ whose unit keeps the
// SDRAM quiet (foreign areas immediately; a NOR read after its fetch has
// closed - ref launch additionally requires the engine idle)
reg [4:0] w_ord_ctr;
always @(posedge i_CLK) begin
    if (!i_RST_n) w_ord_ctr <= 5'd0;
    else if (i_MEM_REQ)
        w_ord_ctr <= (cpu_take_r && cpu_is_cs0) ? W_ORD_NOR :
                     (cpu_is_cs3)               ? 5'd0      : W_ORD_FGN;
    else if (i_BF_REQ)          w_ord_ctr <= 5'd0;
    else if (w_ord_ctr != 5'd0) w_ord_ctr <= w_ord_ctr - 5'd1;
end

// (An op-close refresh site was tried and REMOVED: in accept-phase-
// tight back-to-back streams the CPU's REQ->capture is as short as 8
// edges and the next accept lands 14 edges after the previous one - an
// AREF pair launched at a CS3 close misses the following read's ACT by
// 1-2 edges.
// Pure-CS3 stretches are bracketed by CS0/foreign traffic or covered by
// the CBR piggyback class below - refresh waits for those.)

// CBR piggyback: the BSC's own refresh stalls the CPU for TRAS+TPC CKIO
// after its REF command (E_REF_LOCK) plus re-dispatch - with MCR 0x543C
// that is >= 12 edges to the earliest colliding ACT-need, and our pair
// is ready +11 after the detect.  This is the load-bearing class for
// CS3-only regimes (vsync-wait polls, cache-flush sweeps): the BSC runs
// its CBR timer through them by design.  2048 CBRs/64 ms buy ~26% of
// demand directly; the rest rides the traffic shadows.
reg [2:0] cbr_ctr;
always @(posedge i_CLK) begin
    if (!i_RST_n)            cbr_ctr <= 3'd0;
    else if (i_CBR)          cbr_ctr <= 3'd4;
    else if (cbr_ctr != 3'd0) cbr_ctr <= cbr_ctr - 3'd1;
end

// Row-pair walker: walks the USED footprint (banks 0-3 work-RAM rows
// 0x000-0x7FF + bank 0 NOR rows 0x1000-0x17FF = 10240 bank-rows / 64 ms)
// with plain ACT+PRE pairs, one per MNT_INT cycles, on window classes
// that carry a real FORWARD lockout (CBR/w_ord shadows) or where the CPU
// is provably absent (reset/download holds).
//
// A QUIET-IDLE site class (fire after N request-free cycles) was tried
// and REMOVED 2026-07-27: "has been idle" carries ZERO forward guarantee
// - the +noirq1 anchor corpus produced the counterexample at 45.697 ms
// (pair ACT bank 0 at quiet_ctr==32, cached loop popped a bank-0 read
// TWO edges later, g_rc held its ACT 6 edges past the BSC deadline ->
// read-FIFO pop-on-empty).  The 2-entry hot-bank history cannot exclude
// this: a cache exit can first-touch any bank.
//
// DROUGHT POLICY (Option A, 2026-07-27): cached-idle stretches are
// covered ONLY by the CBR piggyback windows, which fit exactly ONE AREF
// each (see the header and the TAIL RULE at ref_disp: the post-refresh
// CPU REQ was MEASURED at detect+6, so only the detect+1 launch edge is
// sound) - the drought lever is therefore the AREF ENTERING age, i.e.
// the REF_INT pacing, not window scheduling.  Walker pairs were
// evaluated and rejected as the drought carrier: a pair's bank releases
// 9 edges after its ACT (vs the +1..2-edge serve absorb - any-bank pairs
// are NOT provable in this window), and pairs credit pointer-ordered
// bank-rows vs the AREF's 4 counter-ordered ones - mixing pointer order
// into a counter-ordered steady state ADDS the two ages instead of
// taking the min.  This walker stays what it always was: a cold-bank
// footprint supplement.
// 2026-07-29 REWORK (vec_0 counterexample, t=3.748s deterministic both
// MiSTer lanes): the CBR piggyback pair class was UNSOUND - its ">= 12
// edges to the earliest colliding ACT-need" budget contradicted the
// MEASURED detect+6 post-refresh REQ recorded in the AREF tail rule
// above.  A ~100us NAND-DMA single-bank phase flushed the 2-entry hot
// history, the cache exit first-touched bank 1 at detect+6 inside a
// fresh pair's tRC shadow, and the fill missed its fixed deadline
// (read-FIFO pop-on-empty; on silicon a foreign 16-byte line in the
// fill - ibara's roaming line-aligned corruption).  Doctrine now
// uniform: pairs run ONLY under real forward lockouts -
//   I  reset/download holds and NOR ordinary-unit shadows with >= the
//      pair tail (11 edges) remaining,
//   A  inside a read train with >= 8 beats left (the consumer's own
//      fixed pin schedule covers the tail; never the train's bank,
//      DQM-safe rows only - blit_fetch is a fixed-instant consumer
//      too, its CL pipeline runs open-loop from its own read issue),
//   D  an owned bus steal: the pump raises its own BREQ, the wrapper
//      masks the blitter's grant while o_MNT_OWN holds, and pairs run
//      with provably no fixed-deadline consumer on the pins - the
//      universal carrier for CPU-only phases (vec_0's 130 ms P2 init
//      aged bank-0 rows past 64 ms with opportunistic sites alone).
// The hot-bank history and the CBR/foreign-shadow pair sites are
// retired.  A saturating debt counter carries demand across droughts
// and arms the steal at MB_ARM.
localparam [8:0] MNT_INT  = 9'd320;   // 2x footprint-demand headroom
localparam [4:0] MNT_TAIL = 5'd12;    // ACT -> bank release, worst edges
                                      // (+1 2026-07-31: consumer ACT
                                      // deadline moved to the REQ edge)
reg [11:0] mnt_tick;
reg [4:0]  mnt_debt;                  // accrued pair demand (saturating)
reg [1:0]  mnt_bank;
reg [12:0] mnt_row;
always @(posedge i_CLK) begin
    if (!i_RST_n) begin
        mnt_tick <= {3'd0, MNT_INT};      // reset to the m=0.32 default;
                                          // mnt_int_q takes over at wrap
        mnt_debt <= 5'd0;
    end
    else begin
        mnt_tick <= (mnt_tick == 12'd0) ? mnt_int_q : mnt_tick - 12'd1;
        case ({(mnt_tick == 12'd0) && (mnt_debt != 5'd31), mnt_fire})
            2'b10:   mnt_debt <= mnt_debt + 5'd1;
            2'b01:   mnt_debt <= mnt_debt - 5'd1;
            default: ;
        endcase
    end
end
reg        mnt_open;                      // side-arm pair: row open
reg [1:0]  mnt_pba;
reg [2:0]  mnt_cnt;                       // tRAS countdown to the PRE
// Site classes - each carries a FORWARD lockout covering the pair's
// bank release (MNT_TAIL edges from the ACT).  The walk pointer never
// skips (skipped rows would rot): an unhostable position simply waits
// for a site that can host its bank.
wire mnt_any   = flush || (o_LD_BUSY && cq_empty);
wire mnt_want  = init_done && (mnt_debt != 5'd0) && !mnt_open
               && (g_rc[mnt_bank] == 3'd0) && !i_SS_OWN;
// site I - E_IDLE under a hold (download/flush) or a NOR ordinary-unit
// shadow with at least the pair tail remaining (foreign shadows are
// W_ORD_FGN=10 < MNT_TAIL and can no longer host)
wire mnt_siteI = (est == E_IDLE) && act_ok
               && (mnt_any || (w_ord_ctr >= MNT_TAIL) || hold_rdy)
               && cq_empty && !bq_v
               && !i_MEM_REQ && !i_BF_REQ
               && !ref_disp && !ldf_valid;
// _f (free-arm-only) twins for the fd_e veto cone: EREQ is provably LOW
// whenever hold_rdy is high (hold visibility precedes launch-enable by one
// verified edge, and the release block clears hold_rdy on the drop edge
// itself), so fd_e can never coincide with a hold-armed launch - the
// hold_rdy input may be factored OUT of fd_e_ok's !ref_disp/!mnt_fire
// terms without behavior change (datum byte-identical gate; fit-only:
// keeps the accept->pad cone at its pre-hold depth)
wire mnt_siteI_f = (est == E_IDLE) && act_ok
               && (mnt_any || (w_ord_ctr >= MNT_TAIL))
               && cq_empty && !bq_v
               && !i_MEM_REQ && !i_BF_REQ
               && !ref_disp_f && !ldf_valid;
// site A - inside a read train (blit or NOR fill) with >= 8 beats left:
// the consumer's own fixed pin schedule (blit CL pipeline / BSC one-
// outstanding) covers the pair tail; never the train's bank, and only
// rows with A[12:11]==00 (A[12:11] double as chip DQM - a NOR-row ACT
// mid-train would mask a read beat two cycles later)
wire mnt_siteA = tr_unit && (cas_ph == 2'd1) && !op_wr
               && (op_left >= 5'd9) && (mnt_bank != op_ba)
               && (mnt_row[12:11] == 2'b00) && act_ok;
// site D - owned bus steal (o_MNT_OWN): the pump holds its own BREQ,
// the BSC is off the pins by protocol and the blitter's grant is masked
// by the wrapper, so no fixed-deadline consumer exists until release -
// the universal drought carrier (CPU-only phases have no other sites)
wire mnt_siteD = o_MNT_OWN && (est == E_IDLE) && act_ok
               && i_BLIT_BREQ_n
               && !ref_disp && !disp_c && !disp_ld && !ldf_valid;
wire mnt_fire  = mnt_want && (mnt_siteI || mnt_siteA || mnt_siteD);
wire mnt_fire_f = mnt_want && (mnt_siteI_f || mnt_siteA || mnt_siteD);

// steal FSM: arm at debt >= 8, acquire when granted while the blitter
// is not requesting (a blit-owned tenure hands off to us at its BREQ
// release - our request already holds BACK low), release only with the
// pair closed; a blit request mid-steal preempts at the next close
localparam [4:0] MB_ARM = 5'd24;  // ~75 us behind the walker sweep
localparam USE_STEAL = 1'b0;      // 2026-08-02: steal FSM fenced OFF - the
                                  // hold-class carrier below replaces site
                                  // D (kept one round as A/B fallback; the
                                  // arm below is the only live gate)
// ref arm 2048 = ~15.6 ms AREF deficit - the 64 ms row budget has
// wide margin; eager steals only maximize timing drift for nothing
reg       mb_hold;
reg [3:0] mb_req_age;                 // edges mb_hold continuously high
reg [3:0] mb_gr_age;                  // consecutive edges BACK low & blit idle
always @(posedge i_CLK) begin
    if (!i_RST_n) begin
        mb_hold   <= 1'b0;
        o_MNT_OWN <= 1'b0;
        mb_req_age<= 4'd0;
        mb_gr_age <= 4'd0;
    end
    else begin
        mb_req_age <= !mb_hold                      ? 4'd0 :
                      (mb_req_age == 4'd15)         ? 4'd15 : mb_req_age + 4'd1;
        mb_gr_age  <= (i_BACK_n || !i_BLIT_BREQ_n)  ? 4'd0 :
                      (mb_gr_age == 4'd15)          ? 4'd15 : mb_gr_age + 4'd1;
        if (USE_STEAL && !mb_hold && !o_MNT_OWN && init_done && !flush
            && ((mnt_debt >= MB_ARM) || (ref_due >= 13'd2048)))
            mb_hold <= 1'b1;
        if (mb_hold && !o_MNT_OWN
            && (mnt_debt == 5'd0) && (ref_due < 13'd1024)) mb_hold <= 1'b0;
        // AGED acquire (the 295.78 ms race): a grant is claimed only when
        // BACK has been stably low with the blitter idle for >= 6 edges
        // AND our request has been held past the BSC's 2FF+CEN sync
        // (>= 10 edges) - then bus_rel is provably captive to OUR request
        // (it re-evaluates !brq every BUS_PCEN; brq has been 1 throughout)
        // and cannot rise until we release.  A raw back_q level check
        // acquired the DYING edge of the blit's grant one edge before
        // BACK rose - AREF under CPU tenure - fill ACT held by tRFC -
        // fixed-capture miss.
        if (mb_hold && !o_MNT_OWN
            && (mb_req_age >= 4'd10) && (mb_gr_age >= 4'd6))
            o_MNT_OWN <= 1'b1;
        if (o_MNT_OWN && !mnt_open
            && (((mnt_debt == 5'd0) && (ref_due < 13'd1024))
                || !i_BLIT_BREQ_n || flush)) begin
            o_MNT_OWN <= 1'b0;
            mb_hold   <= 1'b0;
        end
    end
end
assign o_MNT_BREQ_n = ~mb_hold;

//----------------------------------------------------------------------------
// hold-class drought carrier (deferred-accept refresh, 2026-08-02;
// docs/hs3_mem_hold_request.md + docs/refresh_scheduler_osd_round.md A0).
// o_MEM_HOLD is a third source for the BSC front-end's valid-but-not-ready
// wait class (port guide S2: every SDRAM deadline anchors at the ACCEPT
// edge, so a deferred accept just starts the unit's fixed schedule later;
// S3.2 PEND contracts the wait).  o_HOLD_COOL defers the blit fetch anchor
// identically (grant-view mask, the o_REF_COOL mechanism).  Under a
// VERIFIED hold, any engine-idle edge is a sound launch site: no unit can
// be ACCEPTED until release, so the pop-on-empty deadline class that
// retired the quiet-idle site cannot arise.  The retired-class
// counterexamples above remain valid for UN-HELD anchors and still govern
// the free classes (CBR singles / shadows / site A), which keep priority -
// hold windows carry only the drought residue the free supply misses.
// Protocol: arm on debt with the bus quiet (no REQ/BF_REQ, no PEND, blit
// idle at BUS level - BREQ high AND no live grant, because a blit that
// already saw its grant unmasked is anchored open-loop); one quiet-verify
// edge catches the last-gasp accept whose decision cycle raced the hold
// raise (its REQ pulse lands the cycle after); then launch pairs/AREFs
// back-to-back while nothing waits.  The moment a head waits (i_MEM_PEND)
// or the blitter raises BREQ, only the OPEN pair finishes before release -
// the waiter's added latency is bounded by ONE pair/AREF residual.  A
// short refractory spaces windows so a PEND-cut window cannot thrash.
localparam [4:0]  MH_ARM = 5'd4;      // walker-debt arm (hold windows are
localparam [12:0] MH_REF = 13'd8;     //   ~30x cheaper than steals were -
                                      //   arm early, drain small batches)
reg        hold_q;                    // o_MEM_HOLD / o_HOLD_COOL driver
reg        hold_rdy;                  // quiet-verified: launches may fire
reg        hold_drop;                 // release latched: close, then drop
reg  [3:0] hold_gap;                  // post-release refractory
wire hold_demand = (mnt_debt >= MH_ARM) || (ref_due >= MH_REF);
wire hold_wait   = i_MEM_PEND || !i_BLIT_BREQ_n;
// release only when the FIRST post-release accept can meet its fixed
// schedule from a standing start: pair fully closed INCLUDING the PRE's
// tRP bank cool (g_rc - the pop-on-empty hole of the first cut) and every
// global ACT-legality guard clear (act_ok = g_rp/g_rfc/g_rrd)
wire hold_closed = !mnt_open && act_ok && (est == E_IDLE)
                 && (g_rc[0] == 3'd0) && (g_rc[1] == 3'd0)
                 && (g_rc[2] == 3'd0) && (g_rc[3] == 3'd0);
always @(posedge i_CLK) begin
    if (!i_RST_n) begin
        hold_q    <= 1'b0;  hold_rdy <= 1'b0;
        hold_drop <= 1'b0;  hold_gap <= 4'd0;
    end
    else begin
        if (hold_gap != 4'd0) hold_gap <= hold_gap - 4'd1;
        // sv guards: after the last CAS the engine is E_IDLE while the
        // burst's beats are still landing (CL pipeline) and the BSC still
        // pops - no historical window class ever hosted a launch inside a
        // live serve tail (shadows reset on CS3 REQs), so ref_ok carries
        // no burst-in-flight guard; the hold must supply it (the 400 us
        // pop-on-empty of the second cut - incl. the last-gasp unit's
        // serve, which runs UNDER the hold)
        hold_rdy <= hold_q && !hold_drop && !i_MEM_REQ
                 && !sv_active && !sv_load;
        if (!hold_q && init_done && !flush && !o_LD_BUSY
            && hold_demand && (hold_gap == 4'd0)
            && (est == E_IDLE) && cq_empty && !bq_v && !ldf_valid
            && !i_MEM_REQ && !i_BF_REQ && !i_MEM_PEND
            && !sv_active && !sv_load
            && back_q && i_BLIT_BREQ_n)
            hold_q <= 1'b1;
        if (hold_q && (hold_wait
                       || ((mnt_debt == 5'd0) && (ref_due == 13'd0))))
            hold_drop <= 1'b1;
        // same-cycle launch race (third-cut fatal): hold_closed reads the
        // PRE-launch guard state, so a ref_disp/mnt_fire registering at
        // this very edge would drop the hold INTO its own tRFC/tRC window
        // - exclude live launches; hold_rdy's !hold_drop term then stops
        // further ones next edge (waiter bound: <= 2 residuals worst case)
        if (hold_q && hold_drop && hold_closed && !ref_disp && !mnt_fire) begin
            hold_q    <= 1'b0;  hold_rdy <= 1'b0;
            hold_drop <= 1'b0;  hold_gap <= 4'd15;
        end
    end
end
// command-free NBA sites for the pair's PRE (the executing branch drives
// no chip command in these cycles, so the injection cannot conflict)
wire mnt_free = (est == E_RCD)
             || (tr_unit && (cas_ph == 2'd1) && !op_wr)
             || (est == E_REFW)
             || (est == E_RP)
             || (est == E_PREW && !(g_ras == 4'd0 && (op_wr ? (g_wr2p == 4'd0) : 1'b1)))
             || (est == E_IDLE && !(ref_disp || fd_c || ae_q || disp_c || disp_b || disp_ld || mnt_fire));
                // ae_q: the paired-completion cycle drives no pads, but
                // TODAY (fd_c) the mnt close waits it out - keeping the
                // exclusion keeps the mnt PRE instant bit-exact

//----------------------------------------------------------------------------
// op engine - strictly serial.  One command per edge, defaults = NOP on
// chip 0.  ACT issues directly from the dispatch/reopen decision cycles.
//----------------------------------------------------------------------------
localparam [3:0] E_PWR  = 4'd0, E_INIT = 4'd1, E_IDLE = 4'd2,
                 E_RCD  = 4'd3, E_TRAIN= 4'd4, E_PREW = 4'd5,
                 E_RP   = 4'd6, E_REF  = 4'd7, E_REFW = 4'd8;
reg [3:0] est;

// init sequencer (eye_frontend JEDEC recipe, both CS levels)
reg [20:0] iw;
reg        ic_cs;
reg [3:0]  ic_ix;
reg [3:0]  ic_gap;

// op context
reg        op_blit, op_wr, op_nor, op_burst, op_ldr;
reg        op_nline;                      // CS0 16-byte line fill: wraps in [3:1]
reg [1:0]  op_ba;
reg [12:0] op_row;
reg [28:0] op_addr;                       // running byte address
reg [4:0]  op_left;                       // beats left to issue
reg [4:0]  op_wdone;                      // write beats drained
reg [1:0]  op_seq;                        // wrap-order longword index
reg [3:0]  op_strb;
reg [1:0]  op_slot;                       // cq slot (live wfin/wcnt reads)
reg        op_crossed;                    // row split pending
reg        eng_drop;                      // flushed mid-op: discard returns

// guards
reg [3:0]  g_ras;
reg [2:0]  g_rp;
reg [3:0]  g_rfc;
reg [2:0]  g_rrd;
reg [2:0]  g_rc [0:3];
reg [3:0]  g_wr2p;
reg [2:0]  g_refp;                        // any PRE -> AREF spacing (tRP for
                                          // the all-banks-precharged rule;
                                          // deliberately NOT g_rp - other-bank
                                          // ACTs owe no tRP to a mnt PRE)
reg [1:0]  cas_ph;                        // 2-edge CAS pitch phase
reg [10:0] row_age;                       // loader open-row watchdog

// write beat-1 holding
reg [15:0] wr_lo_q;
reg [1:0]  wr_lo_m_q;

// capture tag pipelines (bit set at the CAS pad-load NBA edge k):
//   tg[CAP_TAP]   cycle = dq_h holds beat0
//   tg[CAP_TAP+1] cycle = dq_h holds beat1
reg [5:0]  tg_w;                          // 32-bit word captures
reg [5:0]  tg_n;                          // NOR halfword captures (beat0 only)
reg [15:0] hi_hold;
`ifdef CV1K_ZSERVE_HOSTILE
// tb-only PRESSURE/LATENCY model (bug #3 zero-serve reproduction; never
// synthesized): an LFSR occasionally marks a CPU CS3 read unit LATE - its
// whole serve runs one c102 edge behind the true transport (tag taps +1,
// data through a one-cycle-older DQ view, so beats that still get consumed
// carry their CORRECT values).  The serve face below then models the
// SILICON pop-miss truth instead of the sim $fatal: a pop finding the FIFO
// empty with no same-edge push captures 32'h0 (the fitted tri-state mux
// resolves OE-low to zeros).  Expected reproduction: leading-beats-zero /
// full-line-zero fills that self-heal (cv1s_fifo rp advances on every
// pop), consumed downstream as the photographed death classes.
// Model: the thief delays the whole serve of ONE unit by >= 2 edges.  With
// equal push/pop pitch every pop of that unit lands before its beat's push:
// on silicon each such pop captures the OE-low bus = zeros, rp advances,
// pushes land behind and the pointers END BALANCED (self-healing, next fill
// clean) - the run-2 0C0022C0 photograph.  Implemented at the VALUE level:
// engine, tags and FIFO run untouched; the served word is overridden to 0
// for every pop of a stolen unit.  (A tap-shift implementation was tried
// and retired - pitch aliasing scrambled neighbor beats, which is NOT the
// modeled fault.)
reg [15:0] zs_lfsr;
reg [31:0] zs_rate;
reg [4:0]  zs_zpops;                      // pops of the stolen unit left to zero
integer zs_steals, zs_misses;
initial begin
    zs_lfsr = 16'hACE1; zs_rate = 32'd0; zs_zpops = 5'd0;
    zs_steals = 0; zs_misses = 0;
    void'($value$plusargs("zsrate=%d", zs_rate));
end
wire zs_arm_now = (zs_rate != 0) && (zs_lfsr % zs_rate[15:0] == 16'd0);
always @(posedge i_CLK) begin
    if (!i_RST_n) zs_zpops <= 5'd0;
    else begin
        if (sv_load) begin
            zs_lfsr <= {zs_lfsr[14:0], zs_lfsr[15] ^ zs_lfsr[13] ^ zs_lfsr[12] ^ zs_lfsr[10]};
            if (zs_arm_now && !sv_load_nor && eng_take_c) begin
                zs_zpops <= sv_load_len;
                zs_steals <= zs_steals + 1;
                $display("[zs] STEAL unit addr=%08x len=%0d t=%0t",
                         {3'd0, op_addr}, sv_load_len, $time);
            end
            else zs_zpops <= 5'd0;
        end
        else if (de_rpop && zs_zpops != 5'd0) begin
            zs_zpops  <= zs_zpops - 5'd1;
            zs_misses <= zs_misses + 1;
        end
    end
end
wire        tw_hi = tg_w[CAP_TAP];
wire        tw_pu = tg_w[CAP_TAP+1];
wire        tn_pu = tg_n[CAP_TAP];
wire [15:0] dq_eff = dq_h;
`else
wire        tw_hi = tg_w[CAP_TAP];        // hi_hold load enable (beat0 cycle)
wire        tw_pu = tg_w[CAP_TAP+1];      // word push cycle (beat1 in dq_h)
wire        tn_pu = tg_n[CAP_TAP];        // NOR push cycle (beat0 in dq_h)
wire [15:0] dq_eff = dq_h;
`endif

reg back_q;
always @(posedge i_CLK) back_q <= i_BACK_n;

// ---- comb dispatch / issue conditions --------------------------------
wire act_ok  = (g_rp == 3'd0) && (g_rfc == 4'd0) && (g_rrd == 3'd0);
wire ref_ok  = (g_rp == 3'd0) && (g_rfc == 4'd0) && (g_refp == 3'd0)
            && (est == E_IDLE);

wire [1:0] hd_ba    = hd_nor ? 2'd0 : hd_addr[22:21];
wire       hd_bk_ok = (g_rc[hd_ba] == 3'd0);
wire       disp_c   = hd_v && act_ok && hd_bk_ok
                    && (hd_wr ? 1'b1 : !sv_active);
wire       disp_b   = !hd_v && bq_v && !back_q && act_ok
                    && (g_rc[bq_addr[22:21]] == 3'd0) && !sv_active;
wire       disp_ld  = !hd_v && !bq_v && ldf_valid && act_ok
                    && (g_rc[0] == 3'd0) && init_done
                    && ((ldf_cnt >= LD_THRESH) || ld_flush_cond);

// Lever-1 fast dispatch (CL3 respin): ACT pads AT the REQ-sample edge
// from the LIVE port fields when the dispatch is provably legal this
// cycle - the accept edge is the information-theoretic floor
// (i_MEM_REQ rises at the BSC accept; the pad register load at the
// sample edge is the earliest committed instant).  Predicate is the
// Phase 0b census predicate (99.82% of CS3 read units eligible, zero
// sanity violations = it reproduces the old zero-delay rule exactly),
// with the bq_v-pending case ALLOWED (census: A=1 six-for-six - the
// CPU queue head always outranked a pending blit REQ) and arbitration
// against a same-edge disp_b/disp_ld kept explicit.  ref_disp and the
// mnt sites cannot coincide (each carries !i_MEM_REQ / o_MNT_OWN /
// E_TRAIN terms).  Blocked cases fall back to the queued path (+1
// edge) - every such class has the measured margin except the
// refresh-held ones (CBR class removed; blit covered by o_REF_COOL).
wire [4:0] fd_len = (i_MEM_LEN == 5'd0) ? 5'd1 : i_MEM_LEN;
wire [1:0] fd_ba  = cpu_is_cs0 ? 2'd0 : i_MEM_ADDR[22:21];
wire       fd_c   = cpu_take && (est == E_IDLE) && act_ok
                  && (g_rc[fd_ba] == 3'd0) && cq_empty && !o_MNT_OWN
                  && (i_MEM_WR ? 1'b1 : !sv_active)
                  && !disp_b && !disp_ld;

// Step A early ACT (tRCD fix, docs/early_act_consumer_design.md).
// Evaluated during the EREQ cycle [E-1,E): fires the ACT pads at edge E,
// one c102 BEFORE the REQ-sample edge - chip RCD becomes 3 edges =
// 29.3 ns >= the -7TIN 21 ns - while the FSM/bookkeeping run unchanged
// one cycle later as the ae_q paired-completion branch (fd_c's body
// minus pads minus guard loads).  Guards load +1 here so every release
// cycle stays at today's absolute instant: bit-exact by construction.
// Every fd_e_ok term either GUARANTEES cpu_take/fd_c-shape at [E,E+1)
// (pairing: cq/bq/sv/OWN rise-impossibility proofs in the doc) or is
// chip-legality at the new pad edge E; a term that is merely
// conservative costs residue (fd_c fires at today's timing), never
// soundness.  SADDR writes need no early view: the $fatal above proves
// the class never occurs, so e_take reduces to EWR/area decode.
wire [2:0]  e_area = i_MEM_EADDR[28:26];
wire        e_cs3  = (e_area == 3'd3);
wire        e_cs0  = (e_area == 3'd0);
wire        e_take = i_MEM_EWR ? e_cs3 : (e_cs3 || e_cs0);
wire [1:0]  e_ba   = e_cs0 ? 2'd0 : i_MEM_EADDR[22:21];
wire [12:0] e_row  = e_cs0 ? {2'b10, i_MEM_EADDR[21:11]}
                           : {2'b00, i_MEM_EADDR[20:10]};

// pump-local, early-settling; the HS3 nets join only in fd_e's final AND
wire fd_e_ok = (est == E_IDLE) && !flush && !i_MEM_REQ
            && !ref_disp_f && !disp_c && !disp_b && !disp_ld && !mnt_fire_f
            && !(mnt_open && (mnt_cnt == 3'd0) && mnt_free)
            && act_ok && cq_empty && !o_MNT_OWN
            && !(mb_hold && (mb_req_age >= 4'd10) && (mb_gr_age >= 4'd6))
            && !bq_v && !i_BF_REQ && !ldf_valid;

wire fd_e = fd_e_ok && i_MEM_EREQ && e_take
         && (g_rc[e_ba] == 3'd0)
         && (i_MEM_EWR ? 1'b1 : (!sv_active && !sv_load));

reg        ae_q;                          // early ACT fired at the last edge:
                                          // the paired completion runs NOW
reg [1:0]  ae_ba_q;
reg [12:0] ae_row_q;
`ifndef SYNTHESIS
reg [28:0] ae_addr_q;
reg        ae_wr_q;
`endif

// AREF launch sites.  TAIL RULE (2026-07-27, trace-calibrated by the
// cell-A pop-on-empty at 255.124 ms; RE-DERIVED 2026-07-28 at BOARD
// transport, RE-DERIVED AGAIN 2026-07-31 for the CL3 accept-edge
// dispatch): an AREF holds every bank for 7 edges (g_rfc load 6 ->
// act_ok clear at launch+7), and the ACT deadline is now the REQ
// sample edge itself (fast dispatch).  Every launch site must
// guarantee the release lands at or before the earliest post-window
// ACT need:
//   * CBR window: REMOVED (CL3 respin) - the post-refresh CPU REQ
//     lands at detect+6 (measured) with its ACT deadline detect+6;
//     launch at detect+0 releases detect+7 = one edge late,
//     deterministically (Phase 0b: 36/36 at zero margin).  Supply
//     share measured 1.8% - the word shadows + owned steals carry it
//     (+refage owns the verdict).
//   * w_ord tails: launch at ctr==k releases at +7 vs post-shadow
//     nominal ACT now at k+0 => k >= 7 for zero delay (the 07-27
//     k >= 6 rule was derived for the old r+1 deadline).
wire ref_pre  = init_done && ref_pend && ref_ok && !mnt_open
              && !i_MEM_REQ && !i_BF_REQ && cq_empty && !bq_v;
wire ref_disp_f = ref_pre
              && ( (w_ord_ctr >= 5'd7)
                 || o_LD_BUSY
                 || o_MNT_OWN            // owned bus steal (USE_STEAL fence:
                                         // dead arm, kept for the fallback)
                 || i_SS_OWN             // save-state copy: no pin deadline
                 || flush );              // CPU held (POR wait / RESETM):
                                          // REQs are impossible - free window
wire ref_disp = ref_disp_f
              || (ref_pre && hold_rdy);  // verified accept-hold: no unit can
                                         // be accepted until release - the
                                         // drought-phase AREF supply (_f twin
                                         // excludes this arm for the fd_e
                                         // veto cone, see mnt_siteI_f note)

assign o_MEM_HOLD  = hold_q;              // deferred-accept refresh rails
assign o_HOLD_COOL = hold_q;              //   (hold-class carrier above)

`ifndef SYNTHESIS
// +holddbg: hold-class event trace (bring-up forensics only)
reg hdbg; initial hdbg = $test$plusargs("holddbg");
always @(posedge i_CLK) if (hdbg) begin
    if (hold_q && !$past(hold_q))
        $display("[hld] ARM  debt=%0d due=%0d est=%0d sv=%b t=%0t",
                 mnt_debt, ref_due, est, sv_active, $time);
    if (hold_q && i_MEM_REQ)
        $display("[hld] LASTGASP REQ addr=%08x wr=%b len=%0d t=%0t",
                 {3'd0, i_MEM_ADDR}, i_MEM_WR, i_MEM_LEN, $time);
    if (mnt_fire && hold_rdy && !(mnt_any || (w_ord_ctr >= MNT_TAIL)))
        $display("[hld] PAIR bank=%0d row=%03x est=%0d sv=%b t=%0t",
                 mnt_bank, mnt_row, est, sv_active, $time);
    if (ref_disp && hold_rdy && !((w_ord_ctr >= 5'd7) || o_LD_BUSY || flush))
        $display("[hld] AREF due=%0d est=%0d sv=%b t=%0t",
                 ref_due, est, sv_active, $time);
    if (!hold_q && $past(hold_q))
        $display("[hld] DROP pend=%b breq_n=%b debt=%0d due=%0d t=%0t",
                 i_MEM_PEND, i_BLIT_BREQ_n, mnt_debt, ref_due, $time);
end
`endif

assign o_REF_COOL = (g_rfc != 4'd0);      // wrapper masks the blit grant
                                          // view while an AREF cools

// ---- TRAIN-state comb issue wires (shared with the FIFO pops) --------
reg  ld_row_ne;                                       // wrote >= 1 pair this row
reg  ld_b1v;                                          // pair's odd partner exists

wire tr_ldr    = (est == E_TRAIN) && op_ldr;
wire tr_unit   = (est == E_TRAIN) && !op_ldr;

// loader pair availability at a CAS slot: two halfwords, or the lone tail
// once the stream has fully landed
wire ld_lone   = (ldf_cnt == 7'd1) && ld_flush_cond;
wire ld_pair   = (ldf_cnt >= 7'd2) || ld_lone;
wire ld_rowend = (ld_f[9:0] == 10'd0) && ld_row_ne;   // next hw opens a new row

wire ld_cas    = tr_ldr && (cas_ph == 2'd0) && ld_pair && !ld_rowend
               && !(ref_pend && ld_row_ne) && (row_age < 11'd1024);
wire ld_close  = tr_ldr && (cas_ph == 2'd0) && !ld_cas;
wire ld_beat1  = tr_ldr && (cas_ph == 2'd1);
wire ld_b1_dat = ld_beat1 && ld_b1v;

assign ldf_pop_c = ld_cas || ld_b1_dat;

// unit-train write bookkeeping reads the LIVE queue slot (a mid-burst
// yield re-strobes REQ with the remainder as a NEW unit, closing this
// one's push stream at whatever count arrived).  The unit is drained
// when op_wdone reaches its closed count - never judged by wd_valid,
// which may already hold a LATER unit's beats.
wire [4:0] op_wavail = cq_wcnt[op_slot];
wire       op_wfin   = cq_wfin[op_slot];
wire       tr_wdrained = op_wr && op_wfin && (op_wdone >= op_wavail);

wire tr_cas_slot = tr_unit && (cas_ph == 2'd0) && !op_crossed;
wire tr_cas_r    = tr_cas_slot && !op_wr && (op_left != 5'd0);
wire tr_cas_w    = tr_cas_slot &&  op_wr && (op_left != 5'd0)
                 && !tr_wdrained && wd_valid;
wire tr_done     = tr_unit && (cas_ph == 2'd0)
                 && ((op_left == 5'd0) || op_crossed
                     || (op_wr && tr_wdrained));

assign wd_pop_c = tr_cas_w;

// column of the current beat
wire [9:0] col_now = op_burst ? {op_addr[23], op_addr[9:4], op_seq, 1'b0} :
                     op_nor   ? op_addr[10:1] :
                                {op_addr[23], op_addr[9:2], 1'b0};
// this beat is the last of its row (and more beats follow -> split)
wire cross_now = (op_left != 5'd1) && !op_burst &&
                 (op_nor ? (op_addr[10:1] == 10'h3FF)
                         : (op_addr[9:2]  == 8'hFF));

// ---- capture pushes (comb into the read FIFO) ------------------------
assign rdf_push_c = ((tw_pu | tn_pu) && !eng_drop);
assign rdf_din_c  = tn_pu ? {16'd0, dq_h} : {hi_hold, dq_eff};

// early-serve arm: the completing word, one cycle before it is the head
wire        early_ok   = tw_pu && !eng_drop && !rdf_valid;
wire        early_n    = tn_pu && !eng_drop && !rdf_valid;
`ifdef CV1K_ZSERVE_HOSTILE
// silicon serve truth: OE is a mux select on the fitted bus - a pop instant
// with neither banked data nor a same-edge push resolves to ZEROS at the
// consumer.  (Sim tri-state would z/X here; the arm serves the fitted value.)
assign o_G_RDATA    = (zs_zpops != 5'd0) ? 32'h0 :
                      rdf_valid           ? rdf_head : {hi_hold, dq_eff};
assign o_G_RDATA_OE = sv_active && !sv_nor && (rdf_valid || early_ok || (zs_zpops != 5'd0));
always @(posedge i_CLK) if (de_rpop && zs_zpops != 5'd0)
    $display("[zs] ZERO-POP served 00000000 (left=%0d) t=%0t", zs_zpops - 5'd1, $time);
final $display("[zs] census: steals=%0d missed_pops=%0d", zs_steals, zs_misses);
`else
assign o_G_RDATA    = rdf_valid ? rdf_head : {hi_hold, dq_h};
`ifdef CV1K_NARROW_SERVE
// EXPERIMENT, never shipped (2026-08-05 gate-2 bisect): drop the pre-serve
// early_ok edge so the serve window is exactly ONE bus edge wide - the
// shape a BOARD_TAP bypass serve has.  On the stock tap every real serve
// is v=1 (FIFO), so this changes no served VALUE, only the width of the
// window the word is visible in.  Isolates "window width" from "data
// value" as the cause of the BOARD_TAP divergence.
assign o_G_RDATA_OE = sv_active && !sv_nor && rdf_valid;
`else
assign o_G_RDATA_OE = sv_active && !sv_nor && (rdf_valid || early_ok);
`endif
`endif
// NOR path carries the same last-instant bypass as the G path: a pop
// landing on its own push edge (the documented +1..2-edge absorb class)
// must serve the incoming halfword, not the stale FIFO head
assign o_N_RDATA    = rdf_valid ? rdf_head[15:0] : dq_h;
assign o_N_RDATA_OE = sv_active &&  sv_nor && (rdf_valid || early_n);

integer bi;

always @(posedge i_CLK) begin
    if (!i_RST_n) begin
        est <= E_PWR;  init_done <= 1'b0;
        iw <= 21'd0; ic_cs <= 1'b0; ic_ix <= 4'd0; ic_gap <= 4'd0;
        op_blit <= 1'b0; op_wr <= 1'b0; op_nor <= 1'b0; op_burst <= 1'b0;
        op_nline <= 1'b0;
        op_ldr <= 1'b0; op_ba <= 2'd0; op_row <= 13'd0; op_addr <= 29'd0;
        op_left <= 5'd0; op_wdone <= 5'd0; op_seq <= 2'd0; op_strb <= 4'h0;
        op_slot <= 2'd0; op_crossed <= 1'b0; eng_drop <= 1'b0;
        mnt_bank <= 2'd0; mnt_row <= 13'd0;
        mnt_open <= 1'b0; mnt_pba <= 2'd0; mnt_cnt <= 3'd0;
        g_ras <= 4'd0; g_rp <= 3'd0; g_rfc <= 4'd0; g_rrd <= 3'd0;
        for (bi = 0; bi < 4; bi = bi + 1) g_rc[bi] <= 3'd0;
        g_wr2p <= 4'd0; g_refp <= 3'd0; cas_ph <= 2'd0; row_age <= 11'd0;
        tg_w <= 6'd0; tg_n <= 6'd0; hi_hold <= 16'd0;
        wr_lo_q <= 16'd0; wr_lo_m_q <= 2'b00;
        eng_take_c <= 1'b0; eng_take_b <= 1'b0; ref_dec <= 1'b0;
        sv_load <= 1'b0; sv_load_len <= 5'd0; sv_load_nor <= 1'b0;
        ld_f <= 21'd0; ld_row_ne <= 1'b0; ld_b1v <= 1'b0;
        o_S_A <= 13'd0; o_S_BA <= 2'd0; o_S_nCS <= 1'b0;
        o_S_nRAS <= 1'b1; o_S_nCAS <= 1'b1; o_S_nWE <= 1'b1;
        o_S_CKE <= 1'b1; o_S_DQ_O <= 16'd0; o_S_DQ_OE <= 1'b0;
        ae_q <= 1'b0;
    end
    else begin
        //---------------- defaults
        o_S_nCS  <= 1'b0;
        o_S_nRAS <= 1'b1;
        o_S_nCAS <= 1'b1;
        o_S_nWE  <= 1'b1;
        o_S_A    <= 13'd0;                // A[12:11] = 00 = lanes enabled
        o_S_BA   <= 2'd0;
        o_S_CKE  <= 1'b1;
        o_S_DQ_OE<= 1'b0;
        eng_take_c <= 1'b0;
        eng_take_b <= 1'b0;
        sv_load  <= 1'b0;
        ref_dec  <= 1'b0;

        //---------------- guards
        if (g_ras != 4'd0) g_ras <= g_ras - 4'd1;
        if (g_rp  != 3'd0) g_rp  <= g_rp  - 3'd1;
        if (g_rfc != 4'd0) g_rfc <= g_rfc - 4'd1;
        if (g_rrd != 3'd0) g_rrd <= g_rrd - 3'd1;
        if (g_wr2p!= 4'd0) g_wr2p<= g_wr2p- 4'd1;
        if (g_refp!= 3'd0) g_refp<= g_refp- 3'd1;
        for (bi = 0; bi < 4; bi = bi + 1)
            if (g_rc[bi] != 3'd0) g_rc[bi] <= g_rc[bi] - 3'd1;

        //---------------- capture pipeline (runs through flushes; the
        // comb pushes above consume tw_pu/tn_pu this cycle)
        tg_w <= {tg_w[4:0], 1'b0};
        tg_n <= {tg_n[4:0], 1'b0};
        if (tw_hi) hi_hold <= dq_eff;                  // beat0 (hi half)
        if (flush && est != E_IDLE && est != E_PWR && est != E_INIT
            && est != E_REF && est != E_REFW)
            eng_drop <= 1'b1;

        //---------------- FSM
        case (est)
        //-------------------------------------------------- power-up
        E_PWR: begin
            iw <= iw + 21'd1;
            if (iw == INIT_WAIT) begin
                est <= E_INIT;
                ic_cs <= 1'b0; ic_ix <= 4'd0; ic_gap <= 4'd0;
            end
        end

        //-------------------------------------------------- JEDEC init x2 CS
        E_INIT: begin
            if (ic_gap != 4'd0) ic_gap <= ic_gap - 4'd1;
            else begin
                o_S_nCS <= ic_cs;
                case (ic_ix)
                4'd0: begin                                   // PALL
                    o_S_nRAS <= 1'b0; o_S_nWE <= 1'b0;
                    o_S_A    <= 13'h0400;
                    ic_gap <= 4'd3;  ic_ix <= 4'd1;
                end
                4'd9: begin                                   // MRS: BL2 seq CL3
                    o_S_nRAS <= 1'b0; o_S_nCAS <= 1'b0; o_S_nWE <= 1'b0;
                    o_S_A    <= 13'h0031;
                    ic_gap <= 4'd3;
                    if (!ic_cs) begin ic_cs <= 1'b1; ic_ix <= 4'd0; end
                    else        ic_ix <= 4'd10;
                end
                4'd10: begin
                    o_S_nCS   <= 1'b0;
                    init_done <= 1'b1;
                    est       <= E_IDLE;
                end
                default: begin                                // AREF x8
                    o_S_nRAS <= 1'b0; o_S_nCAS <= 1'b0;
                    ic_gap <= 4'd7;  ic_ix <= ic_ix + 4'd1;
                end
                endcase
            end
        end

        //-------------------------------------------------- idle / dispatch
        E_IDLE: begin
            eng_drop <= 1'b0;
            row_age  <= 11'd0;
            cas_ph   <= 2'd0;
            if (ae_q && !flush) begin
                // paired completion of the early ACT (Step A): fd_c's
                // body minus the pad drive minus the guard loads (both
                // done at the fd_e edge, guards at +1).  FIRST in the
                // chain: ae_q implies i_MEM_REQ high (EREQ invariant),
                // which already falsifies ref_disp; structural priority
                // also covers the flush-abort arm below, where the open
                // bank must be closed before any AREF may launch.
`ifndef SYNTHESIS
                if (!cpu_take || i_MEM_ADDR != ae_addr_q || i_MEM_WR != ae_wr_q)
                    $fatal(2, "[CV1k_sdram] early-ACT pairing broken: take=%b addr=%08x/%08x wr=%b/%b t=%0t",
                           cpu_take, {3'd0, i_MEM_ADDR}, {3'd0, ae_addr_q},
                           i_MEM_WR, ae_wr_q, $time);
`endif
                op_blit  <= 1'b0;
                op_wr    <= i_MEM_WR;
                op_nor   <= cpu_is_cs0;
                op_burst <= i_MEM_BURST && (i_MEM_LEN == 5'd4) && cpu_is_cs3;
                op_nline <= i_MEM_BURST && cpu_is_cs0;
                op_ldr   <= 1'b0;
                op_ba    <= fd_ba;
                op_row   <= cpu_is_cs0 ? {2'b10, i_MEM_ADDR[21:11]}
                                       : {2'b00, i_MEM_ADDR[20:10]};
                op_addr  <= (cpu_is_cs0 && !i_MEM_WR && (fd_len >= 5'd2))
                            ? {i_MEM_ADDR[28:2], 2'b00} : i_MEM_ADDR;
                op_left  <= fd_len;
                op_wdone <= 5'd0;
                op_seq   <= i_MEM_ADDR[3:2];
                op_strb  <= i_MEM_WR ? i_MEM_WSTRB : 4'hF;
                op_slot  <= cq_wp;
                op_crossed <= 1'b0;
                eng_take_c <= 1'b1;
                if (!i_MEM_WR) begin
                    sv_load     <= 1'b1;
                    sv_load_len <= fd_len;
                    sv_load_nor <= cpu_is_cs0;
                end
                est <= E_RCD;
            end
            else if (ae_q) begin
                // flush rose exactly at the early edge (reset/download
                // corner): the bank is open with nothing to pair.  Close
                // it through the normal PREW/RP walk - tRAS is honored
                // by the +1 guard loaded at the fd_e edge.
                op_blit <= 1'b0; op_wr <= 1'b0; op_ldr <= 1'b0;
                op_burst <= 1'b0;
                op_ba   <= ae_ba_q;
                op_row  <= ae_row_q;
                op_left <= 5'd0; op_wdone <= 5'd0; op_crossed <= 1'b0;
                est <= E_PREW;
            end
            else if (ref_disp) begin
                // AREF pair: chip 0 this NBA, chip 1 the next
                o_S_nRAS <= 1'b0; o_S_nCAS <= 1'b0;
                g_rfc    <= G_RFC;
                ref_dec  <= 1'b1;
                est      <= E_REF;
            end
            else if (fd_c && !flush) begin
                // Lever-1 fast dispatch: ACT pads AT the REQ-sample edge
                // from the LIVE fields; the queue entry being written
                // this same edge (cpu_take) is popped by eng_take_c one
                // cycle later exactly like a queued dispatch - all
                // bookkeeping downstream (op_slot live wcnt/wfin reads,
                // srl arm, svm/p0b probes) sees the standard shape.
                o_S_nRAS <= 1'b0;
                o_S_A    <= cpu_is_cs0 ? {2'b10, i_MEM_ADDR[21:11]}
                                       : {2'b00, i_MEM_ADDR[20:10]};
                o_S_BA   <= fd_ba;
                op_blit  <= 1'b0;
                op_wr    <= i_MEM_WR;
                op_nor   <= cpu_is_cs0;
                op_burst <= i_MEM_BURST && (i_MEM_LEN == 5'd4) && cpu_is_cs3;
                op_nline <= i_MEM_BURST && cpu_is_cs0;
                op_ldr   <= 1'b0;
                op_ba    <= fd_ba;
                op_row   <= cpu_is_cs0 ? {2'b10, i_MEM_ADDR[21:11]}
                                       : {2'b00, i_MEM_ADDR[20:10]};
                // narrow-port container rule, live-field mirror of the
                // queued decode below
                op_addr  <= (cpu_is_cs0 && !i_MEM_WR && (fd_len >= 5'd2))
                            ? {i_MEM_ADDR[28:2], 2'b00} : i_MEM_ADDR;
                op_left  <= fd_len;
                op_wdone <= 5'd0;
                op_seq   <= i_MEM_ADDR[3:2];
                op_strb  <= i_MEM_WR ? i_MEM_WSTRB : 4'hF;
                op_slot  <= cq_wp;         // the entry cpu_take writes NOW
                op_crossed <= 1'b0;
                eng_take_c <= 1'b1;
                g_ras    <= G_RAS;
                g_rrd    <= G_RRD;
                g_rc[fd_ba] <= G_RC;
                if (!i_MEM_WR) begin
                    sv_load     <= 1'b1;
                    sv_load_len <= fd_len;
                    sv_load_nor <= cpu_is_cs0;
                end
                est <= E_RCD;
            end
            else if ((disp_c || disp_b) && !flush) begin
                // dispatch: ACT pads NOW (the clock after REQ/grant detect)
                o_S_nRAS <= 1'b0;
                o_S_A    <= disp_c ? (hd_nor ? {2'b10, hd_addr[21:11]}
                                             : {2'b00, hd_addr[20:10]})
                                   : {2'b00, bq_addr[20:10]};
                o_S_BA   <= disp_c ? hd_ba : bq_addr[22:21];
                op_blit  <= !disp_c;
                op_wr    <= disp_c ? hd_wr : 1'b0;
                op_nor   <= disp_c ? hd_nor : 1'b0;
                op_burst <= disp_c ? hd_burst : 1'b0;
                op_nline <= disp_c ? hd_nline : 1'b0;
                op_ldr   <= 1'b0;
                op_ba    <= disp_c ? hd_ba : bq_addr[22:21];
                op_row   <= disp_c ? (hd_nor ? {2'b10, hd_addr[21:11]}
                                             : {2'b00, hd_addr[20:10]})
                                   : {2'b00, bq_addr[20:10]};
                // narrow-port rule (bsc.sv ord_ba plan, tables 10.7-10.12):
                // a datum wider than the port walks its ALIGNED container
                // low-to-high - a LEN>=2 CS0 unit at ADDR walks halfwords
                // from ADDR & ~3, not from ADDR
                op_addr  <= disp_c ? ((hd_nor && !hd_wr && hd_len >= 5'd2)
                                      ? {hd_addr[28:2], 2'b00} : hd_addr)
                                   : bq_addr;
                op_left  <= disp_c ? hd_len : bq_len;
                op_wdone <= 5'd0;
                op_seq   <= hd_addr[3:2];
                op_strb  <= disp_c ? hd_strb : 4'hF;
                op_slot  <= cq_rp;
                op_crossed <= 1'b0;
                eng_take_c <= disp_c;
                eng_take_b <= !disp_c;
                g_ras    <= G_RAS;
                g_rrd    <= G_RRD;
                g_rc[disp_c ? hd_ba : bq_addr[22:21]] <= G_RC;
                if (disp_c ? !hd_wr : 1'b1) begin
                    sv_load     <= 1'b1;
                    sv_load_len <= disp_c ? hd_len : bq_len;
                    sv_load_nor <= disp_c ? hd_nor : 1'b0;
                end
                est <= E_RCD;
            end
            // (the maintenance pair ACT moved to the site-injection
            // block after this case - sites A/B fire outside E_IDLE)
            // NO !flush here: downloads hold RESETM, so flush is HIGH for
            // the loader's entire working life (the ldf FIFO is likewise
            // exempt from the R10 flush, and the mid-op force-close below
            // skips op_ldr trains for the same reason)
            else if (disp_ld) begin
                o_S_nRAS <= 1'b0;
                o_S_A    <= {2'b10, ld_f[20:10]};
                o_S_BA   <= 2'd0;
                op_ldr   <= 1'b1;
                op_wr    <= 1'b1;
                op_nor   <= 1'b1;
                op_blit  <= 1'b0; op_burst <= 1'b0;
                op_ba    <= 2'd0;
                op_row   <= {2'b10, ld_f[20:10]};
                op_crossed <= 1'b0;
                g_ras    <= G_RAS;
                g_rrd    <= G_RRD;
                g_rc[0]  <= G_RC;
                est      <= E_RCD;
            end
        end

        //-------------------------------------------------- tRCD (1 NOP edge)
        E_RCD: begin
            est       <= E_TRAIN;
            cas_ph    <= 2'd0;
            ld_row_ne <= 1'b0;
        end

        //-------------------------------------------------- CAS train
        E_TRAIN: begin
            row_age <= row_age + 11'd1;

            if (cas_ph == 2'd1) begin
                // second half of a BL2 pair
                cas_ph <= 2'd0;
                if (op_ldr) begin
                    o_S_DQ_O <= ld_b1v ? ldf_head : 16'h0000;
                    o_S_DQ_OE<= 1'b1;
                    o_S_A[12:11] <= !ld_b1v ? 2'b11 : 2'b00; // no partner: masked
                    ld_f     <= ld_f + 21'd1;   // odd col (phantom if masked -
                                                // keeps pair CASes even-aligned)
                    ld_b1v   <= 1'b0;
                    g_wr2p   <= G_WR;
                    ld_row_ne<= 1'b1;
                end
                else if (op_wr) begin
                    o_S_DQ_O <= wr_lo_q;
                    o_S_DQ_OE<= 1'b1;
                    o_S_A[12:11] <= wr_lo_m_q;
                    g_wr2p   <= G_WR;
                end
            end
            else if (op_ldr) begin
                if (ld_cas) begin
                    // pair CAS: even column, beat0 = FIFO head
                    o_S_nCAS <= 1'b0;
                    o_S_nWE  <= 1'b0;
                    o_S_BA   <= 2'd0;
                    o_S_A    <= {2'b00, 1'b0, ld_f[9:0]};
                    o_S_A[12:11] <= 2'b00;
                    o_S_DQ_O <= ldf_head;
                    o_S_DQ_OE<= 1'b1;
                    ld_b1v   <= (ldf_cnt >= 7'd2);
                    ld_f     <= ld_f + 21'd1;
                    cas_ph   <= 2'd1;
`ifndef SYNTHESIS
                    if (ld_f[0])
                        $fatal(2, "[CV1k_sdram] loader pair at odd column t=%0t", $time);
`endif
                end
                else if (ld_close) begin
                    if (g_wr2p == 4'd0 && g_ras == 4'd0) begin
                        o_S_nRAS <= 1'b0;              // PRE bank 0
                        o_S_nWE  <= 1'b0;
                        o_S_BA   <= 2'd0;
                        g_rp     <= G_RP;
                        g_refp   <= 3'd3;
                        est      <= E_RP;
                    end
                end
            end
            else begin
                // unit train
                if (tr_cas_r) begin
                    o_S_nCAS <= 1'b0;
                    o_S_BA   <= op_ba;
                    o_S_A    <= {2'b00, 1'b0, col_now};
                    if (op_nor) tg_n[0] <= 1'b1;
                    else        tg_w[0] <= 1'b1;
                    op_left  <= op_left - 5'd1;
                    op_crossed <= cross_now;
                    cas_ph   <= 2'd1;
                    // CS0 line fill: critical-word-first, wrapping inside
                    // the 16-byte line (p.110) - the BSC opens the envelope
                    // and lands beats by ARRIVAL order (bsc.sv obuf[ordp_cnt]),
                    // so the wrap has to happen here.  Carry stays in [3:1].
                    if (op_burst)    op_seq  <= op_seq + 2'd1;
                    else if (op_nor) op_addr <= op_nline
                                       ? {op_addr[28:4], op_addr[3:1] + 3'd1, 1'b0}
                                       : op_addr + 29'd2;
                    else             op_addr <= op_addr + 29'd4;
                end
                else if (tr_cas_w) begin
                    o_S_nCAS <= 1'b0;
                    o_S_nWE  <= 1'b0;
                    o_S_BA   <= op_ba;
                    o_S_A    <= {2'b00, 1'b0, col_now};
                    o_S_A[12:11] <= {~op_strb[3], ~op_strb[2]};
                    o_S_DQ_O <= wd_head[31:16];
                    o_S_DQ_OE<= 1'b1;
                    wr_lo_q  <= wd_head[15:0];
                    wr_lo_m_q<= {~op_strb[1], ~op_strb[0]};
                    op_left  <= op_left - 5'd1;
                    op_wdone <= op_wdone + 5'd1;
                    op_crossed <= cross_now;
                    cas_ph   <= 2'd1;
                    if (op_burst) op_seq  <= op_seq + 2'd1;
                    else          op_addr <= op_addr + 29'd4;
                end
                else if (tr_done) begin
                    est <= E_PREW;
                end
                // else: write beats not banked yet - stall this slot
            end
        end

        //-------------------------------------------------- close (PRE)
        E_PREW: begin
            // reads may precharge immediately (BL2 pairs complete; the CL
            // pipeline drains through the precharge); writes wait tWR
            if (g_ras == 4'd0 && (op_wr ? (g_wr2p == 4'd0) : 1'b1)) begin
                o_S_nRAS <= 1'b0;
                o_S_nWE  <= 1'b0;
                o_S_BA   <= op_ba;
                g_rp     <= G_RP;
                g_refp   <= 3'd3;
                est      <= E_RP;
            end
        end

        //-------------------------------------------------- tRP / reopen
        E_RP: begin
            if (op_crossed && !flush) begin
                // row split: reopen row+1, same unit
                if (g_rp == 3'd0 && g_rc[op_ba] == 3'd0 && g_rfc == 4'd0
                    && g_rrd == 3'd0) begin
                    o_S_nRAS <= 1'b0;
                    o_S_A    <= op_row + 13'd1;
                    o_S_BA   <= op_ba;
                    op_row   <= op_row + 13'd1;
                    op_crossed <= 1'b0;
                    g_ras    <= G_RAS;
                    g_rrd    <= G_RRD;
                    g_rc[op_ba] <= G_RC;
                    est      <= E_RCD;
                end
            end
            else begin
                op_crossed <= 1'b0;
                est <= E_IDLE;
            end
        end

        //-------------------------------------------------- AREF pair
        E_REF: begin
            o_S_nRAS <= 1'b0;
            o_S_nCAS <= 1'b0;
            o_S_nCS  <= 1'b1;                          // chip 1
            est      <= E_REFW;
        end

        E_REFW: begin
            if (g_rfc <= 4'd2) est <= E_IDLE;          // act_ok still gates
        end

        default: est <= E_IDLE;
        endcase

        // side-arm pair ACT: injected at a proven site (I/A/D - each
        // carries a forward lockout covering the MNT_TAIL bank release;
        // every site class is command-free this NBA by construction)
        if (mnt_fire) begin
            o_S_nRAS <= 1'b0;
            o_S_A    <= mnt_row;
            o_S_BA   <= mnt_bank;
            mnt_open <= 1'b1;
            mnt_pba  <= mnt_bank;
            mnt_cnt  <= 3'd4;                      // PRE pads >= ACT+5
            g_rrd    <= G_RRD;
            g_rc[mnt_bank] <= G_RC;
            // walk the used footprint: rows 0x000-0x7FF each bank,
            // plus bank 0's NOR rows 0x1000-0x17FF
            if (mnt_bank == 2'd0 && mnt_row == 13'h07FF)
                mnt_row <= 13'h1000;
            else if (mnt_bank == 2'd0 && mnt_row == 13'h17FF) begin
                mnt_row <= 13'h0000;  mnt_bank <= 2'd1;
            end
            else if (mnt_row == 13'h07FF) begin
                mnt_row <= 13'h0000;  mnt_bank <= mnt_bank + 2'd1;
            end
            else mnt_row <= mnt_row + 13'd1;
        end

        // side-arm pair close: single-bank PRE injected on a command-free
        // cycle once tRAS is met (mnt_free proves the executing branch
        // drove no command this NBA)
        if (mnt_cnt != 3'd0) mnt_cnt <= mnt_cnt - 3'd1;
        if (mnt_open && mnt_cnt == 3'd0 && mnt_free) begin
            o_S_nRAS <= 1'b0;
            o_S_nWE  <= 1'b0;
            o_S_nCAS <= 1'b1;
            o_S_nCS  <= 1'b0;
            o_S_BA   <= mnt_pba;
            o_S_A    <= 13'd0;
            g_rc[mnt_pba] <= 3'd3;                     // tRP cool vs re-ACT
            g_refp   <= 3'd3;                          // tRP cool vs AREF
            mnt_open <= 1'b0;
        end

        // Step A early-ACT injection (after the mnt sites: fd_e excludes
        // both mnt events and every dispatch, so at most one site drives
        // pads this NBA).  Guards load +1 so their release cycles equal
        // today's fd_c loads one edge later; ae_q self-clears after its
        // single paired cycle.
        if (fd_e) begin
            o_S_nRAS <= 1'b0;
            o_S_A    <= e_row;
            o_S_BA   <= e_ba;
            g_ras    <= G_RAS + 4'd1;
            g_rrd    <= G_RRD + 3'd1;
            g_rc[e_ba] <= 3'd7;              // G_RC + 1
            ae_q     <= 1'b1;
            ae_ba_q  <= e_ba;
            ae_row_q <= e_row;
`ifndef SYNTHESIS
            ae_addr_q <= i_MEM_EADDR;
            ae_wr_q   <= i_MEM_EWR;
`endif
        end
        else ae_q <= 1'b0;

        // a flush mid-op force-closes the unit train cleanly: op_left goes
        // to 0, tr_done fires at the next CAS slot, the close runs its
        // normal PREW/PRE/RP path (flush is a level - RESETM holds)
        if (flush && est == E_TRAIN && !op_ldr) begin
            op_left    <= 5'd0;
            op_crossed <= 1'b0;
        end
    end
end

`ifndef SYNTHESIS
// +trcdcensus: ACT attribution by dispatch site (companion to the
// chip-visible gap census in mister_128mb).  Every ACT the chip model
// measures at RCD=2 came from exactly one of these sites; the split
// tells us which traffic classes ride the out-of-spec row open (the
// mnt pair ACTs never CAS and are tRCD-exempt).  Wires mirror the
// E_IDLE branch priority exactly; observers only, no feedback.
wire cen_fd  = (est == E_IDLE) && !ref_disp
             && ((ae_q && !flush) || (fd_c && !flush));   // paired = fast
wire cen_dcb = (est == E_IDLE) && !ref_disp && !ae_q && !(fd_c && !flush)
             && ((disp_c || disp_b) && !flush);
wire cen_ld2 = (est == E_IDLE) && !ref_disp && !ae_q && !(fd_c && !flush)
             && !((disp_c || disp_b) && !flush) && disp_ld;
wire cen_ro  = (est == E_RP) && op_crossed && !flush && (g_rp == 3'd0)
             && (g_rc[op_ba] == 3'd0) && (g_rfc == 4'd0) && (g_rrd == 3'd0);
integer cn_fast_r, cn_fast_w, cn_qcpu_r, cn_qcpu_w, cn_blit, cn_ldr;
integer cn_reop_c, cn_reop_b, cn_mnt, cn_early;
reg     cn_on;
initial begin
    cn_on = $test$plusargs("trcdcensus");
    cn_fast_r = 0; cn_fast_w = 0; cn_qcpu_r = 0; cn_qcpu_w = 0;
    cn_blit = 0; cn_ldr = 0; cn_reop_c = 0; cn_reop_b = 0; cn_mnt = 0;
    cn_early = 0;
end
always @(posedge i_CLK) if (i_RST_n) begin
    if (cen_fd)  begin if (i_MEM_WR) cn_fast_w <= cn_fast_w + 1; else cn_fast_r <= cn_fast_r + 1; end
    if (fd_e)    cn_early <= cn_early + 1;      // of the fast class, how many
                                                // took the -1 edge (RCD=3)
    if (cen_dcb) begin
        if (disp_c) begin if (hd_wr) cn_qcpu_w <= cn_qcpu_w + 1; else cn_qcpu_r <= cn_qcpu_r + 1; end
        else cn_blit <= cn_blit + 1;
    end
    if (cen_ld2) cn_ldr <= cn_ldr + 1;
    if (cen_ro)  begin if (op_blit) cn_reop_b <= cn_reop_b + 1; else cn_reop_c <= cn_reop_c + 1; end
    if (mnt_fire) cn_mnt <= cn_mnt + 1;
end
final if (cn_on)
    $display("[trcd-site] fast r=%0d w=%0d (early=%0d) | qcpu r=%0d w=%0d | blit=%0d | loader=%0d | reopen cpu=%0d blit=%0d | mnt(noCAS)=%0d",
             cn_fast_r, cn_fast_w, cn_early, cn_qcpu_r, cn_qcpu_w, cn_blit,
             cn_ldr, cn_reop_c, cn_reop_b, cn_mnt);
`endif

`ifndef SYNTHESIS
// +c1dbg: unit/pop/serve trace (temporary bring-up aid)
// +c1dbg_from=<ns>: suppress the trace before this time (windowed replay
// of a deterministic failure without the multi-GB full-run log)
reg c1dbg = 1'b0;
reg [3:0] mb_trc_q = 4'b0;
always @(posedge i_CLK) mb_trc_q <= {i_BACK_n, i_BLIT_BREQ_n, mb_hold, o_MNT_OWN};
reg [63:0] c1dbg_from = 64'd0;
initial begin
    c1dbg = $test$plusargs("c1dbg");
    void'($value$plusargs("c1dbg_from=%d", c1dbg_from));
end
always @(posedge i_CLK) if (c1dbg && i_RST_n && $time >= c1dbg_from) begin
    if (i_MEM_REQ)
        $display("[c1] REQ  wr=%b addr=%08x len=%0d burst=%b strb=%b t=%0t",
                 i_MEM_WR, {3'b0, i_MEM_ADDR}, i_MEM_LEN, i_MEM_BURST, i_MEM_WSTRB, $time);
    if (i_BF_REQ)
        $display("[c1] BREQ addr=%08x len=%0d t=%0t", {3'b0, i_BF_ADDR}, i_BF_LEN, $time);
    if (rdf_push_c)
        $display("[c1] push %08x t=%0t", rdf_din_c, $time);
    if (rdf_pop)
        $display("[c1] pop  head=%08x served=%08x oe=%b v=%b eok=%b psh=%b (bf=%b) t=%0t",
                 rdf_head, o_G_RDATA, o_G_RDATA_OE, rdf_valid, early_ok, rdf_push_c,
                 i_BF_DE, $time);
    if (de_wpush)
        $display("[c1] wpush %08x t=%0t", i_MEM_WDATA, $time);
    if (i_CBR)
        $display("[c1] CBR t=%0t", $time);
    if (mnt_fire)
        $display("[c1] MNT bank=%0d row=%03x site=%s debt=%0d t=%0t",
                 mnt_bank, mnt_row,
                 mnt_siteA ? "A" : mnt_siteD ? "D" : "I", mnt_debt, $time);
    if ({i_BACK_n, i_BLIT_BREQ_n, mb_hold, o_MNT_OWN} != mb_trc_q)
        $display("[c1] GRNT back_n=%b blit_breq_n=%b mb_hold=%b own=%b t=%0t",
                 i_BACK_n, i_BLIT_BREQ_n, mb_hold, o_MNT_OWN, $time);
    if (ref_disp)
        $display("[c1] REF  (word=%0d cbr=%0d ldb=%b due=%0d) t=%0t",
                 w_ord_ctr, cbr_ctr, o_LD_BUSY, ref_due, $time);
    if (est == E_IDLE && (disp_c || disp_b) && !flush)
        $display("[c1] ACT  %s addr=%08x t=%0t", disp_c ? "cpu" : "blt",
                 {3'b0, disp_c ? hd_addr : bq_addr}, $time);
    if (est == E_IDLE && fd_c && !flush)
        $display("[c1] ACT  fd  addr=%08x t=%0t", {3'b0, i_MEM_ADDR}, $time);
    if (fd_e)
        $display("[c1] ACT  fde addr=%08x t=%0t", {3'b0, i_MEM_EADDR}, $time);
    if (o_MNT_OWN && o_MNT_BREQ_n)
        $display("[c1] MB   own-without-request? t=%0t", $time);
    if (hd_v && est == E_IDLE && !disp_c && !ref_disp)
        $display("[c1] hold rp=%b rfc=%b rrd=%b bank=%b sv=%b t=%0t",
                 g_rp != 3'd0, g_rfc != 4'd0, g_rrd != 3'd0, !hd_bk_ok, sv_active, $time);
end
//----------------------------------------------------------------------------
// sim oracles
//----------------------------------------------------------------------------
reg sat_note;
initial sat_note = 1'b0;
always @(posedge i_CLK) if (i_RST_n && init_done) begin
    if (ref_due >= 13'd4095 && !sat_note) begin
        // honest report, not fatal: only window-free wedges (IRQ-disabled
        // sim states) get here; the TB +refage oracle owns the verdict
        $display("[CV1k_sdram] NOTE: refresh deficit saturated (window drought) t=%0t", $time);
        sat_note <= 1'b1;
    end
    if (o_G_RDATA_OE && o_N_RDATA_OE)
        $fatal(2, "[CV1k_sdram] both serve faces driving t=%0t", $time);
end
// refresh census (+refstat-lite): pairs issued, worst deficit
integer st_pairs = 0;
integer st_worst = 0;
always @(posedge i_CLK) if (i_RST_n) begin
    if (ref_dec) st_pairs = st_pairs + 1;
    if (int'({25'd0, ref_due}) > st_worst) st_worst = int'({25'd0, ref_due});
end

//----------------------------------------------------------------------------
// +svmargin: CPU read-serve margin census (bug #3 zero-serve hunt).
// For every CPU read unit, the margin of each BSC pop is
//   rdf_valid ? rdf_cnt : (push same edge ? 0 : -1)
// 0 = the absorb bypass served the incoming word (ZERO slack on the board:
// one more edge of serve delay = OE-low = the synthesized bus serves zeros),
// -1 = pop-on-empty (sim $fatals right after).  Units are classified by
// what the engine was doing when their REQ arrived - the collision families.
//----------------------------------------------------------------------------
reg svm_on;
initial svm_on = $test$plusargs("svmargin");

// class encoding: 0 idle / 1 write / 2 blit / 3 ldr / 4 ref / 5 rd / 6 mnt
function automatic [2:0] svm_class_now;
    begin
        if (mnt_open)                          svm_class_now = 3'd6;
        else if (est == E_REF || est == E_REFW
                 || g_rfc != 4'd0)             svm_class_now = 3'd4;
        else if (est == E_IDLE && !sv_active)  svm_class_now = 3'd0;
        else if (op_ldr)                       svm_class_now = 3'd3;
        else if (op_wr)                        svm_class_now = 3'd1;
        else if (op_blit)                      svm_class_now = 3'd2;
        else                                   svm_class_now = 3'd5;
    end
endfunction

reg [63:0] svm_treq [0:3];                // per-slot REQ time
reg [2:0]  svm_rcls [0:3];                // per-slot engine class at REQ
reg [63:0] svm_lastw;                     // time of the last CPU WRITE REQ
reg [63:0] svm_lastr;                     // time of the last CPU REQ (any)
reg [63:0] svm_wgap  [0:3];               // REQ - last write REQ
// alias-write gap probe (board true-hit discriminator: the coincident
// write at both photographed zero-serves carried addr[24] = the uncached
// +16MiB mirror path; healthy control fills carried plain 0C2xxxxx writes)
reg [63:0] svm_cyc, svm_lwc;
reg        svm_lw24;
reg [2:0]  svm_cqhw;                      // cq_n high-water (queue-wrap probe)
initial svm_cqhw = 3'd0;
always @(posedge i_CLK) if (svm_on && cq_n > svm_cqhw) begin
    svm_cqhw <= cq_n;
    if (cq_n >= 3'd3)
        $display("[svm] cq high-water %0d t=%0t", cq_n, $time);
end
integer svm_rw_min, svm_rw24_min, svm_rw24_cnt, svm_rw_tight, svm_rw24_tight, svm_w24_prints;
initial begin
    svm_cyc = 0; svm_lwc = 0; svm_lw24 = 0;
    svm_rw_min = 1 << 30; svm_rw24_min = 1 << 30;
    svm_rw24_cnt = 0; svm_rw_tight = 0; svm_rw24_tight = 0; svm_w24_prints = 0;
end
always @(posedge i_CLK) begin
    svm_cyc <= svm_cyc + 64'd1;
    if (svm_on && cpu_take_w) begin
        svm_lwc  <= svm_cyc;
        svm_lw24 <= i_MEM_ADDR[24];
        if (i_MEM_ADDR[24]) begin
            svm_rw24_cnt <= svm_rw24_cnt + 1;
            if (svm_w24_prints < 10) begin
                svm_w24_prints <= svm_w24_prints + 1;
                $display("[svm24] alias write addr=%08x t=%0t", {3'd0, i_MEM_ADDR}, $time);
            end
        end
    end
    else if (svm_on && i_MEM_REQ && cpu_take_r && svm_lwc != 0) begin
        if (int'(svm_cyc - svm_lwc) < (svm_lw24 ? svm_rw24_min : svm_rw_min)) begin
            if (svm_lw24) svm_rw24_min <= int'(svm_cyc - svm_lwc);
            else          svm_rw_min   <= int'(svm_cyc - svm_lwc);
        end
        if (int'(svm_cyc - svm_lwc) <= 12) begin
            if (svm_lw24) svm_rw24_tight <= svm_rw24_tight + 1;
            else          svm_rw_tight   <= svm_rw_tight + 1;
            // only CS3 fills matter (NOR singles have a slow fixed schedule);
            // cap the flood
            if (cpu_is_cs3 && (svm_lw24 || (svm_rw_tight < 40)))
                $display("[svm24] TIGHT CS3-read-after-%s-write gap=%0d cycles raddr=%08x burst=%b t=%0t",
                         svm_lw24 ? "ALIAS" : "plain", svm_cyc - svm_lwc,
                         {3'd0, i_MEM_ADDR}, i_MEM_BURST, $time);
        end
    end
end
// live unit (CPU read being served)
reg        svm_act;
reg [2:0]  svm_cls;
reg [63:0] svm_t0, svm_wg;
reg [28:0] svm_addr;
reg signed [7:0] svm_min;
reg [63:0] svm_disp_wait;
// stats
integer svm_units [0:6];
integer svm_zero  [0:6];
integer svm_neg   [0:6];
integer svm_cmin  [0:6];
integer svm_prints;
integer svi;
initial begin
    for (svi = 0; svi < 7; svi = svi + 1) begin
        svm_units[svi] = 0; svm_zero[svi] = 0; svm_neg[svi] = 0;
        svm_cmin[svi] = 127;
    end
    svm_prints = 0;
    svm_lastw = 0; svm_lastr = 0;
end

wire signed [7:0] svm_pm = rdf_valid ? {2'd0, rdf_cnt} :
                           (rdf_push_c ? 8'sd0 : -8'sd1);

always @(posedge i_CLK) if (svm_on && i_RST_n) begin
    if (cpu_take) begin
        svm_treq[cq_wp] <= $time;
        svm_rcls[cq_wp] <= svm_class_now();
        svm_wgap[cq_wp] <= cpu_take_w ? 64'd0 : ($time - svm_lastw);
        if (cpu_take_w) svm_lastw <= $time;
        svm_lastr <= $time;
    end
    // read unit dispatched (sv_load loads the serve slot on the same edge)
    if (eng_take_c && sv_load) begin
        svm_act  <= 1'b1;
        svm_cls  <= svm_rcls[op_slot];
        svm_t0   <= svm_treq[op_slot];
        svm_wg   <= svm_wgap[op_slot];
        svm_addr <= op_addr;
        svm_min  <= 8'sd127;
        svm_disp_wait <= $time - svm_treq[op_slot];
    end
    if (svm_act && de_rpop) begin
        if (svm_pm < svm_min) svm_min <= svm_pm;
        if (sv_pops == 5'd1) begin        // last pop: commit
            svm_act <= 1'b0;
            svm_units[svm_cls] <= svm_units[svm_cls] + 1;
            if (int'((svm_pm < svm_min) ? svm_pm : svm_min) < svm_cmin[svm_cls])
                svm_cmin[svm_cls] <= int'((svm_pm < svm_min) ? svm_pm : svm_min);
            if (((svm_pm < svm_min) ? svm_pm : svm_min) <= 8'sd0) begin
                svm_zero[svm_cls] <= svm_zero[svm_cls] + 1;
                if (((svm_pm < svm_min) ? svm_pm : svm_min) < 8'sd0)
                    svm_neg[svm_cls] <= svm_neg[svm_cls] + 1;
                if (svm_prints < 200) begin
                    svm_prints <= svm_prints + 1;
                    $display("[svm] margin%0d cls=%0d addr=%08x req_t=%0t disp_wait=%0t wgap=%0t t=%0t",
                             (svm_pm < svm_min) ? svm_pm : svm_min, svm_cls,
                             {3'd0, svm_addr}, svm_t0, svm_disp_wait, svm_wg, $time);
                end
            end
        end
    end
end
final if (svm_on) begin
    $display("[svm] ==== CPU read-serve margin census ====");
    $display("[svm] class: 0=idle 1=write 2=blit 3=ldr 4=ref 5=rd 6=mnt");
    for (svi = 0; svi < 7; svi = svi + 1)
        if (svm_units[svi] != 0)
            $display("[svm] cls=%0d units=%0d margin0=%0d neg=%0d min=%0d",
                     svi, svm_units[svi], svm_zero[svi], svm_neg[svi], svm_cmin[svi]);
    $display("[svm] w->r gaps: plain min=%0d tight(<=12)=%0d | ALIAS(bit24) n=%0d min=%0d tight=%0d",
             svm_rw_min, svm_rw_tight, svm_rw24_cnt, svm_rw24_min, svm_rw24_tight);
    $display("[svm] cq_n high-water: %0d (wrap at 5)", svm_cqhw);
    $display("[svm] ==== end census ====");
end

//----------------------------------------------------------------------------
// +p0b: CL3-respin Phase 0b census (bug3_audit_report "CL3 RESPIN PHASE 0").
// Pure observer.  All numbers in the c1dbg print-edge convention: REQ cycle
// = 0, accept-edge fast dispatch = A 0, tightest BSC capture = D 9 (rise
// r+8).
//   A    = dispatch delay (ACT pad print-cycle - REQ print-cycle)
//   D    = REQ -> first DE pop (the BSC-fixed instant; transport-independent)
//   spec = the shipped fast-dispatch arm fired AT the REQ edge (fd_c)
// CL3 soundness law: D >= A + 9 (tap 4) => m = D-A-9, m<0 would be a
// pop-on-empty $fatal; m==0 rows are the zero-margin watch population.
// why bits (recorded at REQ): 7=engine-busy 6=g_rp 5=g_rfc 4=g_rrd 3=g_rc
//                             2=cq-nonempty 1=bq_v 0=read-vs-sv_active
//----------------------------------------------------------------------------
reg p0b_on;
initial p0b_on = $test$plusargs("p0b");

wire [1:0] p0b_lba    = cpu_is_cs0 ? 2'd0 : i_MEM_ADDR[22:21];
// post-respin: the census predicate IS the shipped fast-dispatch arm
wire       p0b_spec_c = (fd_c || ae_q) && !flush;   // paired completion IS the
                                                    // fast-dispatch arm firing
wire [7:0] p0b_why_c  = { (est != E_IDLE), (g_rp != 3'd0), (g_rfc != 4'd0),
                          (g_rrd != 3'd0), (g_rc[p0b_lba] != 3'd0),
                          !cq_empty, bq_v, (!i_MEM_WR && sv_active) };

reg [63:0] p0b_treq [0:3];
reg        p0b_spec [0:3];
reg        p0b_cprx [0:3];
reg [15:0] p0b_cgap [0:3];
reg [2:0]  p0b_rcls [0:3];
reg [7:0]  p0b_why  [0:3];
reg [63:0] p0b_lastcbr;
reg        p0b_cbrseen;

reg        p0b_act, p0b_nor, p0b_sp, p0b_cb;
reg [2:0]  p0b_cl;
reg [7:0]  p0b_wy;
reg [15:0] p0b_cg;
reg [63:0] p0b_t0;
reg [31:0] p0b_A;
reg [28:0] p0b_ad;
integer    p0b_D, p0b_m;

integer p0b_units, p0b_nspec, p0b_specA1viol, p0b_minD;
integer p0b_mh_s [0:15];
integer p0b_mh_n [0:15];
integer p0b_cls_units [0:6];
integer p0b_brk_cls [0:6];
integer p0b_whyc [0:7];
integer p0b_brk_prints, p0b_cbr_prints;
integer p0b_cbr_units, p0b_cbr_minD;
integer p0b_nor_units, p0b_nor_minD;
integer p0b_sp_cs3read, p0b_sp_cs3wr, p0b_sp_norrd, p0b_sp_blit;
integer p0b_b_units, p0b_b_minDD, p0b_b_maxDD;
integer p0b_b_held, p0b_bh_minDD, p0b_bu_minDD;
integer p0b_ref_cbr, p0b_ref_word, p0b_ref_own, p0b_ref_ldb, p0b_ref_fl;
integer p0b_b_Ah [0:15];
reg        p0b_bact, p0b_bfirst, p0b_bgvv, p0b_bheld;
reg [7:0]  p0b_bwy, p0b_bwyq;
integer    p0b_bh_prints;
reg [63:0] p0b_btreq, p0b_bdisp, p0b_bgv;
integer p0i;
initial begin
    p0b_act = 1'b0; p0b_cbrseen = 1'b0; p0b_bact = 1'b0; p0b_bfirst = 1'b0;
    p0b_lastcbr = 64'd0; p0b_btreq = 64'd0;
    p0b_units = 0; p0b_nspec = 0; p0b_specA1viol = 0; p0b_minD = 1 << 30;
    for (p0i = 0; p0i < 16; p0i = p0i + 1) begin
        p0b_mh_s[p0i] = 0; p0b_mh_n[p0i] = 0; p0b_b_Ah[p0i] = 0;
    end
    for (p0i = 0; p0i < 7; p0i = p0i + 1) begin
        p0b_cls_units[p0i] = 0; p0b_brk_cls[p0i] = 0;
    end
    for (p0i = 0; p0i < 8; p0i = p0i + 1) p0b_whyc[p0i] = 0;
    p0b_brk_prints = 0; p0b_cbr_prints = 0;
    p0b_cbr_units = 0; p0b_cbr_minD = 1 << 30;
    p0b_nor_units = 0; p0b_nor_minD = 1 << 30;
    p0b_sp_cs3read = 0; p0b_sp_cs3wr = 0; p0b_sp_norrd = 0; p0b_sp_blit = 0;
    p0b_b_units = 0; p0b_b_minDD = 1 << 30; p0b_b_maxDD = 0;
    p0b_b_held = 0; p0b_bh_minDD = 1 << 30; p0b_bu_minDD = 1 << 30;
    p0b_ref_cbr = 0; p0b_ref_word = 0; p0b_ref_own = 0;
    p0b_ref_ldb = 0; p0b_ref_fl = 0;
    p0b_bgvv = 1'b0; p0b_bheld = 1'b0;
    p0b_bwy = 8'd0; p0b_bwyq = 8'd0; p0b_bh_prints = 0;
end

// blit dispatch blockers, CPU why-bit layout (bit1 unused):
// 7=engine-busy 6=g_rp 5=g_rfc 4=g_rrd 3=g_rc[bq bank] 2=hd_v 0=sv_active
wire [7:0] p0b_bwy_c = { (est != E_IDLE), (g_rp != 3'd0), (g_rfc != 4'd0),
                         (g_rrd != 3'd0), (g_rc[bq_addr[22:21]] != 3'd0),
                         hd_v, 1'b0, sv_active };

reg p0b_own_q;
integer p0b_own_prints;
// bus-handback margin census (tenure-close AREF class feasibility):
// back_q rise (bus returned to the CPU) -> next CPU REQ, edges
reg        p0b_backq_d, p0b_hbarm;
reg [63:0] p0b_hbt;
integer    p0b_hb_min, p0b_hb_cnt;
integer    p0b_hbh [0:15];
initial begin
    p0b_own_q = 1'b0; p0b_own_prints = 0;
    p0b_backq_d = 1'b1; p0b_hbarm = 1'b0;
    p0b_hb_min = 1 << 30; p0b_hb_cnt = 0;
    for (p0i = 0; p0i < 16; p0i = p0i + 1) p0b_hbh[p0i] = 0;
end
always @(posedge i_CLK) if (p0b_on && i_RST_n) begin
    // steal-window instants (datum-divergence attribution)
    p0b_own_q <= o_MNT_OWN;
    if (o_MNT_OWN && !p0b_own_q && p0b_own_prints < 40) begin
        p0b_own_prints = p0b_own_prints + 1;
        $display("[p0b] STEAL-OWN rise #%0d debt=%0d due=%0d t=%0t",
                 p0b_own_prints, mnt_debt, ref_due, $time);
    end
    if (i_CBR) begin p0b_lastcbr <= svm_cyc; p0b_cbrseen <= 1'b1; end

    // handback margin: arm at each back_q rise, close at the next CPU REQ
    p0b_backq_d <= back_q;
    if (cpu_take && (p0b_hbarm || (back_q && !p0b_backq_d))) begin
        p0b_hbarm <= 1'b0;
        p0b_D = (back_q && !p0b_backq_d) ? 0 : int'(svm_cyc - p0b_hbt);
        p0b_hb_cnt = p0b_hb_cnt + 1;
        if (p0b_D < p0b_hb_min) p0b_hb_min = p0b_D;
        p0b_hbh[(p0b_D > 15) ? 15 : p0b_D] =
            p0b_hbh[(p0b_D > 15) ? 15 : p0b_D] + 1;
    end
    else if (back_q && !p0b_backq_d) begin
        p0b_hbarm <= 1'b1;
        p0b_hbt   <= svm_cyc;
    end

    if (cpu_take) begin
        p0b_treq[cq_wp] <= svm_cyc;
        p0b_spec[cq_wp] <= p0b_spec_c;
        p0b_why [cq_wp] <= p0b_why_c;
        p0b_cprx[cq_wp] <= p0b_cbrseen && ((svm_cyc - p0b_lastcbr) <= 64'd12);
        p0b_cgap[cq_wp] <= !p0b_cbrseen ? 16'hFFFF :
                           ((svm_cyc - p0b_lastcbr) > 64'd65534) ? 16'hFFFF
                                            : 16'(svm_cyc - p0b_lastcbr);
        p0b_rcls[cq_wp] <= svm_class_now();
    end

    // CPU read unit dispatched (serve slot loads on the same observed edge)
    if (eng_take_c && sv_load) begin
        p0b_act <= 1'b1;
        p0b_nor <= sv_load_nor;
        p0b_sp  <= p0b_spec[op_slot];
        p0b_wy  <= p0b_why [op_slot];
        p0b_cb  <= p0b_cprx[op_slot];
        p0b_cg  <= p0b_cgap[op_slot];
        p0b_cl  <= p0b_rcls[op_slot];
        p0b_t0  <= p0b_treq[op_slot];
        p0b_A   <= 32'((svm_cyc - 64'd1) - p0b_treq[op_slot]);
        p0b_ad  <= op_addr;
    end
    else if (p0b_act && de_rpop) begin
        // first pop of the live read unit: commit the record
        p0b_act <= 1'b0;
        p0b_D = int'(svm_cyc - p0b_t0);
        p0b_m = p0b_D - int'(p0b_A) - 9;   // CL3 law: D >= A + 9 (tap 4;
                                           // fast-dispatch units have A=0)
        if (p0b_nor) begin
            p0b_nor_units = p0b_nor_units + 1;
            if (p0b_D < p0b_nor_minD) p0b_nor_minD = p0b_D;
        end
        else begin
            p0b_units = p0b_units + 1;
            p0b_cls_units[p0b_cl] = p0b_cls_units[p0b_cl] + 1;
            if (p0b_D < p0b_minD) p0b_minD = p0b_D;
            if (p0b_sp) begin
                p0b_mh_s[(p0b_m > 15) ? 15 : p0b_m] =
                    p0b_mh_s[(p0b_m > 15) ? 15 : p0b_m] + 1;
                if (p0b_A != 32'd0) begin
                    // predicate sanity: a spec-eligible unit must have
                    // dispatched at the accept edge (fast-dispatch arm)
                    p0b_specA1viol = p0b_specA1viol + 1;
                    if (p0b_specA1viol <= 10)
                        $display("[p0b] SPEC-BUT-A!=0 A=%0d D=%0d addr=%08x cls=%0d t=%0t",
                                 p0b_A, p0b_D, {3'd0, p0b_ad}, p0b_cl, $time);
                end
            end
            else begin
                p0b_nspec = p0b_nspec + 1;
                p0b_mh_n[(p0b_m > 15) ? 15 : p0b_m] =
                    p0b_mh_n[(p0b_m > 15) ? 15 : p0b_m] + 1;
                if (p0b_m == 0) begin
                    p0b_brk_cls[p0b_cl] = p0b_brk_cls[p0b_cl] + 1;
                    for (p0i = 0; p0i < 8; p0i = p0i + 1)
                        if (p0b_wy[p0i]) p0b_whyc[p0i] = p0b_whyc[p0i] + 1;
                    if (p0b_brk_prints < 40) begin
                        p0b_brk_prints = p0b_brk_prints + 1;
                        $display("[p0b] BREAKER cls=%0d A=%0d D=%0d why=%02x addr=%08x cbr_gap=%0d t=%0t",
                                 p0b_cl, p0b_A, p0b_D, p0b_wy,
                                 {3'd0, p0b_ad}, p0b_cg, $time);
                    end
                end
            end
            if (p0b_cb) begin
                p0b_cbr_units = p0b_cbr_units + 1;
                if (p0b_D < p0b_cbr_minD) p0b_cbr_minD = p0b_D;
                if (p0b_cbr_prints < 50) begin
                    p0b_cbr_prints = p0b_cbr_prints + 1;
                    $display("[p0b] CBRUNIT gap=%0d A=%0d D=%0d spec=%0d why=%02x addr=%08x t=%0t",
                             p0b_cg, p0b_A, p0b_D, p0b_sp, p0b_wy,
                             {3'd0, p0b_ad}, $time);
                end
            end
        end
    end

    // row-split census
    if ((tr_cas_r || tr_cas_w) && cross_now) begin
        if (op_blit)     p0b_sp_blit    = p0b_sp_blit + 1;
        else if (op_nor) p0b_sp_norrd   = p0b_sp_norrd + 1;
        else if (op_wr)  p0b_sp_cs3wr   = p0b_sp_cs3wr + 1;
        else             p0b_sp_cs3read = p0b_sp_cs3read + 1;
    end

    // refresh-supply mix (which qualifier class fired; i_CBR checked first)
    if (ref_disp) begin
        if (i_CBR)                p0b_ref_cbr  = p0b_ref_cbr  + 1;
        else if (w_ord_ctr >= 5'd6) p0b_ref_word = p0b_ref_word + 1;
        else if (o_MNT_OWN)       p0b_ref_own  = p0b_ref_own  + 1;
        else if (o_LD_BUSY)       p0b_ref_ldb  = p0b_ref_ldb  + 1;
        else if (flush)           p0b_ref_fl   = p0b_ref_fl   + 1;
    end

    // blit units: REQ->dispatch delay + dispatch->first-DE, split by
    // held (dispatch later than the first grant-visible edge) vs unheld
    if (i_BF_REQ) p0b_btreq <= svm_cyc;
    if (eng_take_b) begin
        p0b_bact   <= 1'b1;
        p0b_bfirst <= 1'b1;
        p0b_bdisp  <= svm_cyc - 64'd1;
        p0b_bheld  <= p0b_bgvv && (((svm_cyc - 64'd1) - p0b_bgv) != 64'd0);
        p0b_bwyq   <= p0b_bwy;
        p0b_bgvv   <= 1'b0;
        p0b_b_units = p0b_b_units + 1;
        p0b_D = int'((svm_cyc - 64'd1) - p0b_btreq);
        p0b_b_Ah[(p0b_D > 15) ? 15 : p0b_D] =
            p0b_b_Ah[(p0b_D > 15) ? 15 : p0b_D] + 1;
    end
    else if (!p0b_bgvv && bq_v && !back_q) begin
        p0b_bgv  <= svm_cyc;
        p0b_bgvv <= 1'b1;
        p0b_bwy  <= p0b_bwy_c;             // blockers at the first eligible edge
    end
    else if (p0b_bgvv && bq_v && !back_q) begin
        p0b_bwy  <= p0b_bwy | p0b_bwy_c;   // accumulate blockers over the wait
    end
    if (p0b_bact && p0b_bfirst && i_BF_DE && !eng_take_b) begin
        p0b_bfirst <= 1'b0;
        p0b_D = int'(svm_cyc - p0b_bdisp);
        if (p0b_D < p0b_b_minDD) p0b_b_minDD = p0b_D;
        if (p0b_D > p0b_b_maxDD) p0b_b_maxDD = p0b_D;
        if (p0b_bheld) begin
            p0b_b_held = p0b_b_held + 1;
            if (p0b_D < p0b_bh_minDD) p0b_bh_minDD = p0b_D;
            if (p0b_bh_prints < 20) begin
                p0b_bh_prints = p0b_bh_prints + 1;
                $display("[p0b] BHELD DD=%0d why=%02x t=%0t",
                         p0b_D, p0b_bwyq, $time);
            end
        end
        else if (p0b_D < p0b_bu_minDD) p0b_bu_minDD = p0b_D;
    end
end

final if (p0b_on) begin
    $display("[p0b] ==== CL3 Phase 0b census ====");
    $display("[p0b] CS3 read units=%0d spec=%0d nonspec=%0d minD=%0d spec-sanity-viol=%0d",
             p0b_units, p0b_units - p0b_nspec, p0b_nspec, p0b_minD, p0b_specA1viol);
    for (p0i = 0; p0i < 16; p0i = p0i + 1) if (p0b_mh_s[p0i] != 0)
        $display("[p0b]   spec  m=%0d%s : %0d", p0i, (p0i == 15) ? "+" : "", p0b_mh_s[p0i]);
    for (p0i = 0; p0i < 16; p0i = p0i + 1) if (p0b_mh_n[p0i] != 0)
        $display("[p0b]   nspec m=%0d%s : %0d", p0i, (p0i == 15) ? "+" : "", p0b_mh_n[p0i]);
    for (p0i = 0; p0i < 7; p0i = p0i + 1) if (p0b_cls_units[p0i] != 0)
        $display("[p0b]   cls %0d units=%0d breakers=%0d", p0i,
                 p0b_cls_units[p0i], p0b_brk_cls[p0i]);
    $display("[p0b] breaker why-bit counts [eng rp rfc rrd rc cq bq sv] = %0d %0d %0d %0d %0d %0d %0d %0d",
             p0b_whyc[7], p0b_whyc[6], p0b_whyc[5], p0b_whyc[4],
             p0b_whyc[3], p0b_whyc[2], p0b_whyc[1], p0b_whyc[0]);
    $display("[p0b] CBR-proximate units=%0d minD=%0d", p0b_cbr_units, p0b_cbr_minD);
    $display("[p0b] NOR units=%0d minD=%0d", p0b_nor_units, p0b_nor_minD);
    $display("[p0b] splits: cs3read=%0d cs3wr=%0d nor=%0d blit=%0d",
             p0b_sp_cs3read, p0b_sp_cs3wr, p0b_sp_norrd, p0b_sp_blit);
    $display("[p0b] blit units=%0d disp->firstDE min=%0d max=%0d",
             p0b_b_units, p0b_b_minDD, p0b_b_maxDD);
    $display("[p0b] blit held=%0d heldMinDD=%0d unheldMinDD=%0d",
             p0b_b_held, p0b_bh_minDD, p0b_bu_minDD);
    $display("[p0b] handback: rises-with-REQ=%0d minH=%0d", p0b_hb_cnt, p0b_hb_min);
    for (p0i = 0; p0i < 16; p0i = p0i + 1) if (p0b_hbh[p0i] != 0)
        $display("[p0b]   handback H=%0d%s : %0d", p0i, (p0i == 15) ? "+" : "", p0b_hbh[p0i]);
    $display("[p0b] refresh supply: cbr=%0d word=%0d own=%0d ldb=%0d flush=%0d",
             p0b_ref_cbr, p0b_ref_word, p0b_ref_own, p0b_ref_ldb, p0b_ref_fl);
    for (p0i = 0; p0i < 16; p0i = p0i + 1) if (p0b_b_Ah[p0i] != 0)
        $display("[p0b]   blit reqA=%0d%s : %0d", p0i, (p0i == 15) ? "+" : "", p0b_b_Ah[p0i]);
    $display("[p0b] ==== end ====");
end
`endif

//----------------------------------------------------------------------------
// SignalTap v2.4 observer bank (bug3 "zero-serve thief" tap) - one-edge
// registered snapshot of the engine/queue/serve state.  SignalTap resolves
// REGISTERS only (a (*keep*) wire came up missing at the v2.3 insertion),
// so every node is a register captured on the same i_CLK edge: rows are
// mutually skew-free and uniformly one cycle behind the raw event.  z4_poe
// is THE trigger: a DE pop hitting an empty read FIFO with no same-edge
// push = the serve-desync instant - no benign fire class exists for it
// (unlike the v2.x o_G_RDATA==0 gate, which fires on healthy head/gap
// cycles).  cq/est/sv/op fields photograph the engine and both queues
// around the instant; z4_cqn as a trigger input also lets the bench
// re-trigger on cq_n >= 2 (the queue-depth event no sim-reachable traffic
// produces) with a GUI edit.  Observer only: nothing feeds back.
//----------------------------------------------------------------------------
(* preserve, noprune *) reg        z4_poe;
(* preserve, noprune *) reg        z4_rpop, z4_bfde, z4_rvalid, z4_rpush;
(* preserve, noprune *) reg [5:0]  z4_rcnt;
(* preserve, noprune *) reg [3:0]  z4_est;
(* preserve, noprune *) reg [2:0]  z4_cqn;
(* preserve, noprune *) reg [1:0]  z4_cqwp, z4_cqrp;
(* preserve, noprune *) reg        z4_svact, z4_svnor, z4_svload;
(* preserve, noprune *) reg [4:0]  z4_svpops;
(* preserve, noprune *) reg        z4_hdv, z4_hdwr, z4_hdburst;
(* preserve, noprune *) reg [28:0] z4_hdaddr;
(* preserve, noprune *) reg        z4_opblit, z4_opwr, z4_opnor;
(* preserve, noprune *) reg        z4_opburst, z4_opldr;
(* preserve, noprune *) reg [28:0] z4_opaddr;
(* preserve, noprune *) reg        z4_req, z4_de, z4_wr;
(* preserve, noprune *) reg        z4_hwr, z4_hrm, z4_hwm;
(* preserve, noprune *) reg        z4_etc, z4_etb, z4_bqv, z4_wdv;
always @(posedge i_CLK) begin
    z4_poe    <= rdf_pop && !rdf_valid && !rdf_push_c;
    z4_rpop   <= de_rpop;
    z4_bfde   <= i_BF_DE;
    z4_rvalid <= rdf_valid;
    z4_rpush  <= rdf_push_c;
    z4_rcnt   <= rdf_cnt;
    z4_est    <= est;
    z4_cqn    <= cq_n;
    z4_cqwp   <= cq_wp;
    z4_cqrp   <= cq_rp;
    z4_svact  <= sv_active;
    z4_svnor  <= sv_nor;
    z4_svload <= sv_load;
    z4_svpops <= sv_pops;
    z4_hdv    <= hd_v;
    z4_hdwr   <= hd_wr;
    z4_hdburst<= hd_burst;
    z4_hdaddr <= hd_addr;
    z4_opblit <= op_blit;
    z4_opwr   <= op_wr;
    z4_opnor  <= op_nor;
    z4_opburst<= op_burst;
    z4_opldr  <= op_ldr;
    z4_opaddr <= op_addr;
    z4_req    <= i_MEM_REQ;
    z4_de     <= i_MEM_DE;
    z4_wr     <= i_MEM_WR;
    z4_hwr    <= h_wr;
    z4_hrm    <= h_rmine;
    z4_hwm    <= h_wmine;
    z4_etc    <= eng_take_c;
    z4_etb    <= eng_take_b;
    z4_bqv    <= bq_v;
    z4_wdv    <= wd_valid;
end
wire _unused_z4 = &{1'b0, z4_poe, z4_rpop, z4_bfde, z4_rvalid, z4_rpush,
                    z4_rcnt, z4_est, z4_cqn, z4_cqwp, z4_cqrp, z4_svact,
                    z4_svnor, z4_svload, z4_svpops, z4_hdv, z4_hdwr,
                    z4_hdburst, z4_hdaddr, z4_opblit, z4_opwr, z4_opnor,
                    z4_opburst, z4_opldr, z4_opaddr, z4_req, z4_de, z4_wr,
                    z4_hwr, z4_hrm, z4_hwm, z4_etc, z4_etb, z4_bqv,
                    z4_wdv, 1'b0};

// engine-quiet view (see the port comment): purely observational.
assign o_ENG_IDLE = (est == E_IDLE) && cq_empty && !sv_active;
endmodule

//============================================================================
// cv1s_fifo - small synchronous FWFT FIFO (MLAB class): single write port,
// async head read, power-of-two depth, synchronous flush, occupancy count.
// Pushes and pops may coincide; a pop takes effect at the closing edge of
// its cycle (the head is consumed combinationally within the cycle).
//============================================================================
module cv1s_fifo #(
    parameter W  = 32,
    parameter D  = 16,
    parameter AW = $clog2(D)
)(
    input  wire         i_CLK,
    input  wire         i_RST_n,
    input  wire         i_FLUSH,
    input  wire         i_PUSH,
    input  wire [W-1:0] i_DATA,
    input  wire         i_POP,
    output wire [W-1:0] o_HEAD,
    output wire         o_VALID,
    output wire [AW:0]  o_CNT
);

(* ramstyle = "MLAB" *) reg [W-1:0] mem [0:D-1];
reg [AW:0] wp, rp;

always @(posedge i_CLK) if (i_PUSH) mem[wp[AW-1:0]] <= i_DATA;

always @(posedge i_CLK) begin
    if (!i_RST_n || i_FLUSH) begin
        wp <= '0;
        rp <= '0;
    end
    else begin
        if (i_PUSH) wp <= wp + 1'd1;
        if (i_POP)  rp <= rp + 1'd1;
    end
end

`ifdef CV1K_RDW_HOSTILE
//tb-only ADVERSARIAL silicon model (never synthesized): MLAB writes land
//mid-cycle, so a same-edge same-cell write makes this combinational head
//DONT_CARE on silicon.  Serve inverted data on exactly those cycles - if
//every consumer is VALID-gated or served by the early bypass, no trace
//moves and the no-consumption contract is proven for real traffic.
wire rdwh_col = i_PUSH && (wp[AW-1:0] == rp[AW-1:0]);
assign o_HEAD = rdwh_col ? ~mem[rp[AW-1:0]] : mem[rp[AW-1:0]];
`ifndef SYNTHESIS
longint unsigned rdwh_cnt;
always @(posedge i_CLK) if (rdwh_col) rdwh_cnt <= rdwh_cnt + 1;
final $display("[rdwc] %m head collisions=%0d", rdwh_cnt);
`endif
`else
assign o_HEAD  = mem[rp[AW-1:0]];
`endif
assign o_VALID = wp != rp;
assign o_CNT   = wp - rp;

`ifndef SYNTHESIS
reg pop_mt_q = 1'b0;
always @(posedge i_CLK) if (i_RST_n && !i_FLUSH) begin
    // pop+push on empty is the LEGAL last-instant case: the consumer is
    // served by the early-serve bypass, pointers stay consistent.  Only
    // a pop with NO same-edge push is an underflow.  The fatal fires one
    // edge LATE so every same-edge context print lands in the log first.
    // (CV1K_ZSERVE_HOSTILE: underflow is the MODELED silicon behavior -
    // rp advances, the consumer captured zeros - so the fatal is off.)
    if (pop_mt_q)
`ifdef CV1K_ZSERVE_HOSTILE
        pop_mt_q <= 1'b0;
`else
        $fatal(2, "[cv1s_fifo] pop on empty (previous edge) t=%0t", $time);
`endif
    if (i_POP && !i_PUSH && wp == rp) begin
        $display("[cv1s_fifo] pop on empty: wp=%0d rp=%0d push=%b t=%0t",
                 wp, rp, i_PUSH, $time);
        pop_mt_q <= 1'b1;
    end
    if (i_PUSH && !i_POP && (wp - rp) == (1 << AW))
        $fatal(2, "[cv1s_fifo] overflow t=%0t", $time);
end
`endif

endmodule
`default_nettype wire
