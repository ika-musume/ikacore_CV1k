`default_nettype none
//============================================================================
// CV1k_ddr3_harness.sv - shared-DDR3 train arbiter + MiSTer DDRAM face [H7a/I-4.3]
//
// The swappable memory backend of the three-layer stack (blit_top ->
// blit_batch -> HERE).  Multiplexes the port's tenants onto the single
// FPGA->HPS SDRAM bridge, at TRAIN granularity, non-preemptive, priority
//
//     video line fetch  >  rotated-scanout strip trains (R10)
//                       >  blit_batch trains  >  NAND page fill  >  YMZ
//
// exactly the FINDINGS.md §5.1 scheduling rule: every client's occupancy is
// a bounded train, so lower-priority injections look like the latency tails
// the engine's run-ahead already absorbs, and the video's worst wait (one
// whole batch train, ~5-8 us) is what blit_video's 1-hline prefetch buffer
// is sized against.
//
// Clients:
//   * video (blit_video PREFETCH=1 o_lf face): one request = one 88-word
//     line window at (y, x0), x wrapping mod 8192 px inside the row -> at
//     most two DDRAM bursts.  Requests are latched, served between trains.
//   * blit_batch: read burst commands (one per objline segment, pipelined
//     back-to-back so the controller exposes ONE latency per train) and
//     posted write words.  The batch's own o_rd_train/o_wr_train framing
//     delimits its port ownership; the harness never breaks a train.
//   * NAND (step 5): one 264-word page-register fill per request, single
//     train; plus a posted-write face for program (264 words) and block
//     erase (16,896 words) trains, which yield to video between words.
//   * YMZ (H7b.5): audio-sample reads out of the DDR3-resident u23/u24
//     images, single train per request - the reserved
//     slot; the YMZ770 frontend itself is a later phase, so today the
//     client is exercised by the sim-only probe in ikacore_CV1k.sv.
//   * nvram (section C): CV1k_nvram's save-file reader - short bursts of
//     the DDR3-resident NAND image, lowest priority, only while the HPS
//     is uploading the .nvm.
//   * rotscan (R10): CV1k_rotscan's direct-VRAM column-strip reads - a
//     STREAM of short bursts (240 x 2 beats per strip, one strip per
//     327 us) on a req/ack level protocol, issued back-to-back as one
//     pipelined command train (~5 us tenure, the batch-train class).
//     Ownership yields to a pending video line train between bursts
//     (the client's addr/len simply hold) and re-arms ahead of the
//     batch, so the video client's worst wait is unchanged.  With
//     rotation off the client never requests - dead silicon.
//
// DDRAM protocol (MiSTer f2sdram face, 64-bit words): commands accepted
// when !DDRAM_BUSY; reads return BURSTCNT words in order on DDRAM_DOUT_READY
// (commands may pipeline ahead - in-order completion); writes are one WE
// word each (BURSTCNT=1 - write burst formation is an H7b optimization,
// costed as-is by the TB port model so sim and target agree).  Read bursts
// are split at 128 words (the calibrated model's BL_MAX).
//
// Address map: VRAM_BASE_W + flat-pixel-word (23 bit) for video/batch; the
// NAND client passes a pre-mapped word address (its image lives elsewhere
// in DDR3).  All addresses are 64-bit-word units on DDRAM_ADDR.
//============================================================================
module CV1k_ddr3_harness #(
    parameter [28:0] VRAM_BASE_W = 29'h0608_0000  // byte 0x3040_0000 >> 3
)(
    input  wire        i_CLK,
    input  wire        i_RST_n,

    //------------------------------------------------------------------
    // client 0: video line trains (absolute priority)
    //------------------------------------------------------------------
    input  wire        i_lf_req,
    input  wire [11:0] i_lf_y,
    input  wire [12:0] i_lf_x0,        // 32-px aligned
    output wire        o_lf_dvld,
    output wire [63:0] o_lf_data,

    //------------------------------------------------------------------
    // client 0b: rotated-scanout strip stream (R10; right below video).
    // i_rs_req is a LEVEL: one burst per o_rs_ack pulse, the client
    // advances addr/len the cycle after each ack and drops the level
    // after its last burst.
    //------------------------------------------------------------------
    input  wire        i_rs_req,
    input  wire [28:0] i_rs_addr,       // pre-mapped burst start word
    input  wire [7:0]  i_rs_len,        // words (<=128, one burst)
    output reg         o_rs_ack,        // registered 1-cycle per-burst pulse
    output wire        o_rs_dvld,
    output wire [63:0] o_rs_data,

    //------------------------------------------------------------------
    // client 1: blit_batch train port
    //------------------------------------------------------------------
    input  wire        i_prd_req,
    input  wire [22:0] i_prd_addr,
    input  wire [10:0] i_prd_len,
    output wire        o_prd_rdy,
    output wire        o_prd_dvld,
    output wire [63:0] o_prd_data,
    input  wire        i_pwr_req,
    input  wire [22:0] i_pwr_addr,
    input  wire [63:0] i_pwr_data,
    input  wire [3:0]  i_pwr_be,       // pixel lanes -> byte-pair enables
    output wire        o_pwr_rdy,
    input  wire        i_rd_train,
    input  wire        i_wr_train,

    //------------------------------------------------------------------
    // client 2: NAND page fill (step 5; tie i_nd_req=0 until then)
    //------------------------------------------------------------------
    input  wire        i_nd_req,
    input  wire [28:0] i_nd_addr,      // pre-mapped DDRAM word address
    input  wire [10:0] i_nd_len,
    output wire        o_nd_rdy,
    output wire        o_nd_dvld,
    output wire [63:0] o_nd_data,
    // posted-write face (program / erase trains): i_nd_we is a LEVEL, one
    // word at i_nd_addr per o_nd_wack pulse.  The ack is registered, so
    // DDRAM_BUSY never reaches the client's cone (the r7 skid lesson) and
    // no skid register is needed here.
    input  wire        i_nd_we,
    input  wire [63:0] i_nd_wdata,
    output reg         o_nd_wack,

    //------------------------------------------------------------------
    // client 3: YMZ sample reads (H7b.5; lowest priority, single train)
    //------------------------------------------------------------------
    input  wire        i_ym_req,
    input  wire [28:0] i_ym_addr,      // pre-mapped DDRAM word address
    input  wire [10:0] i_ym_len,
    output wire        o_ym_rdy,
    output wire        o_ym_dvld,
    output wire [63:0] o_ym_data,

    //------------------------------------------------------------------
    // client 4: nvram save reader (CV1k_nvram; lowest priority).  Same
    // level/registered-ack shape as the rotscan client: one burst per
    // o_nv_ack, the client advances addr/len after the ack and drops the
    // level when its last burst is out.  Dead silicon between saves.
    //------------------------------------------------------------------
    input  wire        i_nv_req,
    input  wire [28:0] i_nv_addr,      // pre-mapped burst start word
    input  wire [7:0]  i_nv_len,       // words (<=128, one burst)
    output reg         o_nv_ack,
    output wire        o_nv_dvld,
    output wire [63:0] o_nv_data,

    //------------------------------------------------------------------
    // client 5: save-state copy engine (CV1k_sscopy; LOWEST priority).
    // Same shape as the NAND client - 128-word read bursts through the
    // shared splitter plus a posted-write face - because the save-state
    // legs are DDR3->DDR3 copies that read a chunk and write it back.
    // Dead silicon outside a save or a restore.
    //------------------------------------------------------------------
    input  wire        i_ss_req,
    input  wire [28:0] i_ss_addr,
    input  wire [10:0] i_ss_len,
    output wire        o_ss_rdy,
    output wire        o_ss_dvld,
    output wire [63:0] o_ss_data,
    input  wire        i_ss_we,
    input  wire [63:0] i_ss_wdata,
    output reg         o_ss_wack,

    //------------------------------------------------------------------
    // MiSTer DDRAM face
    //------------------------------------------------------------------
    output wire        DDRAM_CLK,
    input  wire        DDRAM_BUSY,
    output reg  [7:0]  DDRAM_BURSTCNT,
    output reg  [28:0] DDRAM_ADDR,
    input  wire [63:0] DDRAM_DOUT,
    input  wire        DDRAM_DOUT_READY,
    output reg         DDRAM_RD,
    output reg  [63:0] DDRAM_DIN,
    output reg  [7:0]  DDRAM_BE,
    output reg         DDRAM_WE
);

    assign DDRAM_CLK = i_CLK;

    localparam [2:0] OWN_NONE = 3'd0, OWN_VID = 3'd1,
                     OWN_BAT  = 3'd2, OWN_ND  = 3'd3, OWN_YMZ = 3'd4,
                     OWN_NV   = 3'd5, OWN_RS   = 3'd6, OWN_SS = 3'd7;
    reg [2:0] own /*verilator public_flat_rd*/;

    // ---------------------------------------------------------------------
    // in-order read-return routing: one {owner} tag + word count per issued
    // DDRAM read burst (f2sdram completes in order).  16 batch segments + 2
    // video + NAND/YMZ splits fit in 32.  Occupancy is DERIVED from the
    // pointers - a shared up/down counter written from both the pop logic
    // and a same-edge push loses one of the updates (last NBA wins) and
    // desyncs the routing.  The 1-cycle head-reload bubble after each
    // burst is covered by the >=2-cycle inter-burst data gap (G_CMD + the
    // first word's beta).
    // ---------------------------------------------------------------------
    // two MLAB copies of the tag queue behind ONE write port: plane A is
    // read at the head (oq_rp) for the routing tag and the idle reload,
    // plane B at oq_rp1 (== oq_rp + 1, carried as a register so both read
    // addresses are registered) for the H8o chain load.  Unregistered
    // outputs keep every use in the cycle it was in.  No read ever hits the
    // slot a push writes: a push targets oq_wp, the reload/chain reads are
    // guarded by oq_wp != their address, and ret_own only matters under
    // oq_head_v, which implies the head was pushed in an earlier cycle
    // (wp advances past rp on the push and never wraps back - occupancy is
    // capped at 31 by oq_room_q).
    (* ramstyle = "MLAB, no_rw_check" *) reg [10:0] oq_a [0:31];  // {owner[2:0], len[7:0]}
    (* ramstyle = "MLAB, no_rw_check" *) reg [7:0]  oq_b [0:31];  // len only
    reg [4:0]  oq_wp, oq_rp, oq_rp1;   // oq_rp1 == oq_rp + 1
    reg [7:0]  oq_left /*verilator public_flat_rd*/;
    reg        oq_head_v /*verilator public_flat_rd*/;

    // H7b.8e: the room check is a REGISTERED flag off the pre-edge pointers
    // (threshold 28 vs the old live-compare 30: one gap-window push keeps
    // the checked-push bound at occ <= 29, +2 room-exempt video entries =
    // 31 < 32 -- the identical guarantee, with the pointer subtract out of
    // the issue/WE cone).  Real occupancy never exceeds ~20 (16 batch + 2
    // video + NAND/YMZ splits), so the flag never actually deasserts.
    reg        oq_room_q;
    wire [10:0] oq_head_d = oq_a[oq_rp];
    wire [7:0]  oq_next_d = oq_b[oq_rp1];
    wire [2:0]  ret_own   = oq_head_d[10:8];

    // H7b.8e: the f2sdram return pair is RELAYED through one register stage
    // (data + valid + the head TAG captured together, so a burst-boundary
    // head advance cannot re-route the delayed word) before the video /
    // batch / YMZ clients consume it -- the framework's DOUT/DOUT_READY
    // launch (HPS-corner placement + clock-network skew) stops reaching
    // their capture registers directly.  Those clients' fills shift +1
    // i_CLK with train-level slack; the oq bookkeeping stays on the RAW
    // pair.  r5: the NAND client joins the relay -- its raw f2sdram ->
    // mode-FSM decode was the fit-#2 -2.58 family.  The +1 shifts every
    // page-fill word and the fill completion (hence the R/B# rise) by one
    // i_CLK; the CPU polls R/B# through the CPLD on the CKIO grid (3 x
    // slower), and the shift is proven absorbed by the datum gauntlet
    // (FASTBOOT byte-identical + NAND stream byte-identical in the
    // matrix).  If a future workload ever lands an R/B# rise exactly on
    // a poll boundary, this is the register to revisit.
    reg         rq_vld;
    reg  [63:0] rq_data;
    reg  [2:0]  rq_own;
    // The save-state client gets its own copy of the return data so it
    // adds no fan-out to rq_data (fit ssB_s7: the sixth sink pushed the
    // c153 worst path from -1.87 to -2.99 ns, rq_data -> nand/rotscan RAMs).
    // Same edge, same value: cycle-identical to rq_data.
    (* preserve, dont_merge *) reg [63:0] rq_data_ss;

    always_ff @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) begin
            rq_vld     <= 1'b0;
            rq_data    <= 64'd0;
            rq_data_ss <= 64'd0;
            rq_own     <= 3'd0;
        end
        else begin
            rq_vld     <= DDRAM_DOUT_READY && oq_head_v;
            rq_data    <= DDRAM_DOUT;
            rq_data_ss <= DDRAM_DOUT;
            rq_own     <= ret_own;
        end
    end

    assign o_lf_dvld  = rq_vld && (rq_own == OWN_VID);
    assign o_lf_data  = rq_data;
    assign o_prd_dvld = rq_vld && (rq_own == OWN_BAT);
    assign o_prd_data = rq_data;
    assign o_nd_dvld  = rq_vld && (rq_own == OWN_ND);
    assign o_nd_data  = rq_data;
    assign o_ym_dvld  = rq_vld && (rq_own == OWN_YMZ);
    assign o_ym_data  = rq_data;
    assign o_rs_dvld  = rq_vld && (rq_own == OWN_RS);
    assign o_rs_data  = rq_data;
    assign o_nv_dvld  = rq_vld && (rq_own == OWN_NV);
    assign o_nv_data  = rq_data;
    assign o_ss_dvld  = rq_vld && (rq_own == OWN_SS);
    assign o_ss_data  = rq_data_ss;

    // ---------------------------------------------------------------------
    // pending video request (latched; served between trains)
    // ---------------------------------------------------------------------
    reg        vid_pend;
    reg [11:0] vid_y;
    reg [12:0] vid_x0;

    // video window as 1-2 bursts: 88 words from word (y*2048 + x0/4),
    // wrapping mod 2048 words inside the row.  88 = the reference's own
    // per-line window (11 tiles x 8 READs, docs/p6_census.md §A.4); x0 is
    // 4-px granular so vid_w0 is exact.
    wire [10:0] vid_w0    = {vid_x0[12:2]};          // start word in row
    wire [11:0] vid_rem   = 12'd2048 - {1'b0, vid_w0};
    wire [7:0]  vid_len1  = (vid_rem < 12'd88) ? vid_rem[7:0] : 8'd88;
    wire [7:0]  vid_len2  = 8'd88 - vid_len1;

    // ---------------------------------------------------------------------
    // batch read command splitter (segments may exceed one DDRAM burst)
    // ---------------------------------------------------------------------
    // ONE macro-command splitter, shared by the batch / NAND / YMZ read
    // clients: each loads and drains it inside its own OWN_* state and no
    // owner can release with xp_v set (every release/yield term carries
    // !xp_v, and bat_busy carries it for OWN_BAT), so the three are never
    // live together and every reader below is already own-qualified.
    reg        xp_v;                   // read macro-cmd in flight
    reg [28:0] xp_addr;
    reg [22:0] xp_voff;
    reg [10:0] xp_left;
    // 128 is BOARD-PROVEN; do not cap it for the scaler's sake.  The R6
    // BL_MAX=32 experiment (2026-09-02, reverted same round) made the
    // rotation rowscroll WORSE and put the L7 lateness meter in
    // violation: on the real HPS f2sdram every command pays a
    // re-arbitration/latency overhead the sim slave does not model, so
    // 4x the commands = slower trains AND more controller churn against
    // ascal.  Burst-length conclusions from ddr3_beh do NOT transfer to
    // the board.
    localparam [10:0] BL_MAX = 11'd128;

    wire [7:0] xp_burst  = (xp_left > BL_MAX) ? 8'(BL_MAX) : xp_left[7:0];
    // Split batch read bursts at the 2^23-word VRAM ceiling so wrapped row-0
    // reads wrap modulo 64 MB back to VRAM_BASE_W instead of crossing the boundary.
    wire [7:0] bat_cap   = (&xp_voff[22:7]) ? (8'd128 - {1'b0, xp_voff[6:0]}) : 8'(BL_MAX);
    wire [7:0] bat_burst = (xp_left > {3'd0, bat_cap}) ? bat_cap : xp_left[7:0];

    // accept a batch read command only when the splitter register is free
    // (commands still pipeline: the splitter drains at DDRAM accept rate)
    assign o_prd_rdy = (own == OWN_BAT) && !xp_v;
    assign o_nd_rdy  = (own == OWN_ND)  && !xp_v;
    assign o_ym_rdy  = (own == OWN_YMZ) && !xp_v;
    assign o_ss_rdy  = (own == OWN_SS)  && !xp_v;

    // r7: one-word posted-write skid.  The old ready ANDed (!DDRAM_WE ||
    // !DDRAM_BUSY) into the client's pop/emit cone -- DDRAM_BUSY is the
    // f2sdram waitrequest, so an HPS-corner launch sat inside the batch's
    // bb_wfifo o_af next-value (the r6 ship -2.54 family).  With the skid
    // the ready reads LOCAL registers only; the word that would have
    // stalled on BUSY parks here, and the face sees the SAME words at the
    // SAME BUSY-gated instants (the steer below loads the WE stage
    // directly whenever it is free-or-freeing, so sustained full-rate
    // flow is untouched; only the client-visible stall onset/release
    // shifts by one word around BUSY episodes -- flow-control elasticity,
    // datum-gated).
    reg         bw_v;
    reg  [28:0] bw_addr;
    reg  [63:0] bw_data;
    reg  [7:0]  bw_be;

    // batch writes pass through whenever the batch owns the port and the
    // skid slot is free (a held WE word leaves exactly when !BUSY; the
    // steer keeps same-edge reload, so posted words still flow full-rate)
    assign o_pwr_rdy = (own == OWN_BAT) && !DDRAM_RD && !xp_v && !bw_v;

    // batch activity (train framing + live handshakes): OWN_BAT persists
    // while any of it is up or read returns are outstanding for it
    wire bat_busy = i_rd_train || i_wr_train || i_prd_req || i_pwr_req
                    || xp_v || bw_v || DDRAM_WE;

    reg [1:0] vid_seg;                 // 0 idle / 1 first burst / 2 second

    // the one write port: every push site below reduces to its OWN_* state
    // plus the terms that gate its command issue (the state cases are
    // mutually exclusive, so this is a plain 6-way mux; the tag is `own`
    // itself).  A sim invariant at the foot of the file checks it against
    // the pointer motion the case statement still owns.
    wire [7:0] oq_wlen = (own == OWN_VID) ? ((vid_seg == 2'd1) ? vid_len1 : vid_len2)
                       : (own == OWN_RS)  ? i_rs_len
                       : (own == OWN_NV)  ? i_nv_len
                       : (own == OWN_BAT) ? bat_burst
                       :                    xp_burst;
    wire oq_we = (own == OWN_VID) ? ((vid_seg == 2'd1 || vid_seg == 2'd2) && !DDRAM_RD)
               : (own == OWN_RS)  ? (i_rs_req && !o_rs_ack && !vid_pend && !DDRAM_RD && oq_room_q)
               : (own == OWN_BAT) ? (xp_v && !DDRAM_RD && !DDRAM_WE && !bw_v && oq_room_q)
               : (own == OWN_ND)  ? (xp_v && !DDRAM_RD && !DDRAM_WE && oq_room_q)
               : (own == OWN_YMZ) ? (xp_v && !DDRAM_RD && oq_room_q)
               : (own == OWN_NV)  ? (i_nv_req && !o_nv_ack && !vid_pend && !DDRAM_RD && oq_room_q)
               : (own == OWN_SS)  ? (xp_v && !DDRAM_RD && !DDRAM_WE && oq_room_q)
               :                    1'b0;

    always_ff @(posedge i_CLK) begin
        if (oq_we) begin
            oq_a[oq_wp] <= {own, oq_wlen};
            oq_b[oq_wp] <= oq_wlen;
        end
    end

    always_ff @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) begin
            own <= OWN_NONE;
            oq_wp <= '0; oq_rp <= '0; oq_rp1 <= 5'd1;
            oq_room_q <= 1'b0;
            oq_left <= '0; oq_head_v <= 1'b0;
            vid_pend <= 1'b0; vid_y <= '0; vid_x0 <= '0;
            xp_v <= 1'b0; xp_addr <= '0; xp_voff <= '0; xp_left <= '0;
            bw_v <= 1'b0; bw_addr <= '0; bw_data <= '0; bw_be <= '0;
            vid_seg <= 2'd0;
            DDRAM_RD <= 1'b0; DDRAM_WE <= 1'b0;
            DDRAM_BURSTCNT <= '0; DDRAM_ADDR <= '0;
            DDRAM_DIN <= '0; DDRAM_BE <= '0;
            o_rs_ack <= 1'b0;
            o_nv_ack <= 1'b0;
            o_nd_wack <= 1'b0;
            o_ss_wack <= 1'b0;
        end
        else begin
            oq_room_q <= ((oq_wp - oq_rp) < 5'd28);
            o_rs_ack  <= 1'b0;         // 1-cycle pulse (set in OWN_RS only)
            o_nv_ack  <= 1'b0;         // 1-cycle pulse (set in OWN_NV only)
            o_nd_wack <= 1'b0;         // 1-cycle pulse (set in OWN_ND only)
            o_ss_wack <= 1'b0;         // 1-cycle pulse (set in OWN_SS only)

            // latch the video request (one outstanding; a second request
            // before service means a dropped line - the prefetch budget is
            // sized so this cannot happen, assert it)
            if (i_lf_req) begin
`ifndef SYNTHESIS
                if (vid_pend || vid_seg != 2'd0)
                    $display("[ddr3_harness] WARNING: video request overrun t=%0t", $time);
`endif
                vid_pend <= 1'b1;
                vid_y    <= i_lf_y;
                vid_x0   <= i_lf_x0;
            end

            // ------------------------------------------------------------
            // read-return queue head bookkeeping (pop side owns oq_rp;
            // pushes only ever move oq_wp)
            // ------------------------------------------------------------
            if (!oq_head_v && (oq_wp != oq_rp)) begin
                oq_left   <= oq_head_d[7:0];
                oq_head_v <= 1'b1;
            end
            if (DDRAM_DOUT_READY) begin
`ifndef SYNTHESIS
                if (!oq_head_v || oq_left == 8'd0)
                    $fatal(2, "[ddr3_harness] stray DDRAM read word t=%0t", $time);
`endif
                if (oq_left == 8'd1) begin
                    oq_rp  <= oq_rp + 5'd1;
                    oq_rp1 <= oq_rp1 + 5'd1;
                    // H8o gap-free head chain.  The real f2sdram streams
                    // consecutive bursts' returns BACK-TO-BACK (board #15:
                    // busy_max 0 and out_w 0 at the wedge - the face was
                    // clean, the words all arrived, and the old
                    // reload-next-cycle path dropped the boundary word from
                    // rq_vld routing, starving the consumer forever).  The
                    // sim slaves' one-cycle bubble made that path
                    // untestable - the H7b.3 "must confirm f2sdram or add
                    // a skid" contract, now answered: f2sdram does NOT
                    // give the bubble, so the new head loads in the SAME
                    // cycle whenever the queue holds another entry.  A
                    // word on the very next edge then finds oq_head_v
                    // high with the correct len, and ret_own reads the
                    // advanced rp.  Under a bubble (every sim slave's
                    // standard arm) chain-load and idle-reload produce
                    // identical state from the next cycle on - datum-
                    // gated; the +fastddr arm exercises the chain.
                    if (oq_wp != oq_rp1) begin
                        oq_left   <= oq_next_d;
                        oq_head_v <= 1'b1;
                    end
                    else oq_head_v <= 1'b0;      // queue drained: reload path
                end
                else oq_left <= oq_left - 8'd1;
            end

            // ------------------------------------------------------------
            // DDRAM command face: clear accepted commands (a write accept
            // may be overlaid by a new word in the OWN_BAT branch below)
            // ------------------------------------------------------------
            if (DDRAM_RD && !DDRAM_BUSY) DDRAM_RD <= 1'b0;
            if (DDRAM_WE && !DDRAM_BUSY) DDRAM_WE <= 1'b0;
`ifndef SYNTHESIS
            if (DDRAM_RD && DDRAM_WE)
                $fatal(2, "[ddr3_harness] RD/WE both asserted t=%0t", $time);
`endif

            // ------------------------------------------------------------
            // ownership + command issue
            // ------------------------------------------------------------
            case (own)
            OWN_NONE: begin
                if (vid_pend) begin
                    own      <= OWN_VID;
                    vid_pend <= 1'b0;
                    vid_seg  <= 2'd1;
                end
                else if (i_rs_req)  own <= OWN_RS;
                else if (bat_busy)  own <= OWN_BAT;
                else if (i_nd_req || i_nd_we) own <= OWN_ND;
                else if (i_ym_req)  own <= OWN_YMZ;
                else if (i_nv_req)  own <= OWN_NV;
                else if (i_ss_req || i_ss_we) own <= OWN_SS;
            end

            OWN_VID: begin
                // issue burst 1 then (if the window wraps) burst 2; release
                // when both are queued - returns route by tag
                if (!DDRAM_RD || !DDRAM_BUSY) begin
                    if (vid_seg == 2'd1 && !DDRAM_RD) begin
                        DDRAM_RD       <= 1'b1;
                        DDRAM_ADDR     <= VRAM_BASE_W
                                          + {6'd0, vid_y, vid_w0};
                        DDRAM_BURSTCNT <= vid_len1;
                        oq_wp <= oq_wp + 5'd1;
                        vid_seg <= (vid_len2 != 8'd0) ? 2'd2 : 2'd3;
                    end
                    else if (vid_seg == 2'd2 && !DDRAM_RD) begin
                        DDRAM_RD       <= 1'b1;
                        DDRAM_ADDR     <= VRAM_BASE_W + {6'd0, vid_y, 11'd0};
                        DDRAM_BURSTCNT <= vid_len2;
                        oq_wp <= oq_wp + 5'd1;
                        vid_seg <= 2'd3;
                    end
                    else if (vid_seg == 2'd3 && !DDRAM_RD) begin
                        vid_seg <= 2'd0;
                        own     <= OWN_NONE;
                    end
                end
            end

            OWN_RS: begin
                // R10 strip stream: one short burst per ack, back-to-back
                // while the client holds its req level.  A pending video
                // line train preempts BETWEEN bursts (the client's
                // addr/len hold; OWN_NONE re-arms rs ahead of the batch).
                // The ack is registered and the issue waits for it to
                // clear, so the client has a full cycle to advance
                // addr/len before they are sampled again.
                if (vid_pend && !DDRAM_RD)
                    own <= OWN_NONE;
                else if (i_rs_req && !o_rs_ack && !DDRAM_RD && oq_room_q) begin
                    DDRAM_RD       <= 1'b1;
                    DDRAM_ADDR     <= i_rs_addr;
                    DDRAM_BURSTCNT <= i_rs_len;
                    oq_wp <= oq_wp + 5'd1;
                    o_rs_ack <= 1'b1;
                end
                else if (!i_rs_req && !DDRAM_RD)
                    own <= OWN_NONE;
            end

            OWN_BAT: begin
                // read command intake (one splitter register; the batch's
                // cmd stream keeps it fed so bursts issue back-to-back)
                if (i_prd_req && o_prd_rdy) begin
                    // H8n: a len-0 intake is consumed but never issued -
                    // BURSTCNT=0 is a silent no-op on the sim slave and a
                    // WEDGE on real f2sdram.  Sim-proven dead code (the
                    // ZERO-LEN probe below never fires); pure insurance.
                    xp_v    <= (i_prd_len != 11'd0);
                    xp_voff <= i_prd_addr;
                    xp_left <= i_prd_len;
                end
                if (xp_v && !DDRAM_RD && !DDRAM_WE && !bw_v && oq_room_q) begin
                    DDRAM_RD       <= 1'b1;
                    DDRAM_ADDR     <= VRAM_BASE_W + {6'd0, xp_voff};
                    DDRAM_BURSTCNT <= bat_burst;
                    oq_wp   <= oq_wp + 5'd1;
                    xp_voff <= xp_voff + {15'd0, bat_burst};
                    xp_left <= xp_left - {3'd0, bat_burst};
                    if (xp_left <= {3'd0, bat_burst}) xp_v <= 1'b0;
                end
                // r7 skid drain: the freed face takes the parked word (a
                // held WE word leaves exactly when !BUSY; this reload wins
                // over the face clear above, so WE never gaps under it)
                if (bw_v && (!DDRAM_WE || !DDRAM_BUSY)) begin
                    DDRAM_WE       <= 1'b1;
                    DDRAM_ADDR     <= bw_addr;
                    DDRAM_BURSTCNT <= 8'd1;
                    DDRAM_DIN      <= bw_data;
                    DDRAM_BE       <= bw_be;
                    bw_v           <= 1'b0;
                end
                // posted write words (BURSTCNT=1): the accept steers to the
                // face when it can take a word this edge, else parks in the
                // skid.  rdy carries !bw_v, so a drain and an accept never
                // share an edge and client order is preserved.
                if (i_pwr_req && o_pwr_rdy) begin
                    if (!DDRAM_WE || !DDRAM_BUSY) begin
                        DDRAM_WE       <= 1'b1;
                        DDRAM_ADDR     <= VRAM_BASE_W + {6'd0, i_pwr_addr};
                        DDRAM_BURSTCNT <= 8'd1;
                        DDRAM_DIN      <= i_pwr_data;
                        DDRAM_BE       <= {{2{i_pwr_be[3]}}, {2{i_pwr_be[2]}},
                                           {2{i_pwr_be[1]}}, {2{i_pwr_be[0]}}};
                    end
                    else begin
                        bw_v    <= 1'b1;
                        bw_addr <= VRAM_BASE_W + {6'd0, i_pwr_addr};
                        bw_data <= i_pwr_data;
                        bw_be   <= {{2{i_pwr_be[3]}}, {2{i_pwr_be[2]}},
                                    {2{i_pwr_be[1]}}, {2{i_pwr_be[0]}}};
                    end
                end
                // release between trains (never mid-train)
                if (!bat_busy && !DDRAM_RD && !DDRAM_WE)
                    own <= OWN_NONE;
            end

            OWN_ND: begin
                if (i_nd_req && o_nd_rdy) begin
                    xp_v    <= (i_nd_len != 8'd0);      // H8n len-0 guard
                    xp_addr <= i_nd_addr;
                    xp_left <= i_nd_len;
                end
                // a write train is thousands of words long, so ownership
                // yields to a pending video line between words (never mid
                // read train: xp_v holds the port exactly as before).
                // Never on an intake cycle: xp_v is latched above this
                // edge, the client has already consumed o_nd_rdy, and a
                // yield here would orphan the request (board freeze at a
                // deterministic boot page, 2026-09-06).
                if (vid_pend && !DDRAM_RD && !DDRAM_WE && !xp_v && !i_nd_req)
                    own <= OWN_NONE;
                else if (xp_v && !DDRAM_RD && !DDRAM_WE && oq_room_q) begin
                    DDRAM_RD       <= 1'b1;
                    DDRAM_ADDR     <= xp_addr;
                    DDRAM_BURSTCNT <= xp_burst;
                    oq_wp <= oq_wp + 5'd1;
                    xp_addr <= xp_addr + {21'd0, xp_burst};
                    xp_left <= xp_left - {3'd0, xp_burst};
                    if (xp_left <= BL_MAX) xp_v <= 1'b0;
                end
                // posted write word (BURSTCNT=1, whole-word BE).  The load
                // wins over the face clear above, so WE never gaps under it.
                else if (i_nd_we && !o_nd_wack && !DDRAM_RD && !xp_v
                         && (!DDRAM_WE || !DDRAM_BUSY)) begin
                    DDRAM_WE       <= 1'b1;
                    DDRAM_ADDR     <= i_nd_addr;
                    DDRAM_BURSTCNT <= 8'd1;
                    DDRAM_DIN      <= i_nd_wdata;
                    DDRAM_BE       <= 8'hFF;
                    o_nd_wack      <= 1'b1;
                end
                if (!xp_v && !i_nd_req && !i_nd_we && !DDRAM_RD && !DDRAM_WE)
                    own <= OWN_NONE;
            end

            OWN_YMZ: begin
                if (i_ym_req && o_ym_rdy) begin
                    xp_v    <= (i_ym_len != 8'd0);      // H8n len-0 guard
                    xp_addr <= i_ym_addr;
                    xp_left <= i_ym_len;
                end
                if (xp_v && !DDRAM_RD && oq_room_q) begin
                    DDRAM_RD       <= 1'b1;
                    DDRAM_ADDR     <= xp_addr;
                    DDRAM_BURSTCNT <= xp_burst;
                    oq_wp <= oq_wp + 5'd1;
                    xp_addr <= xp_addr + {21'd0, xp_burst};
                    xp_left <= xp_left - {3'd0, xp_burst};
                    if (xp_left <= BL_MAX) xp_v <= 1'b0;
                end
                if (!xp_v && !i_ym_req && !DDRAM_RD)
                    own <= OWN_NONE;
            end

            OWN_NV: begin
                // save-reader burst stream, OWN_RS shape verbatim: yield
                // to a pending video line train between bursts (the
                // client's addr/len hold), one registered ack per burst.
                if (vid_pend && !DDRAM_RD)
                    own <= OWN_NONE;
                else if (i_nv_req && !o_nv_ack && !DDRAM_RD && oq_room_q) begin
                    DDRAM_RD       <= 1'b1;
                    DDRAM_ADDR     <= i_nv_addr;
                    DDRAM_BURSTCNT <= i_nv_len;
                    oq_wp <= oq_wp + 5'd1;
                    o_nv_ack <= 1'b1;
                end
                else if (!i_nv_req && !DDRAM_RD)
                    own <= OWN_NONE;
            end

            OWN_SS: begin
                // save-state copy leg, the OWN_ND shape verbatim: one
                // macro read command through the shared splitter, or one
                // posted write word per registered ack.  Lowest priority:
                // ownership yields to a pending video line train between
                // bursts and words, never inside a read train.
                if (i_ss_req && o_ss_rdy) begin
                    xp_v    <= (i_ss_len != 11'd0);      // H8n len-0 guard
                    xp_addr <= i_ss_addr;
                    xp_left <= i_ss_len;
                end
                if (vid_pend && !DDRAM_RD && !DDRAM_WE && !xp_v && !i_ss_req)
                    own <= OWN_NONE;
                else if (xp_v && !DDRAM_RD && !DDRAM_WE && oq_room_q) begin
                    DDRAM_RD       <= 1'b1;
                    DDRAM_ADDR     <= xp_addr;
                    DDRAM_BURSTCNT <= xp_burst;
                    oq_wp <= oq_wp + 5'd1;
                    xp_addr <= xp_addr + {21'd0, xp_burst};
                    xp_left <= xp_left - {3'd0, xp_burst};
                    if (xp_left <= BL_MAX) xp_v <= 1'b0;
                end
                else if (i_ss_we && !o_ss_wack && !DDRAM_RD && !xp_v
                         && (!DDRAM_WE || !DDRAM_BUSY)) begin
                    DDRAM_WE       <= 1'b1;
                    DDRAM_ADDR     <= i_ss_addr;
                    DDRAM_BURSTCNT <= 8'd1;
                    DDRAM_DIN      <= i_ss_wdata;
                    DDRAM_BE       <= 8'hFF;
                    o_ss_wack      <= 1'b1;
                end
                if (!xp_v && !i_ss_req && !i_ss_we && !DDRAM_RD && !DDRAM_WE)
                    own <= OWN_NONE;
            end

            default: own <= OWN_NONE;
            endcase
        end
    end

`ifndef SYNTHESIS
    // r7 skid invariants: a parked word implies a held WE face (fills only
    // under WE&&BUSY, drains the moment the face frees), and ownership can
    // never leave the batch with a word parked
    reg [4:0] oq_wp_d;
    reg       oq_we_d;
    always @(posedge i_CLK) begin
        if (i_RST_n && bw_v && !DDRAM_WE)
            $fatal(2, "[ddr3_harness] r7 skid parked with a free face t=%0t", $time);
        if (i_RST_n && bw_v && own != OWN_BAT)
            $fatal(2, "[ddr3_harness] r7 skid parked without OWN_BAT t=%0t", $time);
        // the enumerated write enable must track the pointer the case moves
        if (i_RST_n && ((oq_wp != oq_wp_d) !== oq_we_d))
            $fatal(2, "[ddr3_harness] oq we / wp mismatch t=%0t", $time);
        oq_wp_d <= oq_wp; oq_we_d <= oq_we;
        // no MLAB read-during-write of one slot: the head slot is never the
        // push target while the head is live
        if (i_RST_n && oq_we && oq_head_v && (oq_wp == oq_rp))
            $fatal(2, "[ddr3_harness] oq push into the live head t=%0t", $time);
        if (i_RST_n && (oq_rp1 != (oq_rp + 5'd1)))
            $fatal(2, "[ddr3_harness] oq_rp1 desync t=%0t", $time);
        // the shared splitter never survives its owner's release
        if (i_RST_n && xp_v && own != OWN_BAT && own != OWN_ND && own != OWN_YMZ
                 && own != OWN_SS)
            $fatal(2, "[ddr3_harness] splitter live outside its owner t=%0t", $time);
    end
`endif


`ifndef SYNTHESIS
    // H8n zero-length probe: a BURSTCNT=0 command is a silent no-op on the
    // permissive sim slave (a tail burst returns no words, so even the
    // stray-word fatal stays quiet) but WEDGES the real f2sdram bridge -
    // the board-#14 signature (BUSY stuck, zero accepts, WE held).  Fatal
    // on every path that could mint one.
    always @(posedge i_CLK) if (i_RST_n) begin
        if (i_prd_req && o_prd_rdy && i_prd_len == 11'd0)
            $fatal(2, "[ddr3_harness] ZERO-LEN batch read intake t=%0t", $time);
        if (i_nd_req && o_nd_rdy && i_nd_len == 8'd0)
            $fatal(2, "[ddr3_harness] ZERO-LEN nand read intake t=%0t", $time);
        if (i_ym_req && o_ym_rdy && i_ym_len == 8'd0)
            $fatal(2, "[ddr3_harness] ZERO-LEN ymz read intake t=%0t", $time);
        if (i_lf_req && vid_len1 == 8'd0)
            $fatal(2, "[ddr3_harness] ZERO-LEN video burst1 t=%0t", $time);
        if (i_rs_req && i_rs_len == 8'd0)
            $fatal(2, "[ddr3_harness] ZERO-LEN rotscan read intake t=%0t", $time);
        if (i_nv_req && i_nv_len == 8'd0)
            $fatal(2, "[ddr3_harness] ZERO-LEN nvram read intake t=%0t", $time);
        if (i_ss_req && o_ss_rdy && i_ss_len == 11'd0)
            $fatal(2, "[ddr3_harness] ZERO-LEN sscopy read intake t=%0t", $time);
        if ((DDRAM_RD || DDRAM_WE) && DDRAM_BURSTCNT == 8'd0)
            $fatal(2, "[ddr3_harness] ZERO-LEN command on the face t=%0t", $time);
    end
`endif

endmodule
`default_nettype none
