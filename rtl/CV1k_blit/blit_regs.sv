`default_nettype none
//============================================================================
// blit_regs.sv - CV1000-B blitter CS6 register file           [H0 / I-1.1]
//
// The CPU-visible register slave of the blitter (blitter_detail.md §3), living
// at CS6 base 0x18000000 (P2 mirror 0xB8000000), decoded by the U13 CPLD whose
// o_BLITTER_n simply mirrors CS6.  Area 6 is a 32-bit ordinary-memory space
// (boot BCR2 = 0x39F0 -> A6SZ = 11 = longword), so every register access is a
// single 32-bit bus cycle - no lane splitting.
//
// H0 scope: this is ONLY the register file that unsticks the CPU.  There is no
// op fetch, no draw engine, no timing governor yet, so `busy` is held 0 (the
// blitter always reads "ready"); an EXEC write latches the LIST_ADDR/CLIP
// shadows and is logged (the per-frame EXEC count is the H0 acceptance signal).
// The fetch/draw/governor consume exec_pulse + the shadows in H2..H4.
//
// Bus discipline (CKIO domain via i_CLK + i_CKIO_PCEN, matching the CPLD - no
// derived/gated clocks): reads are combinational and drive the shared bus while
// selected+RD; a write commits once, on the CKIO_PCEN in which the byte-0 write
// strobe first falls (address + write data are both valid by then).
//
// Register map (blitter_detail.md §3; offset = A[6:2] word index):
//   0x00 R/W CONFIGURATION [31:0] readback-only-loopback scratch (reference
//                               cv1k_cpu_registers :1065-1066 write /
//                               :1104-1105 read; no reference consumer -
//                               reset 0x2005_1119, docs/register_parity_
//                               census.md item 2)
//   0x04 W  EXEC       [0]      1 -> latch shadows, kick op fetch (H2+)
//   0x08 W  LIST_ADDR  [28:0]   work-RAM address of the op list (sampled at EXEC)
//   0x10 R  STATUS     [4]      1 = ready / idle, 0 = busy   (see note below)
//   0x14 W  SCROLL_X   [15:0]   scanout window origin X (also feeds the
//                               governor_preload/ap_rowbase bitfields, gov2)
//   0x18 W  SCROLL_Y   [15:0]   scanout window origin Y
//   0x1c W  VRAM_INIT  [0]      round: register-parity census item 1.
//                               1 -> level-held request latch (reference
//                               cpu_init_ena/cpu_init_req, cv1k_blitter_top.
//                               sv :572,:819-827), self-clears when gov2's
//                               mf_init_ack fires; gov2 walks its
//                               AG_HOUSE/AG_FETCH_HOUSE rings (275 core
//                               cycles, TIMING_CENSUS.md SS6) and reports
//                               mf_init_done back into STATUS bit1
//   0x20 R  STAGING    [31:0]   gov2/blit_gov_alignment_plan SS E.4: pop-on-
//                               read mirror of every fetched op longword
//   0x24 R/W IRQ_CONTROL [1:0]  bit1 arms/holds A6 (IRQ1, gov2 SS D.4); bit0
//                               is the LIVE video-side ack level, fed
//                               straight to blit_video (blit_top.sv i_irq_ack)
//   0x28 R/W PORT_CONTROL [3:0] storage + readback echo only (reference
//                               cv1k_cpu_registers :1077-1078 write /
//                               :1123-1124 read - dead in the reference
//                               too, grep-verified no consumer;
//                               docs/register_parity_census.md item 2 -
//                               no wiring target exists)
//   0x30 R/W CONTRAST   [4:0]   scanout DAC contrast multiplier (color
//                               campaign Phase 1; reset 31; reference
//                               cv1k_cpu_registers :1030,:1055,:1079-1080,
//                               :1125-1126 - consumed by the DAC law in
//                               ikacore_CV1k.sv, not inside the blitter)
//   0x34 R/W BRIGHTNESS [3:0]   scanout DAC brightness add (color campaign
//                               Phase 1; reset 0; reference :1031,:1056,
//                               :1081-1082,:1127-1128)
//   0x38 W  HSYNC_POS  [5:0]    A6/scanline-calendar hsync position (gov2)
//   0x3c W  VSYNC_POS  [3:0]    physical VSYNC pin position (P4,
//                               docs/video_timing_comparison.md; reset 3)
//   0x40 W  CLIP_X     [15:0]   clip window origin X (latched-at-EXEC shadow
//                               for blit_draw; LIVE copy also exported for
//                               gov2's clip-walk timing, SS A.4)
//   0x44 W  CLIP_Y     [15:0]   clip window origin Y (same split as CLIP_X)
//   0x48 W  RENDERER_REQ [0]    gov2 wd_request_mode input (reset 1)
//   0x4c W   DDR_LANE_CONTROL [3:0] storage of the COMPLEMENTED write data
//                               only, NO READBACK (reference
//                               cv1k_cpu_registers :1094-1095,
//                               `o_DDR_LANE_CONTROL_N <= ~i_WRITE_DATA[3:0]`
//                               - a real write-side register, but grep-
//                               verified ABSENT from the read mux
//                               (:1101-1141: REG_DDR_LANE_CONTROL has no
//                               case arm there), so a CPU read of 0x4c
//                               falls to the shared default and returns 0,
//                               same as any unmapped address. NOTE: this
//                               contradicts docs/register_parity_census.md
//                               row 0x4c ("readback mirror of the
//                               complemented value") - the census
//                               description was wrong; the actual reference
//                               RTL, re-verified here, is write-only.
//                               Reference consumer is the EP1C12's own
//                               per-lane DQ pad output-enable PHY
//                               (cv1k_ddr_write_phy, raw physical pad
//                               control) - MiSTer's DDR3/SDRAM controller
//                               has no per-lane pad-enable concept to wire
//                               this to, so storage is kept (mirrors the
//                               reference's own dead storage cell) with no
//                               consumer; docs/register_parity_census.md
//                               item 3
//   0x50 R  DSW        [3:0]    DIP switch S2
//   (all other offsets incl. unmapped/write-only AND 0x04 EXEC/0x4c
//    DDR_LANE_CONTROL above: writes accepted+ignored (where unmapped),
//    reads 0x0000_0000 - reference read-mux default law, o_READ_DATA
//    init :1102 + `default: ;` :1141; docs/register_parity_census.md
//    item 4/5. EXCEPTION: 0x58/0x5C/0x60 H8A debug window stays
//    0xFFFFFFFF-until-unlock, MiSTer-only instrumentation, kept)
//
// STATUS bit note (reconciles the H0 "boot-poll bit1 vs BD bit4" question):
// the ready flag is bit4 (value 0x10) per MAME/BD.  The FPGA-init poll at U4
// 0c049f88 does `tst #0x2` (bit1) - and bit1 is always 0 in the ready value
// 0x10, so it falls through exactly as it does on silicon / in MAME.  Modeling
// ready on bit4 with bit1 pinned 0 therefore satisfies both consumers.
// bit3/bit2 (round 2, gov2): staging-FIFO full / not-empty-inverse, per the
// reference (v_status_exec=rb_full, v_status_d2=!rb_ne).  bit1 (round: 0x1C
// un-stub) = !i_init_done, gov2's real mf_init_done complement (reference
// v_status_d1 = !mf_init_done, :262) - resets 1 (device powers up NOT
// initialized) and drops once the CPU's 0x1C write walks the init ring to
// completion; the KEPT-coincidentally-correct hardwired-0 simplification
// (docs/blit_gov2_design.md SS D.1) is RETIRED this round.  bit0 is a plain
// write-then-echo scratch bit (status_control), no timing role, per the
// reference's REG_STATUS.
//============================================================================
module blit_regs (
    input  wire [3:0]  i_DSW_S2,          // DIP switch S2 read at 0x50 (H7b: runtime
                                          // input - MiSTer OSD; was a parameter)
    input  wire        i_CLK,
    input  wire        i_CKIO_PCEN,       // pulses the i_CLK cycle CKIO rises
    input  wire        i_RST_n,

    // CS6 slave taps off the shared SH-3 bus
    input  wire        i_BLIT_n,          // blitter select = U13 o_BLITTER_n (= CS6_n)
    input  wire        i_RD_n,            // SH-3 read strobe (active low)
    input  wire [3:0]  i_WE_n,            // SH-3 byte write strobes (active low)
    input  wire        i_RD_WR,           // bus direction: 1 = read, 0 = write
    input  wire [6:2]  i_A,               // register offset (word index)
    input  wire [31:0] i_D,               // SH-3 write-data view of the bus (D_O)

    output wire [31:0] o_D,               // read data onto the shared bus
    output wire        o_D_OE,            // drive enable (asserted on a CS6 read)

    // busy from the blitter core.  Round 2 (gov2): fed the COMPLEMENT of
    // blit_gov's authentic o_READY (mf_busy_n & !fx_serve_rdy) - this is
    // exactly the quantity bit4 already computes (~busy), so bit4's read
    // logic below is untouched; only blit_top's wiring of this port changes.
    input  wire        i_busy,

    // blitter-core handoff (unused in H0 - consumed by the H2+ fetch unit)
    output reg         o_exec,            // 1-cycle pulse when EXEC is written with bit0
    output reg  [28:0] o_list_addr,       // shadow LIST_ADDR latched at EXEC
    output reg  [15:0] o_clip_x,          // shadow CLIP_X   latched at EXEC (blit_draw)
    output reg  [15:0] o_clip_y,          // shadow CLIP_Y   latched at EXEC (blit_draw)
    output wire [15:0] o_clip_x_live,     // LIVE CLIP_X (gov2 clip-walk timing tap,
    output wire [15:0] o_clip_y_live,     //   design doc SS A.4 - the reference reads
                                          //   the register directly, not an EXEC shadow)
    output reg  [15:0] o_scroll_x,        // live SCROLL_X
    output reg  [15:0] o_scroll_y,        // live SCROLL_Y

    // round 2 (gov2) additions -----------------------------------------
    output reg   [1:0] o_irq_control,     // reg 0x24, LEVEL (reset 2'b11) -
                                          //   bit1 arms/holds A6 per gov2 SS D.4
    output reg   [4:0] o_contrast,        // reg 0x30, reset 5'd31 (color
                                          //   campaign Phase 1)
    output reg   [3:0] o_brightness,      // reg 0x34, reset 4'd0 (ditto)
    output reg   [5:0] o_hsync_pos,       // reg 0x38, reset 6'd16
    output reg   [3:0] o_vsync_pos,       // reg 0x3c, reset 4'd3 (P4)
    output reg         o_renderer_request,// reg 0x48, reset 1
    input  wire        i_stg_ne,          // staging FIFO (reg 0x20) not-empty
    input  wire        i_stg_full,        // staging FIFO almost-full (STATUS bit3)
    input  wire [31:0] i_stg_data,        // staging FIFO FWFT head word
    output wire        o_stg_pop,         // pulse: CPU read of 0x20 - advance the
                                          //   staging FIFO's read pointer

    // round: 0x1C VRAM-INIT un-stub (register-parity census item 1) -------
    input  wire        i_init_ack,        // gov2 o_INIT_ACK, CDC'd into CKIO
                                          //   by blit_top - self-clears
                                          //   o_init_req below
    input  wire        i_init_done,       // gov2 o_INIT_DONE, CDC'd into CKIO
                                          //   by blit_top - STATUS bit1
    output wire        o_init_req,        // 0x1C request latch -> blit_top's
                                          //   CDC -> gov2 i_INIT_REQ

    //------------------------------------------------------------------
    // save-state snapshot port (CV1k_stateagent's peripheral leg,
    // docs/stateagent_peripheral_state.md).  Eight image words carry the
    // whole CPU-written register file - including the write-only registers
    // the CPU itself cannot read back - plus the EXEC shadows.  Reads are
    // combinational; writes are strobed only while the SH-3 is parked and
    // the blitter idle, and are the LAST assignment of the block below.
    //------------------------------------------------------------------
    input  wire [2:0]  i_ss_addr,
    output wire [31:0] o_ss_rdata,
    input  wire        i_ss_we,
    input  wire [31:0] i_ss_wdata,

    // H8A list-integrity taps from blit_fetch (read-only debug window;
    // reads stay 0xFFFFFFFF until the magic unlock write - game-visible
    // behavior is bit-identical without it)
    input  wire [31:0] i_dbg_hcap,
    input  wire [15:0] i_dbg_ccap,
    input  wire [31:0] i_dbg_hwlk,
    input  wire [15:0] i_dbg_cwlk
);

    // register offsets (A[6:2] word index)
    localparam [4:0] OFS_CONFIG  = 5'h00;  // 0x00 (register-parity census item 2)
    localparam [4:0] OFS_EXEC   = 5'h01;  // 0x04
    localparam [4:0] OFS_LIST   = 5'h02;  // 0x08
    localparam [4:0] OFS_STATUS = 5'h04;  // 0x10
    localparam [4:0] OFS_SCRX   = 5'h05;  // 0x14
    localparam [4:0] OFS_SCRY   = 5'h06;  // 0x18
    localparam [4:0] OFS_INIT   = 5'h07;  // 0x1c (round: VRAM-INIT un-stub)
    localparam [4:0] OFS_STAGE  = 5'h08;  // 0x20 (gov2: staging readback)
    localparam [4:0] OFS_IRQACK = 5'h09;  // 0x24
    localparam [4:0] OFS_PORTCTL = 5'h0a; // 0x28 (register-parity census item 2)
    localparam [4:0] OFS_CONTRAST = 5'h0c;   // 0x30 (color campaign Phase 1)
    localparam [4:0] OFS_BRIGHTNESS = 5'h0d; // 0x34 (color campaign Phase 1)
    localparam [4:0] OFS_HSYNCP = 5'h0e;  // 0x38 (gov2)
    localparam [4:0] OFS_VSYNCP = 5'h0f;  // 0x3c (P4)
    localparam [4:0] OFS_CLIPX  = 5'h10;  // 0x40
    localparam [4:0] OFS_CLIPY  = 5'h11;  // 0x44
    localparam [4:0] OFS_RENREQ = 5'h12;  // 0x48 (gov2)
    localparam [4:0] OFS_DDRLANE = 5'h13; // 0x4c (register-parity census item 3, write-only)
    localparam [4:0] OFS_DSW    = 5'h14;  // 0x50
    // H8A debug window (0x58/0x5C/0x60): 0x58 doubles as the unlock port -
    // writing 0xC0DEC0DE there (a value no game emits; the region is
    // write-ignored on silicon) opens the three reads until reset
    localparam [4:0] OFS_DBGH   = 5'h16;  // 0x58 unlock W / hash_cap R
    localparam [4:0] OFS_DBGC   = 5'h17;  // 0x5C {cnt_wlk, cnt_cap} R
    localparam [4:0] OFS_DBGW   = 5'h18;  // 0x60 hash_wlk R

    // H2+: busy tracks the blitter core (fetch unit for now, governor at H4).
    wire busy = i_busy;

    //------------------------------------------------------------------
    // live register storage
    //------------------------------------------------------------------
    reg [28:0] list_addr;                 // 0x08 (live; shadow copied at EXEC)
    reg [15:0] clip_x, clip_y;            // 0x40 / 0x44 (live; shadow at EXEC)
    reg        dbg_unlock;                // H8A debug window open (sticky)
    reg        status_control;            // 0x10 bit0 write-then-echo scratch
    reg [31:0] configuration;             // 0x00 readback-only-loopback scratch
                                           //   (reference :1065-1066/:1104-1105)
    reg  [3:0] port_control;              // 0x28 storage + readback echo
                                           //   (reference :1077-1078/:1123-1124)
    reg  [3:0] ddr_lane_control_n;        // 0x4c stores ~write_data, WRITE-ONLY
                                           //   in the reference (no read case,
                                           //   :1094-1095; see header comment)
    reg        init_req;                  // 0x1c VRAM-INIT request latch
                                           //   (level-held, self-clears on
                                           //   i_init_ack - reference
                                           //   cpu_init_ena/cpu_init_req law,
                                           //   :572,:819-827)

    assign o_clip_x_live = clip_x;        // gov2 SS A.4: read the register
    assign o_clip_y_live = clip_y;        //   directly, no EXEC-shadow lag

    //------------------------------------------------------------------
    // write-commit detector: one commit per access, on the CKIO_PCEN where the
    // byte-0 write strobe first falls with the blitter selected and the bus in
    // write direction. (Area 6 is 32-bit, so a longword write is one cycle and
    // WE0 is always among the asserted lanes.)
    //------------------------------------------------------------------
    reg  we0_d;                           // WE_n[0] sampled on the previous CKIO_PCEN
    wire wr_commit = i_CKIO_PCEN & ~i_BLIT_n & ~i_RD_WR & we0_d & ~i_WE_n[0];

`ifndef SYNTHESIS
    integer exec_count = 0;               // sim-only: H0 acceptance signal

    // H4 anchor-test backdoor (tb_cv1k +blitanchor): the TB sets bd_exec_req
    // together with bd_list/bd_clip_* hierarchically; consumed below as a
    // real EXEC pulse with the given shadows - exercises the fetch/governor/
    // draw path without a CPU bus write.  Sim-only, cleared when taken.
    reg        bd_exec_req = 1'b0;
    reg [28:0] bd_list     = 29'd0;
    reg [15:0] bd_clip_x   = 16'd0;
    reg [15:0] bd_clip_y   = 16'd0;
`endif

    always_ff @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) begin
            we0_d      <= 1'b1;
            list_addr  <= 29'd0;
            clip_x     <= 16'd0;
            clip_y     <= 16'd0;
            o_scroll_x <= 16'd0;
            o_scroll_y <= 16'd0;
            o_list_addr<= 29'd0;
            o_clip_x   <= 16'd0;
            o_clip_y   <= 16'd0;
            o_exec     <= 1'b0;
            dbg_unlock <= 1'b0;
            status_control     <= 1'b0;
            o_irq_control      <= 2'b11;   // reset: A6 masked (gov2 SS D.4)
            o_contrast         <= 5'd31;   // reg 0x30 reset (color campaign Phase 1)
            o_brightness       <= 4'd0;    // reg 0x34 reset (ditto)
            o_hsync_pos        <= 6'd16;
            o_vsync_pos        <= 4'd3;    // P4 reset default (matches
                                           //   blit_video's old VS_START_LINE
                                           //   default: 240+3 = 243)
            o_renderer_request <= 1'b1;
            configuration      <= 32'h2005_1119;  // 0x00 reset (reference :1040 CONFIGURATION_RESET, applied :1048)
            port_control       <= 4'd0;           // 0x28 reset (reference :1054)
            ddr_lane_control_n <= 4'd0;           // 0x4c reset (reference :1062)
            init_req           <= 1'b0;           // 0x1c reset (reference cpu_init_req :822)
        end
        else begin
            o_exec    <= 1'b0;            // default: one-cycle pulses

            if (i_CKIO_PCEN)
                we0_d <= i_WE_n[0];

            if (wr_commit) begin
                case (i_A)
                    OFS_CONFIG: configuration <= i_D;           // 0x00 plain store (ref :1065-1066)
                    OFS_LIST : list_addr  <= i_D[28:0];
                    OFS_STATUS: status_control <= i_D[0];       // 0x10 bit0 echo
                    OFS_SCRX : o_scroll_x <= i_D[15:0];
                    OFS_SCRY : o_scroll_y <= i_D[15:0];
                    OFS_PORTCTL: port_control <= i_D[3:0];      // 0x28 plain store (ref :1077-1078)
                    OFS_CLIPX: clip_x     <= i_D[15:0];
                    OFS_CLIPY: clip_y     <= i_D[15:0];
                    OFS_CONTRAST: o_contrast <= i_D[4:0];
                    OFS_BRIGHTNESS: o_brightness <= i_D[3:0];
                    OFS_HSYNCP: o_hsync_pos <= i_D[5:0];
                    OFS_VSYNCP: o_vsync_pos <= i_D[3:0];
                    OFS_RENREQ: o_renderer_request <= i_D[0];
                    OFS_DDRLANE: ddr_lane_control_n <= ~i_D[3:0]; // 0x4c complemented store (ref :1094-1095)
                    OFS_IRQACK: o_irq_control <= i_D[1:0]; // gov2 SS D.4: bit1 arm/hold
                                                            //   level, bit0 ack level
                    OFS_DBGH : if (i_D == 32'hC0DE_C0DE) dbg_unlock <= 1'b1;
                    OFS_EXEC : if (i_D[0]) begin        // shadow-latch + kick
                        o_exec      <= 1'b1;
                        o_list_addr <= list_addr;
                        o_clip_x    <= clip_x;
                        o_clip_y    <= clip_y;
`ifndef SYNTHESIS
                        exec_count <= exec_count + 1;
                        $display("[blit] EXEC #%0d  list=%08x  clip=(%0d,%0d)  scroll=(%0d,%0d)",
                                 exec_count + 1, {3'b000, list_addr},
                                 clip_x, clip_y, o_scroll_x, o_scroll_y);
`endif
                    end
                    default  : ;          // accepted + ignored (0x2c/0x54/...)
                endcase
            end

            // 0x1c VRAM-INIT request latch: NOT part of the case above (it
            // needs a non-write trigger too - the ack-clear) - a fresh write
            // to 0x1c takes priority over a same-cycle ack, mirroring the
            // reference's cpu_init_ena = (mf_init_ack & !cpu_wr) |
            // (cpu_wr & (a==5'h07)) exactly for the case that matters (a
            // stale ack must never clobber a fresh re-arm write).  Simplified
            // vs the reference in one respect, named: the reference also
            // blocks the ack-clear during ANY unrelated register write
            // (cpu_wr held for the whole bus cycle); blit_regs' single-cycle
            // wr_commit model has no natural equivalent of that multi-cycle
            // level, so only a same-cycle 0x1c write is given priority here -
            // a documented, priced simplification (USER SIMPLICITY MANDATE),
            // not believed reachable by any standing gate (no stimulus
            // fires an unrelated CS6 write inside gov2's ~4-core-cycle
            // mf_init_ack window).
            if (wr_commit && i_A == OFS_INIT) init_req <= i_D[0];
            else if (i_init_ack)              init_req <= 1'b0;

            // save-state restore: wins over every decode above (the CPU
            // is parked, so no wr_commit can be in flight anyway)
            if (i_ss_we) begin
                case (i_ss_addr)
                    3'd0: configuration <= i_ss_wdata;
                    3'd1: list_addr     <= i_ss_wdata[28:0];
                    3'd2: begin clip_x     <= i_ss_wdata[15:0];
                                clip_y     <= i_ss_wdata[31:16]; end
                    3'd3: begin o_scroll_x <= i_ss_wdata[15:0];
                                o_scroll_y <= i_ss_wdata[31:16]; end
                    3'd4: o_list_addr   <= i_ss_wdata[28:0];
                    3'd5: begin o_clip_x   <= i_ss_wdata[15:0];
                                o_clip_y   <= i_ss_wdata[31:16]; end
                    3'd6: begin
                        port_control       <= i_ss_wdata[3:0];
                        ddr_lane_control_n <= i_ss_wdata[7:4];
                        init_req           <= i_ss_wdata[8];
                        status_control     <= i_ss_wdata[9];
                        o_irq_control      <= i_ss_wdata[11:10];
                        o_contrast         <= i_ss_wdata[16:12];
                        o_brightness       <= i_ss_wdata[20:17];
                        o_hsync_pos        <= i_ss_wdata[26:21];
                        o_vsync_pos        <= i_ss_wdata[30:27];
                        o_renderer_request <= i_ss_wdata[31];
                    end
                    default: ;
                endcase
            end

`ifndef SYNTHESIS
            if (bd_exec_req) begin        // TB anchor injection (see above)
                bd_exec_req <= 1'b0;
                o_exec      <= 1'b1;
                o_list_addr <= bd_list;
                o_clip_x    <= bd_clip_x;
                o_clip_y    <= bd_clip_y;
                exec_count  <= exec_count + 1;
                $display("[blit] EXEC #%0d (backdoor)  list=%08x  clip=(%0d,%0d)",
                         exec_count + 1, {3'b000, bd_list}, bd_clip_x, bd_clip_y);
            end
`endif
        end
    end

    //------------------------------------------------------------------
    // save-state snapshot read (see the port block above)
    //------------------------------------------------------------------
    reg [31:0] ss_rd;
    always_comb begin
        case (i_ss_addr)
            3'd0:    ss_rd = configuration;
            3'd1:    ss_rd = {3'd0, list_addr};
            3'd2:    ss_rd = {clip_y, clip_x};
            3'd3:    ss_rd = {o_scroll_y, o_scroll_x};
            3'd4:    ss_rd = {3'd0, o_list_addr};
            3'd5:    ss_rd = {o_clip_y, o_clip_x};
            3'd6:    ss_rd = {o_renderer_request, o_vsync_pos, o_hsync_pos,
                              o_brightness, o_contrast, o_irq_control,
                              status_control, init_req, ddr_lane_control_n,
                              port_control};
            default: ss_rd = 32'd0;
        endcase
    end
    assign o_ss_rdata = ss_rd;

    //------------------------------------------------------------------
    // read path: combinational, driven onto the shared bus while selected+RD
    //------------------------------------------------------------------
    reg [31:0] rdata;
    always_comb begin
        case (i_A)
            OFS_CONFIG: rdata = configuration;                 // 0x00, verbatim (ref :1104-1105)
            // bit4=ready(~busy) bit3=stg_full bit2=!stg_ne bit1=!init_done
            // (round: 0x1C un-stub) bit0=status_control echo - reference
            // REG_STATUS layout (v_status_d1 = !mf_init_done, :262)
            OFS_STATUS: rdata = {27'b0, ~busy, i_stg_full, !i_stg_ne, !i_init_done, status_control};
            OFS_STAGE : rdata = i_stg_data;                    // 0x20, pop-on-read
            OFS_IRQACK: rdata = {30'b0, o_irq_control};        // 0x24 read-back
            OFS_PORTCTL: rdata = {28'b0, port_control};        // 0x28, echo (ref :1123-1124)
            OFS_CONTRAST: rdata = {27'b0, o_contrast};         // 0x30, zero-extended (ref :1125-1126)
            OFS_BRIGHTNESS: rdata = {28'b0, o_brightness};     // 0x34, zero-extended (ref :1127-1128)
            OFS_DSW   : rdata = {28'b0, i_DSW_S2};     // 0x50
            OFS_DBGH  : rdata = dbg_unlock ? i_dbg_hcap
                                           : 32'hFFFF_FFFF;
            OFS_DBGC  : rdata = dbg_unlock ? {i_dbg_cwlk, i_dbg_ccap}
                                           : 32'hFFFF_FFFF;
            OFS_DBGW  : rdata = dbg_unlock ? i_dbg_hwlk
                                           : 32'hFFFF_FFFF;
            // 0x4c OFS_DDRLANE deliberately has NO case here: the reference's
            // own read mux has no REG_DDR_LANE_CONTROL arm either (grep-
            // verified absent, cv1k_cpu_registers :1101-1141) - it falls to
            // the same default-zero law as every other unmapped address.
            default   : rdata = 32'h0000_0000; // reference read-mux default
                                                // law (o_READ_DATA init
                                                // :1102 / `default: ;` :1141);
                                                // covers 0x04 EXEC, 0x1C,
                                                // 0x2C, 0x4c, 0x54-... The
                                                // H8A window (0x58/5C/60)
                                                // above still returns
                                                // 0xFFFFFFFF-until-unlock -
                                                // MiSTer-only, explicit cases.
        endcase
    end

    // staging FIFO pop: one pulse per CPU read of 0x20 (combinational read
    // strobe qualified the same way o_D_OE is - a read commits every cycle
    // it's asserted on an unpipelined bus, so this is a raw level-to-pulse
    // decode rather than a wr_commit-style edge detect: qualify on
    // i_CKIO_PCEN so the pulse is exactly one CKIO cycle, matching every
    // other CKIO-domain strobe in this file)
    assign o_stg_pop = i_CKIO_PCEN & ~i_BLIT_n & ~i_RD_n & i_RD_WR & (i_A == OFS_STAGE);

    assign o_D_OE = ~i_BLIT_n & ~i_RD_n;
    assign o_D    = rdata;
    assign o_init_req = init_req;   // round: 0x1C un-stub (bug caught pre-gate:
                                     //   this port was declared but never
                                     //   driven - would have left gov2's
                                     //   i_INIT_REQ permanently 0 on the real
                                     //   board sim, hanging any boot ROM's
                                     //   0x1C poll forever; the twin proof
                                     //   bench never exercises blit_regs.sv
                                     //   at all (hierarchical dut.cpu_init_req
                                     //   tap instead), so its 22/22 PASS was
                                     //   unaffected)

endmodule
`default_nettype none
