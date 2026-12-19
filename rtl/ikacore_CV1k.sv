`default_nettype none
//============================================================================
// ikacore_CV1k.sv - Cave CV1000-B portable core top  [H7b.1]
//
// The PLATFORM-AGNOSTIC game top (the `Psychic5_emu.v` role of the two-file
// split, plan of record 2026-07-16): everything CV1000 lives below this
// boundary; everything MiSTer (framework ports, hps_io, PLL, CONF_STR, OSD)
// lives in the wrapper `ikacore_CV1k_emu.sv` (module emu), which is the only
// file that touches `srcs/`.  Simulation drives THIS module directly
// (tb_cv1k today, ikacore_CV1k_tb at H7b.3) - no sim-only ports exist.
//
// Board-level netlist: the SH7709S (HS3 core, ip_cores/HS3) wired to its two
// shared-bus memories as on the CV1000-B PCB.  Two build arms:
//
//   default (vendor datum): the real NDA device models patched for Verilator
//     - U4 program NOR flash  - Macronix MX29LV320E (area 0 / CS0, word mode)
//     - U1 work-RAM SDRAM     - Micron  MT48LC2M32B2 (area 3 / CS3, 8 MB)
//     kept alive as the frozen regression reference (decision 2026-07-16).
//   +define+MISTER_SDRAM: CV1k_sdram (controller #1, Transaction-Port
//     consumer + SDRAM-served NOR window) replaces BOTH; the 128 MB module
//     chip model (models/mister_128mb.sv) attaches OUTSIDE on o_SDRAM_*.
//
// Both device arms ride the SAME physical address/data bus (SH7709S HW manual
// Table 10.3) selected by CSn.  The data bus is a true bidirectional net with
// tristate resolution; vendor models take explicit *_in write-data inputs
// (Dq_in / Q_in) fed from the SH-3 o_D_O, per the model patch recipe.  The
// module's own DQ pins are exported SPLIT (o_SDRAM_DQ_O/OE + i_SDRAM_DQ_I) -
// the wrapper/TB owns the pad tristate, same recipe one level up.
//
// Reset policy (H7b.1, MiSTer compliance):
//   i_EMU_INITRST_n  hard reset (RESET | ~pll_locked | ioctl download start):
//                    memory subsystem re-inits, then the sequencer below
//                    releases the CPU (POR, then RESETM 8 clocks later - the
//                    exact ordering tb_cv1k used to fake with # delays).
//                    MISTER arm: CPU held until pump JEDEC init done and no
//                    ioctl download in flight.
//   i_EMU_SOFTRST_n  soft reset (OSD): CPU + blitter reboot only; pump init
//                    state and SDRAM/DDR3 contents are preserved.
//   vid_rst_n        H9 video time base (derived, not a port): the blitter's
//                    sync generator alone.  Released with the first POR and
//                    never re-asserted, so MiSTer's analog video keeps its
//                    sync through an MRA download and every soft reset.
//
// ---------------------------------------------------------------------------
// Verified address map (SH7709S HW manual Table 10.3 / MAME cv1k.cpp):
//   area 0  CS0  0x00000000-0x03FFFFFF  U4 NOR flash            boot @ 0
//   area 3  CS3  0x0C000000-0x0FFFFFFF  U1 SDRAM work RAM (8 MB)
//   reset PC = 0xA0000000 (P2 uncached) -> phys 0x00000000 -> NOR offset 0
//   area 0 bus width = 16 bit  => MD4=1, MD3=0  (Table 10.4)
//   SDRAM AMX 0111 (MT48LC2M32B2), the only mode the HS3 BSC decodes:
//     Addr[10:0] = o_A[12:2],  BA[1:0] = o_A[14:13],  DQM[3:0] = o_WE_n[3:0]
//     Cs=CS3_n, Ras=RAS3L_n, Cas=CASL_n, We=RD_WR, Clk=CKIO, Cke=CKE
//
// JAMMA / cabinet inputs (MAME cv1k.cpp port map, all ACTIVE LOW at this
// boundary = PCB pin truth; the wrapper inverts MiSTer's active-high joys):
//   PORT_C (SH-3 port C) = i_SYS_n : bit0 service coin, bit1 test (JAMMA
//     edge), bit2 coin1, bit3 coin2, bit4 start1, bit5 start2
//   PORT_D (port D) = i_P1_n : bit0 up, 1 down, 2 left, 3 right, 4-7 btn1-4
//   PORT_L (port L) = i_P2_n : same layout, player 2
//   PORT_F bit1     = i_S3_TEST_n : S3 test push button on the PCB
//   DSW (blitter regfile 0x50) = i_DSW_S2
//
// NOTE on the flash part: the physical CV1000-B U4 is a 2 MB MX29LV160D; the
// vendor arm uses its 4 MB Macronix sibling MX29LV320E (the proven-patched
// model) with the 2 MB image mirrored to 4 MB - identical to MAME's
// ROM_RELOAD - which the area-0 (ordinary-memory) controller treats
// identically.
//============================================================================
module ikacore_CV1k #(
    parameter ROM_FILE = "roms/ibara_patched/ibara_u4_4M.hex",  // vendor arm only
    // SD write hold thresholds, in i_EMU_CLK102M cycles (see CV1k_stateagent):
    // 100 ms quiet = Main is writing, 1.5 s to give up waiting for the write
    // to start, 20 s backstop on the write itself.  Parameters so a bench can
    // scale the caps; the board build always uses these.
    parameter [23:0] SS_HB_TMO   = 24'd10_240_000,
    parameter [30:0] SS_HB_START = 31'd153_600_000,
    parameter [30:0] SS_HB_END   = 31'd2_048_000_000
) (
    //------------------------------------------------------------------
    // clocks (both from ONE fractional PLL VCO on target - related clocks)
    //------------------------------------------------------------------
    input  wire         i_EMU_CLK102M,   // CPU/board/SDRAM domain (102.4 MHz = 2xCKIO)
    input  wire         i_EMU_CLK153M,   // blit/DDR3 domain (153.6 MHz; consumed at H7b.2)
    input  wire         i_EMU_CLK51M,    // H8h grid-parity tap: PLL C3, 51.2 MHz at
                                         // +270 deg, HIGH across exactly the 102.4
                                         // edges that COINCIDE with a 153.6 rising
                                         // edge (silicon POR quantizer only - the
                                         // sim TBs tie it 0 and keep the H7b.1
                                         // combinational release)
    input  wire         i_EXTAL2,        // RTC 32.768 kHz (wrapper: CLK_AUDIO / 750)
    input  wire [64:0]  i_RTC,           // hps_io RTC: BCD calendar, [64] toggles
                                         // on every host update (MSM6242B layout)

    //------------------------------------------------------------------
    // resets (see policy above)
    //------------------------------------------------------------------
    input  wire         i_EMU_INITRST_n, // hard: full chain incl. memory subsystem
    input  wire         i_EMU_SOFTRST_n, // soft: CPU/blitter reboot, contents kept

    //------------------------------------------------------------------
    // JAMMA / cabinet inputs (active low) + DIP
    //------------------------------------------------------------------
    input  wire [5:0]   i_SYS_n,         // {start2,start1,coin2,coin1,test,service}
    input  wire [7:0]   i_P1_n,          // {b4,b3,b2,b1,right,left,down,up}
    input  wire [7:0]   i_P2_n,
    input  wire         i_S3_TEST_n,     // PCB S3 push button (PORT_F bit1)
    input  wire [3:0]   i_DSW_S2,        // DIP S2 (blitter regfile 0x50)

    //------------------------------------------------------------------
    // video taps (raw blit_video stream - the sim-accept datum) + the
    // H7b.6 MiSTer face (5->8 expanded RGB, porch-split syncs, 6.4 MHz
    // CE; everything in the 153.6 MHz blit domain = CLK_VIDEO)
    //------------------------------------------------------------------
    output wire [15:0]  o_PX,            // ARGB1555 pixel stream
    output wire         o_PX_DE,
    output wire         o_VSYNC,         // 1-cycle IRQ2-source pulse (not VGA_VS)
    output wire         o_HLINE,
    output wire         o_CE_PIXEL,      // dot CE, one blit-clk cycle per dot
    output wire [7:0]   o_VGA_R,
    output wire [7:0]   o_VGA_G,
    output wire [7:0]   o_VGA_B,
    output wire         o_VGA_HS,
    output wire         o_VGA_VS,
    output wire         o_VGA_DE,        // = o_PX_DE (exact ~(hb|vb) at CE)
    output wire         o_VGA_HB,        // blanking levels on the dot grid
    output wire         o_VGA_VB,        // (emu-side video_mixer chain)

    // R8/R10 rotated raster (CV1k_rotscan): the second video face, c102
    // + its own 6.4 MHz dot CE, frame-locked to the o_VGA_* face (R10:
    // read direct from VRAM, zero added frames).  o_VGA2_EN high =
    // sys_top feeds this to the HDMI scaler's capture input; the
    // o_VGA_* face above keeps the original blitter timing on
    // analog/direct video unconditionally.
    output wire         o_VGA2_EN,
    output wire         o_VGA2_CE,
    output wire [7:0]   o_VGA2_R,
    output wire [7:0]   o_VGA2_G,
    output wire [7:0]   o_VGA2_B,
    output wire         o_VGA2_HS,
    output wire         o_VGA2_VS,
    output wire         o_VGA2_DE,

    //------------------------------------------------------------------
    // sound (YMZ770 - later phase; tied silent)
    //------------------------------------------------------------------
    output wire [15:0]  o_SND_L,
    output wire [15:0]  o_SND_R,

    //------------------------------------------------------------------
    // HPS ioctl download (CPU is held while i_IOCTL_DOWNLOAD=1)
    //------------------------------------------------------------------
    input  wire         i_IOCTL_DOWNLOAD,
    input  wire         i_IOCTL_WR,
    input  wire [26:0]  i_IOCTL_ADDR,    // NOTE: wraps at 128 MiB - the H7b.4
                                         // decoder keys on its own byte counter
    input  wire [15:0]  i_IOCTL_DATA,    // hps_io WIDE=1: {odd,even} bytes/strobe
    input  wire [15:0]  i_IOCTL_INDEX,
    output wire         o_IOCTL_WAIT,

    //------------------------------------------------------------------
    // HPS ioctl upload (.nvm save): hps_io reads o_IOCTL_DIN for the
    // current i_IOCTL_ADDR and pulses i_IOCTL_RD as it advances, with no
    // handshake.  o_IOCTL_UPLOAD_REQ asks Main to run the save.
    //------------------------------------------------------------------
    input  wire         i_IOCTL_UPLOAD,
    input  wire         i_IOCTL_RD,
    output wire [15:0]  o_IOCTL_DIN,
    output wire         o_IOCTL_UPLOAD_REQ,

    //------------------------------------------------------------------
    // MiSTer SDRAM module pins (MISTER_SDRAM arm; SDRAM_CLK is a PLL
    // output in the wrapper - phase-tunable - not driven from here)
    //------------------------------------------------------------------
    output wire [12:0]  o_SDRAM_A,
    output wire [1:0]   o_SDRAM_BA,
    output wire         o_SDRAM_nCS,
    output wire         o_SDRAM_nRAS,
    output wire         o_SDRAM_nCAS,
    output wire         o_SDRAM_nWE,
    output wire [1:0]   o_SDRAM_DQM,     // connector DQML/H (unrouted on 128MB boards)
    output wire         o_SDRAM_CKE,
    output wire [15:0]  o_SDRAM_DQ_O,    // split DQ: wrapper/TB owns the tristate
    output wire         o_SDRAM_DQ_OE,
    input  wire [15:0]  i_SDRAM_DQ_I,

    //------------------------------------------------------------------
    // MiSTer DDRAM face (H7b.2: the whole blit stack lives behind it -
    // VRAM trains + NAND, arbitrated by the shared CV1k_ddr3_harness;
    // o_DDRAM_CLK = the 153.6 MHz blit domain clock)
    //------------------------------------------------------------------
    output wire         o_DDRAM_CLK,
    input  wire         i_DDRAM_BUSY,
    output wire [7:0]   o_DDRAM_BURSTCNT,
    output wire [28:0]  o_DDRAM_ADDR,
    input  wire [63:0]  i_DDRAM_DOUT,
    input  wire         i_DDRAM_DOUT_READY,
    output wire         o_DDRAM_RD,
    output wire [63:0]  o_DDRAM_DIN,
    output wire [7:0]   o_DDRAM_BE,
    output wire         o_DDRAM_WE,

    //------------------------------------------------------------------
    // status
    //------------------------------------------------------------------
    output wire         o_INIT_DONE,     // memory subsystem ready (wrapper LED)

    //------------------------------------------------------------------
    // CPU vital-sign taps (core-testing LEDs; observe-only, wrapper
    // rate-limits - see the tap block by the HS3 instance)
    //------------------------------------------------------------------
    output wire         o_VITAL_ACT,     // 1-clk pulse: CPU bus transaction to a NEW address
    output wire         o_VITAL_FRM,     // 1-clk pulse: diag MB_FRAME mailbox store

    //------------------------------------------------------------------
    // H8c bring-up debug inputs (quasi-static; tied 0 by the TBs and by
    // mainline emu - every consumer is CV1K_BRINGUP-gated).  Controller
    // #1 (2026-07-27): the capture selectors i_DBG_CAP/NCAP/BCAP are
    // RETIRED - one sampling instant, board-qualified (+3.0); the only
    // remaining hardware knob is the SDRAM_CLK phase (i_DBG_PH display).
    //------------------------------------------------------------------
    input  wire [7:0]   i_DBG_PH,        // signed DPS taps applied (overlay phase bar)
    input  wire [1:0]   i_DBG_PANEL,     // debug panel: 0 = OFF (master gate,
                                         // ship default), 1 = Run vitals,
                                         // 2 = Load-forensics row map (live
                                         // toggle, display only)
    input  wire [2:0]   i_REF_PACE,      // OSD refresh-pacing preset (JEDEC
                                         // multiple), straight to CV1k_sdram

    //------------------------------------------------------------------
    // H9b OSD picture-position trim (MiSTer analog).  Two's complement,
    // + moves the picture RIGHT/DOWN.  Added to the game's OWN 0x38/0x3c
    // values and saturated inside blit_video, and it reaches NOTHING but
    // that module's two sync comparators - the steal phase, blit_gov's
    // raster replica and every CPU-visible register keep the raw values,
    // so the emulated machine is bit-identical with the knobs at 0.
    // Travel from the reset defaults: H -16..+41 dots (1 dot = 1 active
    // pixel), V -16..+3 lines (only 3 lines of DOWN exist - the CV1000's
    // vblank is 22 lines with a 3-line front porch).
    //------------------------------------------------------------------
    input  wire [4:0]   i_HS_OFS,
    input  wire [4:0]   i_VS_OFS,

    //------------------------------------------------------------------
    // R9 screen flip (OSD "Rotation,180", quasi-static, presentation
    // only): blit_video re-indexes its scanout 180 deg - fetch row
    // 239-line, mirrored readout.  No timing output moves, so both the
    // analog face and HDMI flip together.  Exclusive with i_ROT!=0 by
    // the emu's OSD encoding (one selector); this level does not gate.
    //------------------------------------------------------------------
    input  wire         i_FLIP,

    //------------------------------------------------------------------
    // R10 screen rotation: CV1k_rotscan reads the transpose directly
    // out of blitter VRAM and emits it as the o_VGA2_* face, phase-
    // locked to the source frame (zero added latency; CV1k_rotate and
    // its triple buffer retired).  i_ROT=0 is request-free: zero DDR3
    // traffic, the harness arbitration is bit-identical to a build
    // without the client.
    //------------------------------------------------------------------
    input  wire [1:0]   i_ROT,           // 0=off / 1=CW / 2=CCW (quasi-static)
    //------------------------------------------------------------------
    // state agent (CV1k_stateagent): software pause of the SH-3
    //------------------------------------------------------------------
    input  wire         i_PAUSE_REQ,     // level: park the game while high (OSD open)
    output wire         o_PAUSED,        // SH-3 parked in the agent's idle loop
    input  wire         i_SAVE_REQ,      // pulse: dump the CPU state into SBUF
    input  wire         i_RESTORE_REQ,   // pulse: reload the CPU state from SBUF
    input  wire         i_SCRAM_REQ,     // pulse: TEST - junk every restorable register
    input  wire         i_SS_SLOT,       // core slot select, 0 or 1 (quasi-static)
    input  wire         i_SS_SD,         // write Main's chunk headers after a SAVE
    input  wire         i_HPS_HB,        // HPS heartbeat: one pulse per hps_io SPI
                                         //   transaction.  Drives the agent's SD
                                         //   write hold; tie 0 in a rig that has
                                         //   no HPS and the hold never arms.
    output wire         o_SS_EMPTY,      // level: the last RESTORE hit an empty slot
    output wire         o_SAVE_DONE,     // level: the routine acknowledged the save
    output wire         o_RESTORE_DONE,  // level: the routine acknowledged the restore
    output wire         o_SCRAM_DONE,    // level: the routine acknowledged the scramble
    output wire [3:0]   o_SA_STATE,      // agent FSM state (debug)
    output wire [7:0]   o_SA_ERR         // agent sticky error flags (debug)
);

//------------------------------------------------------------------
// internal legacy names: the board netlist below predates the H7b.1
// port reshape and is UNCHANGED - it keeps addressing the clock and
// resets by their original names.
//------------------------------------------------------------------
//------------------------------------------------------------------
// THE DDR3 MEMORY MAP - one table, every consumer takes its base from
// here (2026-09-17, save-state step 5).  The whole map is packed into a
// single fragment so the free space left over is one contiguous piece:
//
//   0x2600_0000  save-state region  4 framework chunks x 41 MB = 164 MB
//                  chunk 1  0x2600_0000   core slot 1, first  chunk
//                  chunk 2  0x2890_0000   core slot 1, second chunk
//                  chunk 3  0x2B20_0000   core slot 2, first  chunk
//                  chunk 4  0x2DB0_0000   core slot 2, second chunk
//   0x3040_0000  blitter VRAM        64 MB
//   0x3440_0000  NAND u2 image      132 MB (65536 pages x 2112 B)
//   0x3C80_0000  YMZ u23 slot         8 MB
//   0x3D00_0000  YMZ u24 slot         8 MB
//   0x3D80_0000  free               40 MB, one fragment, to 0x3FFF_FFFF
//
// The MRA `address=` attributes (srcs/mra/*.mra) MUST match NAND/U23.
//------------------------------------------------------------------
localparam [28:0] DDR3_SS_BASE_W   = 29'h04C0_0000;   // byte 0x2600_0000
localparam [28:0] DDR3_SS_CHUNK_W  = 29'h0052_0000;   // 41 MB per chunk
localparam [28:0] DDR3_VRAM_BASE_W = 29'h0608_0000;   // byte 0x3040_0000
localparam [28:0] DDR3_NAND_BASE_W = 29'h0688_0000;   // byte 0x3440_0000
localparam [28:0] DDR3_U23_BASE_W  = 29'h0790_0000;   // byte 0x3C80_0000
localparam [28:0] DDR3_U24_BASE_W  = 29'h07A0_0000;   // byte 0x3D00_0000

wire i_CLK   = i_EMU_CLK102M;
wire i_CEN   = 1'b1;                         // architectural clock enable (never gated)
wire i_POR_n;                                // CPU power-on reset   (sequencer below)
wire i_RST_n;                                // CPU manual reset     (sequencer below)

// H7b.2 / c102 merge (2026-07-26): the VRAM/DDR3 domain clock.  Since
// the merge only blit_top's draw/fill side + blit_batch +
// CV1k_ddr3_harness + CV1k_nand live here; the blitter's CKIO side
// (regs/fetch/gov/video timing) runs on i_CLK @ CKIO_PCEN with the CPU.
wire blit_clk = i_EMU_CLK153M;

//------------------------------------------------------------------
// H7b.1 reset sequencer (replaces tb_cv1k's ad-hoc `#` ordering, which
// cannot exist on target).  Release order on a hard reset:
//   i_EMU_INITRST_n rises -> memory subsystem runs (pump JEDEC init /
//   vendor-flash Tvcs is the TB's affair) -> cpu_go -> CPU POR released
//   on that edge, RESETM released 8 clocks later (the exact stagger the
//   old TB applied).  A soft reset or an ioctl download drops cpu_go
//   and re-runs only the CPU stagger.
//------------------------------------------------------------------
wire pump_init_done;                         // MISTER arm (tied 1 otherwise)
wire dl_hold;
`ifdef MISTER_SDRAM
// H7b.4: the hold covers the whole download AND the ioctl decoder's
// drain (a packed DDR3 word may still be crossing into the 153.6 domain
// just after ioctl_download falls) - the CPU POR releases only once the
// DDRAM face is definitively back with the harness.  Controller #1 adds
// its NOR-loader drain (ld_busy: halfwords still in the download FIFO).
wire ioctl_hold;
wire ld_busy;
assign dl_hold = ioctl_hold | ld_busy;
`else
assign dl_hold = 1'b0;
`endif

// H7b.4 split: the download holds the CPU in MANUAL reset (RESETM), not
// POR.  HS3's CKIO divider (cpg_wdt ckio_ph) is reset by POR ONLY, and
// its phase parity on the 51.2 MHz grid is set by the POR-release edge -
// releasing POR at the download's end (an arbitrary 102.4 edge) put CKIO
// rises on 153.6 FALLING edges (pcen23 misphase, found by H7b.7 cell C).
// So POR releases at the TB/emu-anchored SOFTRST instant (known-good
// parity), CKIO locks its grid phase once, and a download only extends
// the RESETM hold; the blitter/board glue hold on sys_rst_n throughout.
// (On-target note, H7b.8: soft reset still cycles POR - parity there is
// a PLL/sequencer determinism item; and a real seconds-long HPS download
// opens NO refresh windows on the idle grid - see the pump header.)
wire cpu_por_go = i_EMU_INITRST_n & i_EMU_SOFTRST_n & pump_init_done;

// dl_hold release quantizer (H7b.7 cell C determinism): a download ends
// on an arbitrary 102.4 edge, but the RESETM release must land on the
// same CKIO sub-phase as a preload boot's POR release (where ckio_ph=0,
// CKIO high, falling next clock).  Extending the hold to the next
// CKIO_PCEN instant makes cpu_go rise one clock after PCEN = a ph=0
// edge = exactly that alignment.  Inert when dl_hold never rises.
reg dl_hold_q = 1'b0;
always @(posedge i_EMU_CLK102M) begin
    if (dl_hold)        dl_hold_q <= 1'b1;
    else if (CKIO_PCEN) dl_hold_q <= 1'b0;
end

//------------------------------------------------------------------
// H8h silicon POR-release grid-parity quantizer (closes the "soft
// reset still cycles POR - parity is a PLL/sequencer determinism
// item" note above; board sessions #8/#9: OSD resets randomly froze
// the LEDs - a per-reset parity lottery).
//
// HS3's CKIO divider starts on the first clocked 102.4 edge with POR
// high; that edge's parity on the 51.2 MHz grid decides whether CKIO
// rises land on COINCIDENT 153.6 rising edges (type A, the parity
// every sim gate runs at) or on the mid-grid edges (type B = the
// H7b.7 cell-C pcen23 misphase: blit_pcen3 instants shift a half
// 153.6 cycle and every cross-domain path loses 3.26 ns).  Nothing
// quantized this on target: pump_init_done (hard reset) or the OSD
// release (soft) land on an arbitrary edge.
//
// i_EMU_CLK51M is the PLL C3 tap - 51.2 MHz shifted +270 deg (144
// VCO/8 taps = 18 VCO cycles), so sampled in the 102.4 domain it
// reads HIGH at type-A edges and LOW at type-B edges, ~4.9 ns from
// either transition (derive_pll_clocks times the tap->FF path with
// exactly that window).  go_q therefore SETS on a type-B edge, so
// the first POR-high edge HS3 clocks is type A - the sim parity, by
// construction, on every reset flavor (cold POR, OSD, knob, relock).
// Assertion stays asynchronous through cpu_por_go's terms upstream;
// only the release is filtered (Cummings SNUG2003 discipline).
// Sim: `ifndef SYNTHESIS keeps the H7b.1 combinational release -
// the TB-anchored instant IS the datum, and the TBs tie the tap 0.
//------------------------------------------------------------------
`ifdef SYNTHESIS
reg go_q = 1'b0;
always @(posedge i_EMU_CLK102M) begin
    if (!cpu_por_go)        go_q <= 1'b0;   // async-source assert: held by upstream
    else if (!i_EMU_CLK51M) go_q <= 1'b1;   // this edge type B -> next edge type A
end
wire cpu_por_go_g = go_q;
`else
wire cpu_por_go_g = cpu_por_go;
wire _unused_h8h_grid = &{1'b0, i_EMU_CLK51M, 1'b0};
`endif

wire cpu_go = cpu_por_go_g & ~dl_hold & ~dl_hold_q;

reg [3:0] rst_cnt = 4'd0;
always @(posedge i_EMU_CLK102M) begin
    if (!cpu_go)             rst_cnt <= 4'd0;
    else if (rst_cnt != 4'd9) rst_cnt <= rst_cnt + 4'd1;
end
assign i_POR_n = cpu_por_go_g;               // sim: same release edge the TB drove
assign i_RST_n = cpu_go & (rst_cnt >= 4'd8); // 8-clock stagger (old tb repeat(8))

// board glue + blit stack reset: identical to the old i_POR_n in every
// non-download run (dl_hold=0 -> sys_rst_n == i_POR_n, same edge), and
// held through a download so the DDRAM face stays with the ioctl mux
wire sys_rst_n = cpu_go;

//------------------------------------------------------------------
// H9 video time base rail (MiSTer analog video).  The framework serves
// the analog/direct-video outputs straight from the core's sync, and it
// streams the MRA into the core with the whole blit stack held
// (dl_hold -> sys_rst_n low) - so on the board the screen loses sync for
// the entire ROM upload, and again for every OSD/button reset.  The
// blitter's sync generator is a free-running counter that needs neither
// the CPU nor VRAM, so it gets its own rail: released the FIRST time the
// core's POR releases, and never re-asserted.
//
//   * the first release is cpu_por_go_g itself, i.e. the exact instant
//     sys_rst_n first rises on a plain boot (dl_hold=0) - every standing
//     sim is bit-identical;
//   * a download releases INITRST at its start and cpu_por_go_g with the
//     pump's init done, so the time base starts a few hundred us into
//     the upload and runs for the rest of it (dl_hold holds only
//     sys_rst_n);
//   * SOFTRST (OSD/button) drops cpu_por_go_g but vid_seen holds the
//     rail up: the CPU and the blitter proper reboot underneath a sync
//     face that never stops.
//
// Consumers: blit_video's counters/sync face/line events/line store and
// blit_gov's replica of the SAME reference raster counter (blit_top's
// i_RST_VID_n).  Pixel data, registers, fetch, governor state, draw and
// the IRQ shapers stay on sys_rst_n - a held blitter scans out black.
//------------------------------------------------------------------
reg  vid_seen = 1'b0;
always @(posedge i_EMU_CLK102M) if (cpu_por_go_g) vid_seen <= 1'b1;
wire vid_rst_n = cpu_por_go_g | vid_seen;

//------------------------------------------------------------------
// H8h silicon blit-domain reset release synchronizers (Cummings
// SNUG2002/2003 async-assert / sync-deassert, one per domain).  The
// c102-released resets fan out to thousands of 153.6-domain sync-reset
// inputs; an unsynchronized release edge gives every one of them a
// recovery race against the next blit edge.  Two blit flops make the
// release a registered blit-domain event (deterministic: the go_q
// launch edge is type B, 3.26 ns to the next 153.6 edge, a normally
// timed related-clock path).  The blit stack leaves reset 2 blit
// cycles after the c102 side - the CPU's first blitter access is
// milliseconds away, and a fixed offset shifts nothing observable.
// Sim keeps the same-instant release (the datum's convention).
//------------------------------------------------------------------
// (c102 merge: the hard-reset twin blit_hrst_n went with the pcen3
// regenerator - its only consumer.  The VRAM stack resets on
// blit_srst_n alone, as before.)
`ifdef SYNTHESIS
reg [1:0] bsr_s = 2'b00;                     // sys reset release, blit side
always @(posedge blit_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) bsr_s <= 2'b00;
    else            bsr_s <= {bsr_s[0], 1'b1};
end
wire blit_srst_n = bsr_s[1];

reg [1:0] bvr_s = 2'b00;                     // vid rail release, blit side
always @(posedge blit_clk or negedge vid_rst_n) begin
    if (!vid_rst_n) bvr_s <= 2'b00;
    else            bvr_s <= {bvr_s[0], 1'b1};
end
wire blit_vrst_n = bvr_s[1];
`else
wire blit_srst_n = sys_rst_n;
wire blit_vrst_n = vid_rst_n;
`endif

assign o_INIT_DONE = pump_init_done;

//------------------------------------------------------------------
// c102 merge (2026-07-26): the H7b.2 blit-domain CKIO enable
// regenerator (blit_pcen3 = p3_q & ~p3_qq off a registered CKIO_PCEN
// sample) and its pcen23 same-instant checker are RETIRED - the
// blitter's CKIO side now runs directly on i_CLK @ CKIO_PCEN (the same
// HS3 ckio_ph enable the rest of the board glue uses), so there is no
// second enable to misphase.  With them go the H7b.7 cell-C pcen23
// class and the H8h POR grid-parity sensitivity of the BLIT domain
// (the quantizer above still owns the CPU-side parity).  blit_clk
// remains the VRAM domain only: blit_top's draw/fill side, blit_batch,
// CV1k_ddr3_harness, CV1k_nand - none of them CKIO-enabled.
//------------------------------------------------------------------

//------------------------------------------------------------------
// Shared external bus nets (SH7709S BSC pins)
//------------------------------------------------------------------
wire [25:0] A;
wire [31:0] D_O;
wire        D_OE;
wire [31:0] D_I;
wire        BS_n, CS0_n, CS2_n, CS3_n, CS4_n, CS5_n, CS6_n;
wire        RD_WR, RAS3L_n, RAS3U_n, CASL_n, CASU_n, RD_n;
wire [3:0]  WE_n;
wire        CKE, CKIO, BACK_n, BUS_OE;
wire        CKIO_PCEN;                       // i_CLK cycle in which CKIO rises
wire        sb_req, sb_wr, sb_burst;         // SH-3 Transaction Port (o_MEM_*):
wire [28:0] sb_addr;                         //   REQ/WR/ADDR feed the vitals taps
wire [1:0]  sb_size;                         //   AND controller #1 (full rails)
wire [4:0]  mem_len;
wire        mem_saddr;
wire [3:0]  mem_wstrb;
wire        mem_de;
wire [31:0] mem_wdata;
wire        mem_ereq, mem_ewr;              // Step A early notice (comb accept
wire [28:0] mem_eaddr;                      //   cone: pad-register leg only)

// U13 CPLD + U2 NAND nets
wire [3:0]  cpld_D;                          // CPLD drive value for D[3:0]
wire        cpld_D_OE;                       // CPLD drives (EEPROM/RTC reads)
wire        u2_ce_n, u2_re_n, u2_we_n;       // U13 -> U2 NAND control strobes
wire        nand_rb_n;                       // U2 ready/busy -> PTE5 (NAND ready)
wire        ymz_cs_n, ymz_audio_rst;         // U13 -> YMZ770C-F chip select/reset

// blitter (CS6 + IRQ) nets
wire        blit_n;                          // U13 o_BLITTER_n (mirrors CS6_n)
wire [31:0] blit_D;                          // blitter read data onto the shared bus
wire        blit_D_OE;                       // blitter drives the bus (CS6 read)
wire        pth_irq2_n;                      // vblank IRQ2 on PTH[2] (real vsync, H5)
wire        pth_irq1_n;                      // blitter-done IRQ1 on PTH[1] (governed, H4)

// blitter bus-mastering nets (H2: BREQ/BACK tenure, fig 10.41).
// Bus ownership is CPU status: BACK_n low = the fetch's tenure.  Both
// masters hold NOP/deselect through the 1-2 CKIO grant tails (fetch regs
// reset/park at CS_n=1), so the mux handover is command-inert.
wire        blit_breq_n;
wire        blit_own = ~BACK_n;
// pump maintenance bus steal (MISTER arm; vendor arm ties inert): the
// pump raises its own BREQ for refresh pairs in CPU-only phases and the
// blitter's grant view is masked while the steal is owned
wire        mnt_breq_n;
wire        mnt_own;
wire        ref_cool;
wire        mem_hold;                    // deferred-accept refresh: pump ->
wire        mem_pend;                    //   HS3 i_MEM_HOLD / HS3 head-wait
wire        hold_cool;                   //   level back; blit grant-view twin
wire        srl_trig;                  // H8B SR-literal victim watch
wire [31:0] srl_got, srl_cnt;
wire        bf_mem_req;                      // blit_fetch o_MEM_* Transaction
wire        bf_mem_wr;                       //   Port - controller #1 consumes
wire [28:0] bf_mem_addr;                     //   the full rails (MISTER arm);
wire [4:0]  bf_mem_len;                      //   read data returns on blit_rd_bus
wire        bf_mem_de;
wire _unused_bf_mem = &{1'b0, bf_mem_wr, 1'b0};
wire [25:0] bf_A;
wire        bf_CS_n, bf_RAS_n, bf_CAS_n, bf_WE;
wire [3:0]  bf_DQM;

// blitter VRAM beat channels (blit_top <-> blit_batch, H7b.2)
wire        bv_srd_req, bv_drd_req, bv_wr_req, bv_wr_rdy, bv_rd_vld;
wire        bv_rq_v, bv_rq_wr, bv_rq_blend;   // r4 raw request legs
wire [24:0] bv_srd_addr, bv_drd_addr, bv_wr_addr;
wire [63:0] bv_srd_data, bv_drd_data, bv_wr_data;
wire [3:0]  bv_wr_mask;
wire        blit_steal;                      // scanout-owns-memory tap (debug)

// H7 descriptor sideband (blit_top -> blit_batch train formation)
wire        dsc_vld, dsc_flipy, dsc_blend, dsc_strict, dsc_px1, dsc_wait;
wire [12:0] dsc_sx_lo, dsc_rows;
wire [11:0] dsc_sy0;
wire [13:0] dsc_npx;
wire [31:0] dsc_dst0;

// blit_batch <-> harness train port + blit_video line-train client
wire        prd_req, prd_rdy, prd_dvld;
wire [22:0] prd_addr;
wire [10:0] prd_len;
wire [63:0] prd_data;
wire        pwr_req, pwr_rdy;
wire [22:0] pwr_addr;
wire [63:0] pwr_data;
wire [3:0]  pwr_be;
wire        rd_train, wr_train;
wire        lf_req, lf_dvld;
wire [11:0] lf_y;
wire [12:0] lf_x0;
wire [63:0] lf_data;

//------------------------------------------------------------------
// Split board data bus (2026-07-31; replaces the single tri-state D
// net that z-resolved every driver).  WRITE direction: no shared net
// exists - o_D_O fans out point-to-multipoint and every peripheral
// takes the explicit write view (vendor models via their *_in patch
// ports).  READ direction: explicit per-lane AND-OR merge with a 0
// default - the exact function both Verilator and Quartus already
// synthesized for the resolved net (undriven lanes read 0, matching
// the DE10's undriven-pin decay), so behavior is bit-identical by
// construction; driver overlap is now CHECKED (at-most-one-OE oracle
// below) instead of silently OR-resolved.  The memory serve face
// (SDRAM CS3 beats + NOR CS0 window) fans out again on its own read
// bus to blit_fetch's bus-master tenure captures.
//------------------------------------------------------------------
wire [31:0] rd_mem;         // memory read serve (per-SDRAM-arm assign)
wire [1:0]  mem_oe_chk;     // {CS3 serve, NOR} OE view for the oracle
wire [7:0]  rd_nand;        // U2 NAND read byte (per-NAND-arm assign)
wire        nand_oe_chk;    // U2 OE view for the oracle
wire [31:0] cpu_rd_bus = sa_rd_oe ? sa_rdata                 // state-agent overlay (trampoline / P2 window)
                       : (rd_mem
                        | ({32{blit_D_OE}} & blit_D)
                        | {24'h00_0000, rd_nand}
                        | {28'h000_0000, ({4{cpld_D_OE}} & cpld_D)});
assign D_I = D_OE ? D_O : cpu_rd_bus;   // write echo kept (resolved-net semantics)
// Blitter read bus = the FULL bus view, same as the blitter's DQ pins
// see on the PCB (write echo included).  NOT narrowed to rd_mem: the
// fetch provably samples at least one non-serve cycle whose stale-bus
// value feeds its pacing (anchor 3-steal cell busy_end moved 6 CKIO
// under a rd_mem-only feed, 2026-07-31) - narrowing is a BEHAVIOR
// decision gated on the off-OE sampling audit, not free latitude.
wire [31:0] blit_rd_bus = D_I;
// blit_rd_bus's served-word tick (round-2a phase-alignment fix, see
// blit_fetch.sv section B): per-arm assign below (MISTER_SDRAM =
// pump_g_oe, the real o_G_RDATA_OE; vendor arm ties it 1 - see each arm).
wire        blit_rd_bus_oe;

`ifndef SYNTHESIS
// at-most-one-driver oracle: the board's physical contention rule,
// checked instead of resolved.  D_OE (CPU write drive) is included -
// a read OE overlapping a write drive is exactly the class the old
// resolved net would have hidden.  Vendor chip models keep their
// internal z-drive on private point-to-point nets (single driver by
// construction), so they are represented by tied-off chk bits.
always @(posedge i_CLK) if (i_CEN) begin
    if ($countones({D_OE, blit_D_OE, cpld_D_OE, nand_oe_chk, mem_oe_chk}) > 1)
        $fatal(2, "[dbus] driver overlap: D_OE=%b blit=%b cpld=%b nand=%b mem_g/n=%b t=%0t",
               D_OE, blit_D_OE, cpld_D_OE, nand_oe_chk, mem_oe_chk, $time);
end
`endif

// area-0 bus width strap = 16 bit (Table 10.4: MD4=1, MD3=0)
localparam MD4 = 1'b1, MD3 = 1'b0;

// sound: YMZ770C-F (CV1k_ymz770c instance, wired at the DDR3 harness below)
assign o_SND_L = ymz_pcm_l;
assign o_SND_R = ymz_pcm_r;

//==================================================================
//  State agent: software pause (NMI + trampoline + P2 idle loop)
//==================================================================
wire        sa_nmi_n, sa_nmi_agent, sa_nmi_hold;
wire        sa_inv_req, sa_inv_rdy, sa_inv_done, sa_inv_hit, sa_inv_dirty;
wire [28:0] sa_inv_addr;
wire [31:0] hs3_sr, hs3_vbr;
wire        hs3_exc_entry;
wire        hs3_dmac_dete;      // any DMAC channel holds DE & TE (park arming term)
wire [3:0]  hs3_tmu_req;        // TMU {TICPI2,TUNI2,TUNI1,TUNI0} (park arming term)
wire        sa_rd_oe;
wire [31:0] sa_rdata;
// YMZ770C Level A save state: the agent owns the freeze pair and the image
// word port (docs/ymz_freeze_and_state.md sect. 7).
wire        ymz_freeze_core, ymz_freeze_rom;
wire        ymz_ss_safe, ymz_ss_busy, ymz_ss_we, ymz_ss_restore;
wire [7:0]  ymz_ss_addr_w;
wire [31:0] ymz_ss_rdata, ymz_ss_wdata;

// save-state memory copy engine rails (CV1k_sscopy)
wire        ss_own;                         // the engine owns the pump's CPU port
wire        ss_mem_ereq, ss_mem_ewr, ss_mem_req, ss_mem_wr, ss_mem_de;
wire [28:0] ss_mem_eaddr, ss_mem_addr;
wire [4:0]  ss_mem_len;
wire [31:0] ss_mem_wdata;
wire [31:0] ss_pump_rdata;                  // pump serve face (per-arm assign)
wire        ss_pump_rvld;
wire        ss_eng_idle;
wire        cp_go, cp_load, cp_done, cp_empty, cp_sb_rd, cp_sb_we;
wire [12:0] cp_sb_addr;
wire [31:0] cp_sb_rdata, cp_sb_wdata;
// peripheral snapshot rails (state agent <-> NAND / blitter / U13)
wire [9:0]  per_addr;
wire [31:0] per_wdata;
wire [31:0] nd_ss_rdata, bl_ss_rdata;
wire [5:0]  cl_ss_rdata;
wire        nd_ss_we, nd_ss_safe, bl_ss_we, cl_ss_we;
wire        ssh_req, ssh_rdy, ssh_dvld, ssh_we, ssh_wack;
wire [28:0] ssh_addr;
wire [10:0] ssh_len;
wire [63:0] ssh_data, ssh_wdata;

CV1k_stateagent #(
    .HB_TMO   (SS_HB_TMO),
    .HB_START (SS_HB_START),
    .HB_END   (SS_HB_END)
) u_stateagent (
    .i_CLK       (i_CLK),        .i_RST_n     (i_RST_n),
    .i_PAUSE_REQ (i_PAUSE_REQ),  .o_PAUSED    (o_PAUSED),
    .i_SAVE_REQ  (i_SAVE_REQ),   .o_SAVE_DONE   (o_SAVE_DONE),
    .i_RESTORE_REQ(i_RESTORE_REQ), .o_RESTORE_DONE(o_RESTORE_DONE),
    .i_SCRAM_REQ (i_SCRAM_REQ),  .o_SCRAM_DONE  (o_SCRAM_DONE),
    .i_SS_SD     (i_SS_SD),       .i_HPS_HB      (i_HPS_HB),
    .i_SR        (hs3_sr),       .i_VBR       (hs3_vbr),  .i_EXC_ENTRY (hs3_exc_entry),
    .o_NMI_n     (sa_nmi_n),     .o_NMI_AGENT (sa_nmi_agent), .o_NMI_HOLD (sa_nmi_hold),
    .o_INV_REQ   (sa_inv_req),   .o_INV_ADDR  (sa_inv_addr),
    .i_INV_RDY   (sa_inv_rdy),   .i_INV_DONE  (sa_inv_done),
    .i_INV_HIT   (sa_inv_hit),   .i_INV_DIRTY (sa_inv_dirty),
    .i_DMAC_DETE (hs3_dmac_dete), .i_TMU_REQ  (hs3_tmu_req),
    .i_MEM_EREQ  (mem_ereq),     .i_MEM_EADDR (mem_eaddr), .i_MEM_EWR  (mem_ewr),
    .i_MEM_REQ   (sb_req),       .i_MEM_WR    (sb_wr),    .i_MEM_ADDR  (sb_addr),
    .i_MEM_LEN   (mem_len),      .i_MEM_DE    (mem_de),   .i_MEM_WDATA (mem_wdata),
    .o_RD_OE     (sa_rd_oe),     .o_RDATA     (sa_rdata),
    .o_YMZ_FREEZE_CORE(ymz_freeze_core), .o_YMZ_FREEZE_ROM(ymz_freeze_rom),
    .i_YMZ_SS_SAFE (ymz_ss_safe),   .o_YMZ_SS_ADDR (ymz_ss_addr_w),
    .i_YMZ_SS_RDATA(ymz_ss_rdata),  .o_YMZ_SS_WE   (ymz_ss_we),
    .o_YMZ_SS_WDATA(ymz_ss_wdata),  .o_YMZ_SS_RESTORE(ymz_ss_restore),
    .i_YMZ_SS_BUSY (ymz_ss_busy),
    .o_PER_ADDR  (per_addr),      .o_PER_WDATA (per_wdata),
    .i_ND_SS_RDATA(nd_ss_rdata), .i_ND_SS_SAFE(nd_ss_safe), .o_ND_SS_WE(nd_ss_we),
    .i_BL_SS_RDATA(bl_ss_rdata), .o_BL_SS_WE  (bl_ss_we),
    .i_CL_SS_RDATA(cl_ss_rdata), .o_CL_SS_WE  (cl_ss_we),
    .i_BLIT_BUSY (bl_busy_w),
    .o_CP_GO     (cp_go),        .o_CP_LOAD   (cp_load),   .i_CP_DONE (cp_done),
    .i_CP_EMPTY  (cp_empty),     .o_SS_EMPTY  (o_SS_EMPTY),
    .i_CP_SB_ADDR(cp_sb_addr),   .i_CP_SB_RD  (cp_sb_rd),  .o_CP_SB_RDATA(cp_sb_rdata),
    .i_CP_SB_WE  (cp_sb_we),     .i_CP_SB_WDATA(cp_sb_wdata),
    .o_STATE     (o_SA_STATE),   .o_ERR       (o_SA_ERR)
);

//==================================================================
//  Save-state memory copy engine (CV1k_sscopy): VRAM / work RAM /
//  SBUF <-> the selected DDR3 core slot (two framework chunks of
//  41 MB each inside the SS region at byte 0x2600_0000).  Two faces: the CPU
//  transaction port of the pump (injected while the SH-3 is parked -
//  ss_own is the mux select below) and a sixth, lowest-priority
//  client of CV1k_ddr3_harness.  Idle = every rail below is static,
//  so the datum sees nothing.
//==================================================================
CV1k_sscopy #(
    .SLOT_BASE_W (DDR3_SS_BASE_W),
    .CHUNK_W     (DDR3_SS_CHUNK_W),
    .VRAM_BASE_W (DDR3_VRAM_BASE_W)
) u_sscopy (
    .i_CLK       (i_CLK),          .i_RST_n     (i_RST_n),
    .i_GO        (cp_go),          .i_LOAD      (cp_load),
    .i_SLOT      (i_SS_SLOT),      .i_HDR_EN    (i_SS_SD),
    .o_BUSY      (),               .o_DONE      (cp_done),  .o_EMPTY (cp_empty),
    .o_MEM_OWN   (ss_own),
    .o_MEM_EREQ  (ss_mem_ereq),    .o_MEM_EADDR (ss_mem_eaddr), .o_MEM_EWR (ss_mem_ewr),
    .o_MEM_REQ   (ss_mem_req),     .o_MEM_WR    (ss_mem_wr),    .o_MEM_ADDR(ss_mem_addr),
    .o_MEM_LEN   (ss_mem_len),     .o_MEM_DE    (ss_mem_de),    .o_MEM_WDATA(ss_mem_wdata),
    .i_MEM_RDATA (ss_pump_rdata),  .i_MEM_RVLD  (ss_pump_rvld), .i_ENG_IDLE(ss_eng_idle),
    .i_CPU_REQ   (sb_req),         .i_CPU_EREQ  (mem_ereq),
    .i_CPU_WR    (sb_wr),          .i_CPU_LEN   (mem_len),      .i_CPU_DE  (mem_de),
    .o_SB_ADDR   (cp_sb_addr),     .o_SB_RD     (cp_sb_rd),     .i_SB_RDATA(cp_sb_rdata),
    .o_SB_WE     (cp_sb_we),       .o_SB_WDATA  (cp_sb_wdata),
    .i_CLK_DDR   (blit_clk),       .i_RST_DDR_n (blit_srst_n),
    .o_ss_req    (ssh_req),        .o_ss_addr   (ssh_addr),     .o_ss_len  (ssh_len),
    .i_ss_rdy    (ssh_rdy),        .i_ss_dvld   (ssh_dvld),     .i_ss_data (ssh_data),
    .o_ss_we     (ssh_we),         .o_ss_wdata  (ssh_wdata),    .i_ss_wack (ssh_wack)
);

//==================================================================
//  SH7709S  (HS3 subset core, read-only IP)
//==================================================================
HS3 #(
    .RESET_PC   (32'hA000_0000),
    .BIG_ENDIAN (1'b1)
) u_hs3 (
    .i_POR_n (i_POR_n), .i_RST_n (i_RST_n),
    .i_CLK   (i_CLK),   .i_CEN   (i_CEN),
    .o_CKIO  (CKIO),    .i_EXTAL2(i_EXTAL2),
    .o_CKIO_PCEN(CKIO_PCEN), .o_CKIO_NCEN(),    // single-clock enables for board glue

    // shared external bus
    .o_A(A), .o_D_O(D_O), .o_D_OE(D_OE), .i_D_I(D_I),
    .o_BS_n(BS_n),
    .o_CS0_n(CS0_n), .o_CS2_n(CS2_n), .o_CS3_n(CS3_n),
    .o_CS4_n(CS4_n), .o_CS5_n(CS5_n), .o_CS6_n(CS6_n),
    .o_RD_WR(RD_WR),
    .o_RAS3L_n(RAS3L_n), .o_RAS3U_n(RAS3U_n),
    .o_CASL_n(CASL_n),   .o_CASU_n(CASU_n),
    .o_WE_n(WE_n), .o_RD_n(RD_n),
    .i_WAIT_n(1'b1),                       // no external wait insertion
    .i_MD4(MD4), .i_MD3(MD3),
    .o_CKE(CKE),
    .i_BREQ_n(blit_breq_n & mnt_breq_n), .o_BACK_n(BACK_n), .o_BUS_OE(BUS_OE),
    .o_RASCAS_OE(), .o_A_PU(), .o_D_PU(), .o_IRQOUT_n(),

    // Transaction Port (HS3/docs/HS3_Transaction_Port_Guide.md): the
    // FIFO-consumer rails feed controller #1 (CV1k_sdram) - REQ pulse +
    // held fields at the accept edge, DE = read pop / write push, read
    // data returned as the controller's FWFT head on the D bus.  CS_n is
    // redundant with ADDR[28:26] and stays unconsumed.
    .o_MEM_REQ(sb_req), .o_MEM_WR(sb_wr), .o_MEM_BURST(sb_burst),
    .o_MEM_SIZE(sb_size), .o_MEM_ADDR(sb_addr), .o_MEM_LEN(mem_len),
    .o_MEM_SADDR(mem_saddr), .o_MEM_CS_n(), .o_MEM_WSTRB(mem_wstrb),
    .o_MEM_DE(mem_de), .o_MEM_WDATA(mem_wdata),
    // Step A early notice (combinational accept cone - consumed by the
    // pump's fd_e pad-register leg ONLY; PEND bank unused for now)
    .o_MEM_EREQ(mem_ereq), .o_MEM_EADDR(mem_eaddr), .o_MEM_EWR(mem_ewr),
    .o_MEM_PEND(mem_pend), .o_MEM_PADDR(), .o_MEM_PWR(),
    // consumer accept-hold (docs/hs3_mem_hold_request.md): a third source
    // for the BSC front-end's valid-but-not-ready wait class - the pump
    // defers accepts for the residual of an in-flight maintenance pair
    .i_MEM_HOLD(mem_hold),
    // NOTE: i_MEM_READY is ORed into the BSC generic-completion term
    // (gen_ext_done = i_MEM_RSP_VALID | i_MEM_READY, bsc.sv l.334). It must
    // be 0 so generic (area-0 NOR) reads complete on the physical wait-state
    // countdown and latch stable i_D_I - tying it 1 finishes every read in
    // one cycle and samples the bus before the flash has driven.
    .i_MEM_READY(1'b0), .i_MEM_RSP_VALID(1'b0), .i_MEM_FAULT(1'b0),
    .o_MEM_RSP_READY(),

    .i_NMI(sa_nmi_n),                      // state agent's NMI (idle high, edge triggered)
    // state-agent hooks (CV1k fork of HS3, sim/ip_cores/HS3: tied off = stock)
    .i_NMI_AGENT(sa_nmi_agent), .i_NMI_HOLD(sa_nmi_hold),
    .o_DBG_SR(hs3_sr), .o_DBG_VBR(hs3_vbr), .o_EXC_ENTRY(hs3_exc_entry), .o_EXC_ENTRY_PC(),
    .i_INV_REQ(sa_inv_req), .i_INV_ADDR(sa_inv_addr),
    .o_INV_RDY(sa_inv_rdy), .o_INV_DONE(sa_inv_done),
    .o_INV_HIT(sa_inv_hit), .o_INV_DIRTY(sa_inv_dirty),
    .o_DMAC_DETE(hs3_dmac_dete),           // park arming term: DE & TE on any channel
    .o_TMU_REQ(hs3_tmu_req),               // park arming term: raw TMU interrupt requests

    // I/O port pads - JAMMA inputs per the MAME cv1k.cpp map (header),
    // everything else tied to benign idle, outputs open.  PTA_O is tapped
    // (H8 bring-up): the diag ROM drives PTA0 = software heartbeat and
    // PTA[3:2] = SDRAM-check verdict (observe-only; unused pins stay open)
    .i_PTA_I(8'hFF), .o_PTA_O(pta_o), .o_PTA_OE(), .o_PTA_PU(),
    .i_PTB_I(8'hFF), .o_PTB_O(), .o_PTB_OE(), .o_PTB_PU(),
    .i_PTC_I({2'b11, i_SYS_n}),                             // PORT_C: system inputs
    .o_PTC_O(), .o_PTC_OE(), .o_PTC_PU(),
    .i_PTD_I(i_P1_n), .o_PTD_O(), .o_PTD_OE(), .o_PTD_PU(), // PORT_D: player 1
    .i_PTE_I({2'b11, nand_rb_n, 5'b11111}),                 // bit5 = U2 NAND ready/busy
    .o_PTE_O(), .o_PTE_OE(), .o_PTE_PU(),
    .i_PTF_I({6'b111111, i_S3_TEST_n, 1'b1}),               // PORT_F bit1: S3 test button
    .o_PTF_PU(),
    .i_PTG_I(8'hFF), .o_PTG_PU(),
    .i_PTH_I({5'b11111, pth_irq2_n | ~irq2_en, pth_irq1_n, 1'b1}),   // PTH[2]=IRQ2 vblank (H0), PTH[1]=IRQ1 blit done (H3 provisional)
    .o_PTH_O(), .o_PTH_OE(), .o_PTH_PU(),
    .i_PTJ_I(8'hFF), .o_PTJ_O(), .o_PTJ_OE(), .o_PTJ_PU(),
    .i_PTK_I(8'hFF), .o_PTK_O(), .o_PTK_OE(), .o_PTK_PU(),
    .i_PTL_I(i_P2_n),                                       // PORT_L: player 2
    .i_SCPT_I(8'hFF), .o_SCPT_O(), .o_SCPT_OE(), .o_SCPT_PU()
);

//------------------------------------------------------------------
// CPU vital-sign taps (core-testing bring-up): observe-only capture of
// the early-transaction sideband.  ACT = an accepted CPU bus transaction
// to a DIFFERENT address than the previous one - a wedged bus or a
// one-address crash spin stops qualifying, while normal execution
// (op-list stores, polls interleaved with fresh addresses) keeps it
// alive.  FRM = the diag ROM's MB_FRAME mailbox store (uncached
// 0xAC7F0004 -> physical area-3 0x0C7F0004, sh3_sideband.md sect.3
// byte-address encoding) - a per-frame beat with no ROM cooperation.
// The wrapper rate-limits both to LED speed; nothing feeds back.
//------------------------------------------------------------------
wire [7:0] pta_o;                            // HS3 port-A data (diag vitals GPIO)

reg [28:0] vt_addr_q = 29'd0;
reg        vt_act_q  = 1'b0;
reg        vt_frm_q  = 1'b0;
always @(posedge i_CLK) if (i_CEN) begin
    vt_act_q <= 1'b0;
    vt_frm_q <= 1'b0;
    if (sb_req) begin
        vt_addr_q <= sb_addr;
        vt_act_q  <= (sb_addr != vt_addr_q);
        vt_frm_q  <= sb_wr & (sb_addr == 29'h0C7F_0004);
    end
end
`ifdef CV1K_BRINGUP
// H8 bring-up: ACT = the diag ROM's EXPLICIT software heartbeat (PTA0
// toggle - proves the program loop, not just bus traffic; a crash spin
// that still generates fresh-address fetches no longer qualifies).  The
// ioport pdr is an i_CLK-domain register - plain edge detect, no CDC.
reg pta0_q = 1'b0;
always @(posedge i_CLK) if (i_CEN) pta0_q <= pta_o[0];
assign o_VITAL_ACT = pta_o[0] ^ pta0_q;
// H8r: fresh-address activity as a TOGGLE so the blit-domain overlay can
// age it (board #18: the game drives no PTA heartbeat, so the panel had
// NO CPU-alive sign for game payloads - vt_act_q is exactly the vital
// that works for any program, diag or game)
reg vt_tgl = 1'b0;
always @(posedge i_CLK) if (i_CEN && vt_act_q) vt_tgl <= ~vt_tgl;
// H8r CPU-vitals snapshot (user directive after board #18: name the
// stuck loop from the BOARD, not from multi-hour boot sims).  Every
// ~10 ms freeze the last ACCEPTED bus-transaction address (vt_addr_q -
// the sideband sees every CPU fetch/read/write) plus two free-running
// counters (all transactions / fresh-address transactions) and flip a
// toggle for the overlay.  A hung poll shows 1-3 alternating sampled
// addresses; a crashed CPU freezes one; a healthy boot churns wildly.
// One panel read + the u4 disasm names the loop.
reg [19:0] vs_tmr   = 20'd0;
reg [15:0] vs_txn   = 16'd0, vs_txf   = 16'd0;
reg [28:0] vs_addr  = 29'd0;
reg [15:0] vs_txn_s = 16'd0, vs_txf_s = 16'd0;
reg        vs_tgl   = 1'b0;
always @(posedge i_CLK) if (i_CEN) begin
    if (sb_req)   vs_txn <= vs_txn + 16'd1;
    if (vt_act_q) vs_txf <= vs_txf + 16'd1;
    vs_tmr <= vs_tmr + 20'd1;
    if (&vs_tmr) begin
        vs_addr  <= vt_addr_q;
        vs_txn_s <= vs_txn;
        vs_txf_s <= vs_txf;
        vs_tgl   <= ~vs_tgl;
    end
end
wire _unused_vt = &{1'b0, pta_o[7:4], pta_o[1], 1'b0};

//------------------------------------------------------------------
// H8x exception-dispatch forensics (board: the ibara boot-retry loop).
// The game's VBR stubs (@8C000100/600, installed from ROM 0x1B8/0x1D8)
// read a handler TABLE at P0 0x0C001000 + EXPEVT (interrupts:
// + INTEVT2) before jumping, so every dispatch puts the EVENT CODE on
// the external bus as the low bits of a read no ordinary code ever
// issues.  Every table entry except TRAPA(160)/TMU0-2(400/420/440)/
// IRQ0-5(600..6A0) resolves to FUN_0c0015a4, which jumps through the
// pointer at 0x0C0015AC - ZERO in the image and NEVER written -> jmp
// @0 -> silent reboot from flash = the observed boot-retry sweep.
// Latch the FIRST fatal dispatch (code + the last ordinary bus address
// before it = crash neighborhood), the LAST one's neighborhood, and
// count them all; each boot pass re-runs the cache flush, so the
// table-line fill is a visible miss on every retry.  The 0x5A0 line is
// the fatal HANDLER's own code/pointer fetch (0x15A4/15AC) - excluded,
// or every crash would double-count (cost: masks REF ROVI, which the
// game never enables).  Rows L9/L10/L11; an ioctl download clears.
//------------------------------------------------------------------
reg [11:0] ex_f_code = 12'd0; reg [28:0] ex_f_prev = 29'd0;
reg [28:0] ex_l_prev = 29'd0; reg [15:0] ex_cnt    = 16'd0;
reg        ex_v      = 1'b0;  reg [28:0] ex_shadow = 29'd0;
reg [3:0]  ex_arm    = 4'd0;
wire [11:0] ex_code  = sb_addr[11:0];
wire ex_tbl  = (sb_addr[28:12] == 17'h0C001) && (ex_code < 12'hC00);
wire ex_rtn  = (ex_code[11:5] == 7'h0B)                            // TRAPA
            || (ex_code[11:5] >= 7'h20 && ex_code[11:5] <= 7'h22)  // TMU0-2
            || (ex_code[11:5] >= 7'h30 && ex_code[11:5] <= 7'h35)  // IRQ0-5
            || (ex_code[11:5] == 7'h2D);          // 0c0015a4 handler itself
// VBR stub lines (0x0C0001xx/4xx/6xx): a READ here is exception entry
wire ex_stub  = (sb_addr[28:12] == 17'h0C000) &&
              ((sb_addr[11:8] == 4'h1) || (sb_addr[11:8] == 4'h4) ||
               (sb_addr[11:8] == 4'h6));
// SEQUENCE qualifier: a table read counts only within 8 transactions
// of a stub-line read.  Address alone is NOT enough - the table region
// is ordinary work RAM for any non-game payload (the diag_1k soak
// false-fired 29,572 times on its own bss traffic before this arm).
// Real dispatch always leads with the stub fetch (cache-on: the line
// fill; each ibara boot pass re-runs the cache flush, so every retry's
// first dispatch re-arms), and the table read follows within 1-3.
wire ex_fatal = sb_req && !sb_wr && ex_tbl && !ex_rtn && (ex_arm != 4'd0);
// the dispatch machinery (stub lines + table region) never enters the
// shadow - it must hold the last PRE-exception address
wire ex_mach  = ex_tbl || ex_stub;
always @(posedge i_CLK) if (i_CEN) begin
    if (i_IOCTL_DOWNLOAD) begin
        ex_v <= 1'b0; ex_cnt <= 16'd0; ex_arm <= 4'd0;
        ex_f_code <= 12'd0; ex_f_prev <= 29'd0; ex_l_prev <= 29'd0;
    end else if (sb_req) begin
        if (!sb_wr && ex_stub)      ex_arm <= 4'd8;
        else if (ex_arm != 4'd0)    ex_arm <= ex_arm - 4'd1;
        if (ex_fatal) begin
            ex_cnt    <= ex_cnt + 16'd1;
            ex_l_prev <= ex_shadow;
            if (!ex_v) begin
                ex_v      <= 1'b1;
                ex_f_code <= ex_code;
                ex_f_prev <= ex_shadow;
            end
`ifndef SYNTHESIS
            $display("[exdisp] t=%0t fatal dispatch code=%03x prev=%08x cnt=%0d",
                     $time, ex_code, {3'd0, ex_shadow}, ex_cnt + 16'd1);
`endif
        end else if (!ex_mach) ex_shadow <= sb_addr;
    end
end
// ~10 ms coherent snapshot on the H8r beat (same discipline as vs_addr)
reg [31:0] vs_ex1_s = 32'd0, vs_ex2_s = 32'd0, vs_ex3_s = 32'd0;
always @(posedge i_CLK) if (i_CEN) begin
    if (&vs_tmr) begin
        vs_ex1_s <= {ex_cnt, 4'h0, ex_f_code};
        vs_ex2_s <= {3'd0, ex_f_prev};
        vs_ex3_s <= {3'd0, ex_l_prev};
    end
end

//------------------------------------------------------------------
// H8z quiet-reboot forensics.  BOTH silent restart paths re-fetch
// flash address 0 with NO dispatch-table read - (a) a general
// exception under SR.BL=1 is a MANUAL RESET (HS3 exc_handler
// general_reset_like, SH-3 sec 4.6): a corrupted fill consumed
// inside an interrupt handler (the game's handlers keep BL=1 to the
// RTE) reboots without ever dispatching; (b) the game's own reboot
// helper FUN_0c04a128 ends in jmp @0.  So the H8x rows structurally
// UNDERCOUNT (board: "loading quietly restarts, L9 stays 0").  Latch
// the last ordinary bus address before each flash-0 re-entry:
// prev ~= 0C04A14x = the game's DELIBERATE reboot (then chase which
// self-check pulled the cord); anywhere else = the silent-crash
// neighborhood.  Armed by any work-RAM (area 3) access: the very
// first boot never counts (arm starts 0), and one count per pass -
// the copy loop's own read of flash 0 PRECEDES its first work-RAM
// write, so a pass cannot double-count.  Post-boot the game never
// reads CS0 0x0-0x3 (only the copy loop touches flash): no false
// positives.  Rows L4/L5 + L8 high half; an ioctl download clears.
//------------------------------------------------------------------
reg [28:0] rb_f_prev = 29'd0, rb_l_prev = 29'd0;
reg [15:0] rb_cnt = 16'd0;
reg        rb_arm = 1'b0, rb_v = 1'b0;
wire       rb_hit = (sb_addr[28:2] == 27'd0);
always @(posedge i_CLK) if (i_CEN) begin
    if (i_IOCTL_DOWNLOAD) begin
        rb_arm <= 1'b0; rb_v <= 1'b0; rb_cnt <= 16'd0;
        rb_f_prev <= 29'd0; rb_l_prev <= 29'd0;
    end else if (sb_req && !sb_wr && rb_hit) begin
        if (rb_arm) begin
            rb_arm    <= 1'b0;
            rb_cnt    <= rb_cnt + 16'd1;
            rb_l_prev <= ex_shadow;
            if (!rb_v) begin rb_v <= 1'b1; rb_f_prev <= ex_shadow; end
`ifndef SYNTHESIS
            $display("[rbt] t=%0t flash-0 re-entry #%0d prev=%08x",
                     $time, rb_cnt + 16'd1, {3'd0, ex_shadow});
`endif
        end
    end else if (sb_req && (sb_addr[28:26] == 3'd3))
        rb_arm <= 1'b1;
end
reg [31:0] vs_rb1_s = 32'd0, vs_rb2_s = 32'd0;
reg [15:0] vs_rbc_s = 16'd0;
always @(posedge i_CLK) if (i_CEN) begin
    if (&vs_tmr) begin
        vs_rb1_s <= {3'd0, rb_f_prev};
        vs_rb2_s <= {3'd0, rb_l_prev};
        vs_rbc_s <= rb_cnt;
    end
end

//------------------------------------------------------------------
// SignalTap v2.3 freeze watchdog + flight-recorder qualifier
// (observer-only, bug3_audit_report.md "SIGNALTAP v2.3"; nothing
// feeds back).  Heartbeat = the game's per-frame LIST_ADDR pointer
// write (B8000008 -> phys 0x18000008, flip site 0c049a08); wd_stall
// rises after 2^22 c102 cycles (~41 ms ~ 2.5 frames) without one
// and falls on revive.  bfw_* is the same shape on blit_fetch's
// transaction REQ: at a freeze it separates "blitter wedged
// mid-list" from "CPU stopped kicking".  st_qual marks the
// flight-recorder samples: burst accepts + served burst beats +
// kicks.  The post-death boot-retry copy loop is all NON-burst
// (P2 singles), so 4096 qualified samples hold ~ms of PRE-death
// fill history instead of 40 us of wall clock.  wd_ctr/bfw_ctr
// high bits compile as trigger inputs -> threshold selectable at
// the bench (bit 22 = 41 ms, bit 23 = 82 ms, ...).
//------------------------------------------------------------------
wire       wd_kick = sb_req && sb_wr && (sb_addr[28:2] == 27'h0600_0002);
(* preserve, noprune *) reg        wd_seen  = 1'b0;
(* preserve, noprune *) reg [25:0] wd_ctr   = 26'd0;
(* preserve, noprune *) reg        wd_stall = 1'b0;
(* preserve, noprune *) reg [7:0]  wd_kicks = 8'd0;
always @(posedge i_CLK) if (i_CEN) begin
    if (i_IOCTL_DOWNLOAD) begin
        wd_seen <= 1'b0; wd_ctr <= 26'd0; wd_stall <= 1'b0; wd_kicks <= 8'd0;
    end else begin
        if (wd_kick) begin
            wd_seen <= 1'b1; wd_ctr <= 26'd0; wd_kicks <= wd_kicks + 8'd1;
`ifndef SYNTHESIS
            if (!wd_seen) $display("[wd] t=%0t first LIST kick", $time);
`endif
        end else if (wd_seen && !(&wd_ctr))
            wd_ctr <= wd_ctr + 26'd1;
        wd_stall <= wd_seen && wd_ctr[22] && !wd_kick;
`ifndef SYNTHESIS
        if (wd_seen && wd_ctr[22] && !wd_kick && !wd_stall)
            $display("[wd] t=%0t LIST-kick STALL (~41 ms quiet)", $time);
`endif
    end
end
(* preserve, noprune *) reg        bfw_seen  = 1'b0;                 // blit_fetch heartbeat twin
(* preserve, noprune *) reg [25:0] bfw_ctr   = 26'd0;
(* preserve, noprune *) reg        bfw_stall = 1'b0;
always @(posedge i_CLK) if (i_CEN) begin
    if (i_IOCTL_DOWNLOAD) begin
        bfw_seen <= 1'b0; bfw_ctr <= 26'd0; bfw_stall <= 1'b0;
    end else begin
        if (bf_mem_req) begin
            bfw_seen <= 1'b1; bfw_ctr <= 26'd0;
        end else if (bfw_seen && !(&bfw_ctr))
            bfw_ctr <= bfw_ctr + 26'd1;
        bfw_stall <= bfw_seen && bfw_ctr[22] && !bf_mem_req;
    end
end
// qb_rem shadows the beats owed on the accepted CPU read burst
// (mem_de pops them).  The qualifier must be a REGISTER (SignalTap
// resolves registers/ports only - a (* keep *) wire came up missing
// at insertion), so qualified rows land at event+1: ev_data_q latches
// the served beat off the board bus AT the event so the +1 row still
// carries the beat value (sb_*/op_* address fields are held between
// accepts and stay readable at +1 on their own).
(* preserve, noprune *) reg [4:0] qb_rem = 5'd0;
(* preserve, noprune *) reg        st_qual_q = 1'b0;
(* preserve, noprune *) reg [31:0] ev_data_q = 32'd0;
always @(posedge i_CLK) if (i_CEN) begin
    if (sb_req && sb_burst && !sb_wr) qb_rem <= mem_len;
    else if (mem_de && (qb_rem != 5'd0)) qb_rem <= qb_rem - 5'd1;
    st_qual_q <= (sb_req && sb_burst)
               || (mem_de && (qb_rem != 5'd0)) || wd_kick;
    if (mem_de && (qb_rem != 5'd0)) ev_data_q <= D_I;
end
wire _unused_wd = &{1'b0, wd_stall, wd_kicks, bfw_stall, st_qual_q,
                    ev_data_q, 1'b0};

//------------------------------------------------------------------
// H8c failure-signature mailbox: the diag writes 8 halfwords to CS0
// offset 0x3F0000 (P2 0xA03F0000) - ADDR hi/lo, EXP hi/lo, GOT hi/lo,
// ERR count, then the 0xC1A5 commit tag at index 7.  CS0 writes are
// free real estate: the pump ignores them BY DESIGN.
// Capture at the write-strobe END (flash-protocol data
// validity), commit toggles a flag for the overlay's snapshot.
//------------------------------------------------------------------
reg [15:0] dbg_mb [0:7];
reg        dbg_tgl  = 1'b0;
reg        dbg_wr_d = 1'b0;
reg [2:0]  dbg_idx_d;
reg [15:0] dbg_dat_d;
wire dbg_wr = !CS0_n && BUS_OE && !(WE_n[1] & WE_n[0])
            && (A[21:4] == 18'h3F000);
always @(posedge i_CLK) if (i_CEN) begin
    dbg_wr_d <= dbg_wr;
    if (dbg_wr) begin
        dbg_idx_d <= A[3:1];
        dbg_dat_d <= D_O[15:0];
    end
    if (dbg_wr_d && !dbg_wr) begin
        dbg_mb[dbg_idx_d] <= dbg_dat_d;
`ifndef SYNTHESIS
        $display("[dbgsig] idx=%0d dat=%04x t=%0t", dbg_idx_d, dbg_dat_d, $time);
`endif
        if (dbg_idx_d == 3'd7) dbg_tgl <= ~dbg_tgl;
    end
end
`else
assign o_VITAL_ACT = vt_act_q;
wire _unused_vt = &{1'b0, pta_o, i_DBG_PH, i_DBG_PANEL,
                    bl_busy_w, 1'b0};
`endif
assign o_VITAL_FRM = vt_frm_q;

//==================================================================
//  RTC-9701 EEPROM host face (nvram save/restore).  The ioctl restore
//  lane writes it, CV1k_nvram reads it back for the upload; the array,
//  the read data and the dirty pulse belong to CV1k_rtc9701.
//==================================================================
wire        ee_ce, ee_sclk, ee_di, ee_do;   // U13 <-> U14 serial link
wire        ee_hw_we;
wire [7:0]  ee_hw_addr;
wire [15:0] ee_hw_data;
wire [7:0]  ee_hr_addr;
wire [15:0] ee_hr_data;
wire        ee_dirty;
// a CV1k_nand program/erase inside blocks 0-1 completed (c102 pulse);
// tied low in the arms that have no CV1k_nand
wire        nd_dirty;

`ifndef MISTER_SDRAM
//==================================================================
//  Vendor-datum arm (frozen regression reference, decision 2026-07-16)
//==================================================================
//  U4 - program NOR flash (Macronix MX29LV320E, word mode)
//       area 0 / CS0, 16-bit port on D[15:0]
//==================================================================
assign mnt_breq_n = 1'b1;              // no pump: steal rails inert
assign mnt_own    = 1'b0;
assign mem_hold   = 1'b0;              // no pump: accept-hold rails inert
assign hold_cool  = 1'b0;
assign ref_cool   = 1'b0;              // no pump: no AREF tRFC cool-down (4-state safety; 2-state elides the gap)
wire _unused_pend_v = &{1'b0, mem_pend};
assign srl_trig   = 1'b0;              // no pump: victim watch inert
assign srl_got    = 32'd0;
assign srl_cnt    = 32'd0;
// vendor models drive private point-to-point nets (single driver;
// the model's internal z-drive resolves to 0 when deselected) which
// merge into rd_mem - no OE rails exist on these models, so the
// oracle sees tied-off chk bits for this arm.
wire [15:0] nor_q;
wire [31:0] vend_sd_dq;
assign rd_mem     = vend_sd_dq | {16'h0000, nor_q};
assign mem_oe_chk = 2'b00;
// no OE rail exists on the vendor models (see rd_mem comment above): tie
// the tick 1 so blit_fetch's phase-alignment hold is a pure pass-through
// (cap_data = i_D unconditionally), i.e. today's CAS_LAT-timed behavior.
assign blit_rd_bus_oe = 1'b1;
// no pump on this arm: the save-state copy engine's SDRAM leg is inert
assign ss_pump_rdata = 32'd0;
assign ss_pump_rvld  = 1'b0;
assign ss_eng_idle   = 1'b0;
wire _unused_ssown = &{1'b0, ss_own, ss_mem_ereq, ss_mem_ewr, ss_mem_req,
                       ss_mem_wr, ss_mem_de, ss_mem_eaddr, ss_mem_addr,
                       ss_mem_len, ss_mem_wdata, 1'b0};
MX29LV320E #(
    .Init_File(ROM_FILE)
) u_u4_nor (
    .A       (A[21:1]),               // word address (device A0 = CPU A1)
    .Q       (nor_q),                 // read data -> rd_mem merge
    .Q_in    (D_O[15:0]),             // write data view (patch: no inout readback)
    .CE_B    (CS0_n),
    .WE_B    (WE_n[1] & WE_n[0]),      // word write strobe (D15-D0 lanes)
    .OE_B    (RD_n),
    .BYTE_B  (1'b1),                  // word mode (x16)
    .RESET_B (i_POR_n),
    .RYBY_B  (),
    .WP_B    (1'b1)
);

//==================================================================
//  U1 - work-RAM SDRAM (Micron MT48LC2M32B2, 8 MB)
//       area 3 / CS3, 32-bit
//==================================================================
//  While the blitter fetch unit holds the bus grant (BACK_n low, SH-3 pins
//  released per fig 10.41), it drives U1's command/address pins in place of
//  the CPU - the sim equivalent of the PCB's tristate handover.
mt48lc2m32b2 u_u1_sdram (
    .Dq   (vend_sd_dq),               // read data -> rd_mem merge
    .Dq_in(D_O),                      // write data view (patch: no inout readback)
    .Addr (blit_own ? bf_A[12:2]  : A[12:2]),
    .Ba   (blit_own ? bf_A[14:13] : A[14:13]),
    .Clk  (CKIO),
    .Cke  (CKE),
    .Cs_n (blit_own ? bf_CS_n     : CS3_n),
    .Ras_n(blit_own ? bf_RAS_n    : RAS3L_n),
    .Cas_n(blit_own ? bf_CAS_n    : CASL_n),
    .We_n (blit_own ? bf_WE       : RD_WR),
    .Dqm  (blit_own ? bf_DQM      : WE_n)
);

// no memory subsystem to wait for; MiSTer-facing pins parked inactive
assign pump_init_done = 1'b1;
assign o_IOCTL_WAIT   = 1'b0;
assign ee_hw_we       = 1'b0;          // no ioctl decoder in this arm
assign ee_hw_addr     = 8'd0;
assign ee_hw_data     = 16'd0;
assign o_SDRAM_A      = 13'd0;
assign o_SDRAM_BA     = 2'd0;
assign o_SDRAM_nCS    = 1'b1;
assign o_SDRAM_nRAS   = 1'b1;
assign o_SDRAM_nCAS   = 1'b1;
assign o_SDRAM_nWE    = 1'b1;
assign o_SDRAM_DQM    = 2'b11;
assign o_SDRAM_CKE    = 1'b0;
assign o_SDRAM_DQ_O   = 16'h0000;
assign o_SDRAM_DQ_OE  = 1'b0;
wire _unused_vendor = &{1'b0, i_IOCTL_DOWNLOAD, i_IOCTL_WR, i_IOCTL_ADDR,
                        i_IOCTL_DATA, i_IOCTL_INDEX, i_SDRAM_DQ_I,
                        sb_req, sb_wr, sb_addr, sb_size, sb_burst,
                        mem_len, mem_saddr, mem_wstrb, mem_de, mem_wdata,
                        bf_mem_req, bf_mem_addr, bf_mem_len, bf_mem_de,
                        i_DBG_PANEL, i_REF_PACE, 1'b0};

`else  // MISTER_SDRAM
//==================================================================
//  MiSTer variant: CV1k_sdram (controller #1, CKIO-single-clock redesign)
//  + 128 MB dual-chip SDRAM module replace BOTH U4 (NOR served from the
//  SDRAM window, rows 0x1000-0x17FF of chip0 bank0) and U1.  The
//  controller is a pure Transaction-Port consumer - SH-3 o_MEM_* and
//  blit_fetch o_MEM_* rails in, FWFT read head parked on the D bus out;
//  it never decodes the SH-3 pin protocol (the grid pin mux that fed the
//  pump is retired).  See CV1k_sdram.sv and docs/sdram_experiments.md.
//  H7b.1: the chip model (models/mister_128mb.sv) lives in the TB/wrapper
//  on the o_SDRAM_* pins; the pad tristate is owned there (split-DQ).
//==================================================================
wire [31:0] pump_g_rdata;
wire        pump_g_oe;
wire        pump_eng_idle;
wire [15:0] pump_n_rdata;
wire        pump_n_oe;
wire        pump_ioctl_wait;

// H7b.4 ioctl decoder nets (decoder <-> pump / DDRAM mux)
wire        ic_nor_download, ic_nor_wr;
wire [26:0] ic_nor_addr;
wire [15:0] ic_nor_data;                     // WIDE=1: one halfword per strobe
wire        ic_ddr_own, ic_ddr_we;
wire [28:0] ic_ddr_addr;
wire [63:0] ic_ddr_din;
wire [7:0]  ic_ddr_be;
wire [27:0] ic_dbg_cnt;                      // H8t: decoder byte counter
// H8t: with the emu's download reset mask, a cold-start download begins
// WHILE the pump runs its JEDEC init (INITRST releases on the download's
// rise) - hold the HPS off until the pump is ready so the first window
// bytes can never race the init sequence (init is self-contained, ~us).
// BOARD #21 LESSON - the hold applies ONLY WHILE A DOWNLOAD IS IN
// FLIGHT: an unconditional ~init_done term deadlocked the whole core
// (main holds framework RESET until its startup FINISHES - which
// INCLUDES the ROM upload; the mask keeps INITRST asserted while
// RESET is high with no download; the pump therefore never inits; and
// main will not START a transfer while ioctl_wait is high - circular
// wait, OSD dead, video free-running).  Gated on the download, the
// term is silent until main opens the transfer, and the transfer's own
// rise releases INITRST -> pump inits under WAIT -> stream flows.
wire        ic_wait_raw;
assign o_IOCTL_WAIT = ic_wait_raw | (i_IOCTL_DOWNLOAD & ~pump_init_done);

//------------------------------------------------------------------
// H8t ioctl INGRESS REGISTER (board #20: the download decoder's
// routing decision - 16-bit index compare + 28-bit counter window +
// region compares - raced the ONE-CYCLE ioctl_wr strobe combination-
// ally, in a domain fitted at -5 ns-class accepted negative slack.
// The LOAD-page census (a 4-bit cone on the same nets) read GOLDEN
// while the decoder routed ZERO bytes (L3=0, empty BRAM, reset-
// vector death) - on three different fits, never in sim.  Rule now:
// NOTHING deeper than a plain register capture sits on the strobe
// cycle.  This bank latches the raw pins; the decoder and the boot-
// BRAM raw tap consume the REGISTERED copy one cycle later, so their
// whole decode cone gets a full period and placement independence.
// The census (dlf_*/fdl_*) deliberately STAYS on the raw pins - it
// is the transport oracle that bracketed this bug.  +1 i_CLK of
// download latency, invisible at HPS byte pacing; o_WAIT/o_HOLD
// semantics unchanged (the decoder's world is just one cycle late,
// consistently - its own dl-edge reset, flush and hold all key on
// the delayed copy).
//------------------------------------------------------------------
reg        sk_v  = 1'b0;                     // registered WR beat
reg        sk_dl = 1'b0;                     // registered download level
reg [15:0] sk_d  = 16'd0;                    // WIDE=1: {odd,even} byte pair
reg [15:0] sk_x  = 16'd0;
always @(posedge i_CLK) begin
    sk_v  <= i_IOCTL_DOWNLOAD && i_IOCTL_WR;
    sk_dl <= i_IOCTL_DOWNLOAD;
    sk_d  <= i_IOCTL_DATA;
    sk_x  <= i_IOCTL_INDEX;
end

// While the save-state copy engine owns the pump's CPU port (ss_own) the
// HS3 units are hidden from the pump, so every serve the pump produces
// belongs to the ENGINE, not to the CPU: it must not reach the board read
// bus (the parked routine is served by the agent's own overlay) and it must
// not be counted by the at-most-one-driver oracle.  ss_own is low outside a
// save/restore copy, so this is a no-op for every other run.
assign rd_mem     = ss_own ? 32'd0
                  : (({32{pump_g_oe}} & pump_g_rdata)               // CS3 read beats
                  |  {16'h0000, ({16{pump_n_oe}} & pump_n_rdata)}); // CS0 (NOR) reads
assign mem_oe_chk = ss_own ? 2'b00 : {pump_g_oe, pump_n_oe};
assign ss_pump_rdata = pump_g_rdata;
assign ss_pump_rvld  = pump_g_oe;
assign ss_eng_idle   = pump_eng_idle;
// the real served-word tick for blit_fetch's phase-alignment hold (round-
// 2a fix): CV1k_sdram's o_G_RDATA_OE, a raw i_CLK single-edge pulse not
// phase-locked to i_CKIO_PCEN - see blit_fetch.sv section B.
assign blit_rd_bus_oe = pump_g_oe && !ss_own;
`ifndef CV1K_BRINGUP
wire _unused_h8t = &{1'b0, ic_dbg_cnt, 1'b0};
`else
// (H8 boot BRAM RETIRED 2026-07-30: the 64 KiB CS0 override + the CS0
// Boot knob served their bring-up purpose - the SDRAM NOR window is
// overnight-proven on the diag core, and every arm now boots the
// mainline pump path above.  bw0/bw1 below tap the decoder's NOR-window
// strobes directly, so the L2 boot-head forensic survives the removal.)
//------------------------------------------------------------------
// H8s download forensics (board #19: ibara's CPU never left the reset
// vector - a BRAM-served region - while the same path boots diag
// perfectly.  The difference between the two is the 159 MB download,
// so the LOAD panel page shows what the board actually received;
// every value below has a precomputed golden, and each mismatch class
// names a different failure: short count = stream truncated/wedged,
// bad sum + good count = data corrupted in transport, bad boot head
// with both good = in-core tap/decode bug, all good = the boot image
// is fine and the fault is downstream (SDRAM NOR content or eye).
//
// Session framing: accumulators clear on a download rise that follows
// >= ~0.65 s of ioctl silence (a NEW load; multi-<rom> MRA parts gap
// only ms) - so one gold covers ALL parts of an MRA and OSD resets
// never wipe the evidence.  The clear-edge beat is counted (the old
// raw-tap coincident-first-WR lesson).  Everything is i_CLK domain; the 10 ms
// vs_tmr rollover snapshots one coherent payload for the blit-domain
// toggle handshake (same discipline as vs_addr/vs_txn).
//------------------------------------------------------------------
reg  [27:0] fdl_cnt = 28'd0;                 // stream BYTES (2/strobe), all indices
reg  [31:0] fdl_sum = 32'd0;                 // additive byte checksum
reg  [15:0] fdl_idx = 16'd0;                 // index census (bit15 = >=16)
reg  [15:0] fdl_oth = 16'd0;                 // strobes with index not 0/4/5
reg  [22:0] fnr_cnt = 23'd0;                 // NOR-window bytes (2/halfword beat)
reg  [15:0] bw0 = 16'd0, bw1 = 16'd0;        // NOR-window words 0/1 (boot head)
reg  [26:0] fdl_age  = {27{1'b1}};           // ioctl silence age (saturating)
reg         fdl_dl_d = 1'b0, fdl_seen = 1'b0;
wire        fdl_wr  = i_IOCTL_DOWNLOAD && i_IOCTL_WR;
wire        fdl_clr = i_IOCTL_DOWNLOAD && !fdl_dl_d
                   && (fdl_age[26] || !fdl_seen);
wire [3:0]  fdl_bit = i_IOCTL_INDEX[3:0];
wire        fdl_hi  = |i_IOCTL_INDEX[15:4];
wire        fdl_unk = (i_IOCTL_INDEX != 16'd0) && (i_IOCTL_INDEX != 16'd4)
                   && (i_IOCTL_INDEX != 16'd5);
always @(posedge i_CLK) begin
    fdl_dl_d <= i_IOCTL_DOWNLOAD;
    if (i_IOCTL_DOWNLOAD)   fdl_age <= 27'd0;
    else if (!(&fdl_age))   fdl_age <= fdl_age + 27'd1;
    if (fdl_clr) begin
        fdl_seen <= 1'b1;
        // WIDE=1: a strobe is two bytes - count and sum BOTH, so the
        // per-image goldens (byte count / additive byte checksum) carry
        // over unchanged from the byte-stream era
        fdl_cnt  <= fdl_wr ? 28'd2 : 28'd0;
        fdl_sum  <= fdl_wr ? ({24'd0, i_IOCTL_DATA[7:0]}
                            + {24'd0, i_IOCTL_DATA[15:8]}) : 32'd0;
        fdl_idx  <= fdl_wr ? (16'd1 << (fdl_hi ? 4'd15 : fdl_bit)) : 16'd0;
        fdl_oth  <= (fdl_wr && fdl_unk) ? 16'd1 : 16'd0;
        fnr_cnt  <= 23'd0;
        bw0      <= 16'd0;
        bw1      <= 16'd0;
    end
    else begin
        if (fdl_wr) begin
            fdl_cnt <= fdl_cnt + 28'd2;
            fdl_sum <= fdl_sum + {24'd0, i_IOCTL_DATA[7:0]}
                               + {24'd0, i_IOCTL_DATA[15:8]};
            fdl_idx <= fdl_idx | (16'd1 << (fdl_hi ? 4'd15 : fdl_bit));
            if (fdl_unk) fdl_oth <= fdl_oth + 16'd1;
        end
        if (ic_nor_wr) fnr_cnt <= fnr_cnt + 23'd2;
        if (ic_nor_wr && (ic_nor_addr[26:1] == 26'd0)) bw0 <= ic_nor_data;
        if (ic_nor_wr && (ic_nor_addr[26:1] == 26'd1)) bw1 <= ic_nor_data;
    end
end
// 10 ms coherent snapshot, carried by the existing vs_tgl handshake
reg [31:0] vf_cnt = 32'd0, vf_sum = 32'd0, vf_bw  = 32'd0;
reg [31:0] vf_nrw = 32'd0, vf_idx = 32'd0, vf_dcn = 32'd0;
always @(posedge i_CLK) if (i_CEN && (&vs_tmr)) begin
    vf_cnt <= {4'd0, fdl_cnt};
    vf_sum <= fdl_sum;
    vf_bw  <= {bw0, bw1};
    vf_nrw <= {9'd0, fnr_cnt};
    vf_idx <= {fdl_idx, fdl_oth};
    vf_dcn <= {4'd0, ic_dbg_cnt};            // H8t: decoder-internal counter
end
`endif

CV1k_sdram u_pump (
    .i_CLK        (i_CLK),
    .i_RST_n      (i_EMU_INITRST_n),         // memory subsystem resets on HARD only
    // CPU manual reset flushes queues/FIFOs (consumer rule R10); the
    // download RESETM hold rides the same rail, so the loader owns the
    // array with the CPU-side queues provably empty
    .i_CPU_RST_n  (i_RST_n),
    // SH-3 Transaction Port (same c102 domain, no CDC).  While the
    // save-state copy engine owns the port (ss_own, only ever while the
    // SH-3 is parked in the agent's window) its injected units replace the
    // CPU's - the parked routine needs no pump, the agent's overlay serves
    // its window reads and the pump already drops its window writes.  The
    // engine mints only ordinary CS3 read/write units, so nothing about the
    // qualified CL3/BL2 schedule changes.
    .i_MEM_REQ    (ss_own ? ss_mem_req   : sb_req),
    .i_MEM_WR     (ss_own ? ss_mem_wr    : sb_wr),
    .i_MEM_ADDR   (ss_own ? ss_mem_addr  : sb_addr),
    .i_MEM_EREQ   (ss_own ? ss_mem_ereq  : mem_ereq),
    .i_MEM_EADDR  (ss_own ? ss_mem_eaddr : mem_eaddr),
    .i_MEM_EWR    (ss_own ? ss_mem_ewr   : mem_ewr),
    .i_MEM_LEN    (ss_own ? ss_mem_len   : mem_len),
    .i_MEM_BURST  (ss_own ? 1'b0         : sb_burst),
    .i_MEM_SADDR  (ss_own ? 1'b0         : mem_saddr),
    .i_MEM_WSTRB  (ss_own ? 4'hF         : mem_wstrb),
    .i_MEM_DE     (ss_own ? ss_mem_de    : mem_de),
    .i_MEM_WDATA  (ss_own ? ss_mem_wdata : mem_wdata),
    // blit_fetch Transaction Port + the grant its unit is serviced under
    .i_BF_REQ     (bf_mem_req),
    .i_BF_ADDR    (bf_mem_addr),
    .i_BF_LEN     (bf_mem_len),
    .i_BF_DE      (bf_mem_de),
    .i_BACK_n     (BACK_n),
    .i_BLIT_BREQ_n(blit_breq_n),
    .o_MNT_BREQ_n (mnt_breq_n),
    .o_MNT_OWN    (mnt_own),
    .o_REF_COOL   (ref_cool),
    .i_MEM_PEND   (mem_pend),
    .o_MEM_HOLD   (mem_hold),
    .o_HOLD_COOL  (hold_cool),
    .i_REF_PACE   (i_REF_PACE),
    .o_SRL_TRIG   (srl_trig),
    .o_SRL_GOT    (srl_got),
    .o_SRL_CNT    (srl_cnt),
    // the BSC's own CBR refresh, pin-decoded (port-silent spec-R2 event;
    // REF = RAS+CAS low, WE high on the CS3 grid while the CPU owns the
    // bus) - controller #1's piggyback refresh window
    .i_SS_OWN     (ss_own),
    .i_CBR        (CKIO_PCEN & BUS_OE & BACK_n & ~CS3_n & ~RAS3L_n
                   & ~CASL_n & RD_WR),
    // read serve faces (FWFT read head; merged into rd_mem above)
    .o_G_RDATA    (pump_g_rdata),
    .o_G_RDATA_OE (pump_g_oe),
    .o_N_RDATA    (pump_n_rdata),
    .o_N_RDATA_OE (pump_n_oe),
    .o_ENG_IDLE   (pump_eng_idle),
    // HPS ioctl u4 sub-stream, rebased to 0 by the CV1k_ioctl decoder
    // below - now a FIFO + open-row burst writer (o_LD_WAIT only ever
    // asserts near FIFO-full, never at HPS byte pace)
    .i_LD_DOWNLOAD (ic_nor_download),
    .i_LD_WR       (ic_nor_wr),
    .i_LD_ADDR     (ic_nor_addr),
    .i_LD_DATA     (ic_nor_data),
    .o_LD_WAIT     (pump_ioctl_wait),
    .o_LD_BUSY     (ld_busy),
    // status
    .o_INIT_DONE  (pump_init_done),
    // module pins (pad tristate + SDRAM_CLK live in the wrapper/TB)
    .o_S_A(o_SDRAM_A), .o_S_BA(o_SDRAM_BA), .o_S_nCS(o_SDRAM_nCS),
    .o_S_nRAS(o_SDRAM_nRAS), .o_S_nCAS(o_SDRAM_nCAS), .o_S_nWE(o_SDRAM_nWE),
    .o_S_DQM(o_SDRAM_DQM), .o_S_CKE(o_SDRAM_CKE),
    .o_S_DQ_O(o_SDRAM_DQ_O), .o_S_DQ_OE(o_SDRAM_DQ_OE), .i_S_DQ_I(i_SDRAM_DQ_I)
);

// retired with the pump: the grid pin mux (blit_own ? bf_* : BSC pins)
// into i_G_*, the CS0 pin face (i_N_*), the ORD/BACK window taps, the
// i_BF_SB_* announce feed, the dl_hold grid mask, and the capture-select
// knobs.  The pin-true bf_*/BSC nets remain for the vendor arm and the
// bring-up taps below.
wire _unused_ctrl1 = &{1'b0, sb_size, CKE, bf_A, bf_CS_n, bf_RAS_n,
                       bf_CAS_n, bf_WE, bf_DQM, 1'b0};

//==================================================================
//  H7b.4 - ioctl download decoder: splits the one MRA stream on its own
//  byte counter (ioctl_addr wraps at 128 MiB) into the pump's NOR window
//  (u4 x2, rebased to 0) and DDR3 (NAND u2 + YMZ slots) through the
//  8-byte packer.  The DDRAM face is muxed to the packer while
//  o_DDR_OWN; the core is held in reset the whole time (dl_hold above),
//  so the harness never contends.  See CV1k_ioctl.sv for the layout.
//==================================================================
CV1k_ioctl #(
    .NAND_BASE_W (DDR3_NAND_BASE_W),
    .U23_BASE_W  (DDR3_U23_BASE_W),
    .U24_BASE_W  (DDR3_U24_BASE_W)
) u_ioctl (
    .i_CLK          (i_CLK),
    .i_RST_n        (i_EMU_INITRST_n),
    // H8t: the decoder consumes the INGRESS-REGISTERED stream (sk_*) -
    // its full decode cone now launches from registers, one cycle
    // behind the strobe (see the bank above for the board-#20 story)
    .i_DOWNLOAD     (sk_dl),
    .i_WR           (sk_v),
    .i_ADDR         (i_IOCTL_ADDR),
    .i_DATA         (sk_d),
    .i_INDEX        (sk_x),
    .o_WAIT         (ic_wait_raw),
    .o_HOLD         (ioctl_hold),
    .o_DBG_CNT      (ic_dbg_cnt),
    .o_NOR_DOWNLOAD (ic_nor_download),
    .o_NOR_WR       (ic_nor_wr),
    .o_NOR_ADDR     (ic_nor_addr),
    .o_NOR_DATA     (ic_nor_data),
    .i_NOR_WAIT     (pump_ioctl_wait),
    .o_EE_WR        (ee_hw_we),
    .o_EE_ADDR      (ee_hw_addr),
    .o_EE_DATA      (ee_hw_data),
    .i_CLK_DDR      (blit_clk),
    .o_DDR_OWN      (ic_ddr_own),
    .o_DDR_WE       (ic_ddr_we),
    .o_DDR_ADDR     (ic_ddr_addr),
    .o_DDR_DIN      (ic_ddr_din),
    .o_DDR_BE       (ic_ddr_be),
    .i_DDR_BUSY     (i_DDRAM_BUSY)
);
`endif // MISTER_SDRAM

//==================================================================
//  U13 - EPM7032 address-decoder CPLD
//        Decodes the CS4 window [0x10000000,0x14000000) by {A23,A22}
//        into U2 NAND / YMZ770 / RTC-9701, and passes CS6 to the
//        blitter. Runs in the single i_CLK domain via CKIO_PCEN (no
//        derived clocks).
//==================================================================
CV1k_cpld u_u13_cpld (
    .i_CLK        (i_CLK),
    .i_CKIO_PCEN  (CKIO_PCEN),
    .i_RST_n      (sys_rst_n),
    .i_CS4_n      (CS4_n),
    .i_CS5_n      (CS5_n),
    .i_CS6_n      (CS6_n),
    .i_RD_n       (RD_n),
    .i_WE_n       (WE_n[0]),           // SH-3 WE0 pin (low byte lane)
    .i_A_HI       ({A[23], A[22]}),    // region select
    .i_A_LO       ({A[1],  A[0]}),     // operation / U2 CLE,ALE
    .i_A2         (A[2]),
    .i_D          (D_O[3:0]),          // SH-3 write-data view of the nibble
    .o_D          (cpld_D),
    .o_D_OE       (cpld_D_OE),
    .o_U2_CE_n    (u2_ce_n),
    .o_U2_RE_n    (u2_re_n),
    .o_U2_WE_n    (u2_we_n),
    .o_AUDIO_CS_n (ymz_cs_n),
    .o_AUDIO_RESET(ymz_audio_rst),
    .i_EEPROM_DO  (ee_do),             // <- CV1k_rtc9701 (read as {1,1,1,DO})
    .i_EEPROM_TIRQ(1'b0),
    .o_EEPROM_DI  (ee_di), .o_EEPROM_CLK(ee_sclk), .o_EEPROM_CE(ee_ce),
    .o_EEPROM_FOE (),
    .i_AUDIO_PLAY (1'b1),
    .o_BLITTER_n  (blit_n),            // -> blitter register file (CS6)
    .o_SH3_WAIT   (),
    .o_GLOBAL_CLR (),
    .o_DEVICE_READY(),
    .i_SS_WE      (cl_ss_we),
    .i_SS_WDATA   (per_wdata[5:0]),
    .o_SS_RDATA   (cl_ss_rdata)
);

//==================================================================
//  U14 - RTC-9701 serial RTC + 4 kbit EEPROM.  The serial pins are
//        U13's; the 32.768 kHz crystal level and the host clock's
//        update toggle are asynchronous, so both are 2-FF synced.
//==================================================================
reg [2:0] rtc_x2_s;
always @(posedge i_CLK or negedge sys_rst_n)
    if (!sys_rst_n) rtc_x2_s <= 3'b000;
    else            rtc_x2_s <= {rtc_x2_s[1:0], i_EXTAL2};
wire rtc_tick = rtc_x2_s[1] & ~rtc_x2_s[2];

reg [2:0] rtc_set_s;
always @(posedge i_CLK or negedge sys_rst_n)
    if (!sys_rst_n) rtc_set_s <= 3'b000;
    else            rtc_set_s <= {rtc_set_s[1:0], i_RTC[64]};
wire rtc_set = rtc_set_s[2] ^ rtc_set_s[1];

CV1k_rtc9701 u_u14_rtc (
    .i_CLK       (i_CLK),
    .i_RST_n     (sys_rst_n),
    .i_CKIO_PCEN (CKIO_PCEN),
    .i_CE        (ee_ce),
    .i_SCLK      (ee_sclk),
    .i_DI        (ee_di),
    .o_DO        (ee_do),
    .i_TICK      (rtc_tick),
    .i_SET       (rtc_set),
    .i_SET_BCD   (i_RTC[55:0]),
    .i_HW_WE     (ee_hw_we),
    .i_HW_ADDR   (ee_hw_addr),
    .i_HW_DATA   (ee_hw_data),
    .i_HR_ADDR   (ee_hr_addr),
    .o_HR_DATA   (ee_hr_data),
    .o_DIRTY     (ee_dirty)
);

wire _unused_rtc = &{1'b0, i_RTC[63:56], 1'b0};

//==================================================================
//  U2 - graphics / asset NAND flash (Samsung K9F1G08U0M). Uses the
//       Micron MT29F1G08 behavioural model, ID-patched to EC/F1 and
//       model patched for Verilator 5 (see models/MT29F1G08ABAFA). x8 on D[7:0];
//       CLE=A0, ALE=A1; CE/RE/WE from U13; R/B -> PTE5.
//
//  Array contents (mutually exclusive, selected by build_sim.sh):
//    +define+NAND_ONDEMAND  BIN_FILE = the raw 128 MB dump, read a page at a
//                           time off disk on first touch. Whole device, no
//                           preprocessing, RAM grows only with pages used.
//    +define+NAND_INIT      INIT_FILE = a $readmemh image (scripts/make_nand_init.py).
//                           Bounded by the model's NUM_ROW; boot slice only.
//==================================================================
`ifdef NO_NAND
assign nand_rb_n = 1'b1;                // +define+NO_NAND: omit U2 (R/B tied ready) - compare boot paths
assign rd_nand     = 8'h00;
assign nand_oe_chk = 1'b0;
`elsif CV1K_NAND
//==================================================================
//  MiSTer harness-served NAND (+define+CV1K_NAND): the physical U2
//  chip is replaced by CV1k_nand, which serves the DDR3-resident U2
//  image through the SHARED CV1k_ddr3_harness below (H7b.2: it is the
//  nd client of the one full-stack arbiter).  The SH-3/CPLD side is
//  wired bit-identically to the vendor model (CLE=A0, ALE=A1, CE/RE/WE
//  from U13, DQ on D[7:0], R/B -> PTE5).  Controller-#1 redesign
//  (2026-07-27): the frontend lives in the c102 domain - its CPU-
//  facing strobes ARE c102 signals, and with c102/c153 now decoupled
//  the old direct 153.6 sampling was a CDC violation.  The page-fill
//  bridge to the c153 harness client (toggle-handshake request, 128x64
//  gray-FIFO return) is INSIDE CV1k_nand.  Image base = the H7b DDR3
//  byte map: NAND u2 at byte 0x3440_0000 = word 0x0688_0000.
//==================================================================
wire [7:0]  nd_dq_o;
wire        nd_dq_oe;
assign rd_nand     = {8{nd_dq_oe}} & nd_dq_o;   // U2 read byte -> cpu_rd_bus merge
assign nand_oe_chk = nd_dq_oe;

wire        ndh_req, ndh_rdy, ndh_dvld;         // c153 side (harness client)
wire [28:0] ndh_addr;
wire [10:0] ndh_len;
wire [63:0] ndh_data;
wire        ndh_we, ndh_wack;                   // posted-write face
wire [63:0] ndh_wdata;

CV1k_nand #(.NAND_BASE_W(DDR3_NAND_BASE_W)) u_u2_nand (
    .i_CLK    (i_CLK),                  // c102: same domain as the CPU strobes
    .i_RST_n  (sys_rst_n),
    .i_Dq     (D_O[7:0]),               // SH-3 write-data view (cmd/addr in)
    .o_Dq     (nd_dq_o),
    .o_Dq_oe  (nd_dq_oe),
    .i_Cle    (A[0]),                   // CLE
    .i_Ale    (A[1]),                   // ALE
    .i_Ce_n   (u2_ce_n),                // CE#  (from U13)
    .i_We_n   (u2_we_n),                // WE#
    .i_Re_n   (u2_re_n),                // RE#
    .i_Wp_n   (1'b1),                   // WP# off
    .o_Rb_n   (nand_rb_n),              // R/B# -> PTE5
    .i_CLK_DDR  (blit_clk),             // c153 harness-client face
    .i_RST_DDR_n(blit_srst_n),
    .o_nd_req (ndh_req), .o_nd_addr(ndh_addr), .o_nd_len(ndh_len),
    .i_nd_rdy (ndh_rdy), .i_nd_dvld(ndh_dvld), .i_nd_data(ndh_data),
    .o_nd_we  (ndh_we),  .o_nd_wdata(ndh_wdata), .i_nd_wack(ndh_wack),
    .o_DIRTY  (nd_dirty),               // -> CV1k_nvram save request
    .i_ss_addr(per_addr), .o_ss_rdata(nd_ss_rdata),
    .i_ss_we  (nd_ss_we), .i_ss_wdata(per_wdata), .o_ss_safe(nd_ss_safe)
);
`else
`ifdef NAND_ONDEMAND
localparam NAND_BIN_FILE  = "roms/ibara/u2";                        // pristine dump, never written
localparam NAND_INIT_FILE = "";
`else
// $readmemh must not be handed more lines than the model's NUM_ROW array:
//   FullMem      -> all 65536 rows  (correct, but Verilator is very slow on it)
//   sparse (dflt)-> first NAND_ROWS rows (boot slice; see scripts/make_nand_init.py)
localparam NAND_BIN_FILE  = "";
`ifdef FullMem
localparam NAND_INIT_FILE = "roms/ibara_patched/ibara_u2.8.init";
`else
localparam NAND_INIT_FILE = "roms/ibara_patched/ibara_u2_boot.8.init";
`endif
`endif

wire [7:0] vend_nd_dq;                 // private point-to-point net (model
assign rd_nand     = vend_nd_dq;       //   z-drive resolves 0 when deselected)
assign nand_oe_chk = 1'b0;             // no OE rail on the vendor model
nand_model #(
    .INIT_FILE(NAND_INIT_FILE),
    .BIN_FILE (NAND_BIN_FILE)
) u_u2_nand (
    .Lock     (1'b0),
    .Dq_Io    (vend_nd_dq),            // NAND read byte -> rd_nand merge
    .Dq_Io_in (D_O[7:0]),              // write-data view (SH-3 drives cmd/addr)
    .Cle      (A[0]),                  // command latch enable
    .Ale      (A[1]),                  // address latch enable
    .Clk_We_n (u2_we_n),               // write enable (active low)
    .Wr_Re_n  (u2_re_n),               // read enable  (active low)
    .Ce_n     (u2_ce_n),               // chip enable  (from U13, 0x10C00003 d0)
    .Wp_n     (1'b1),                  // write protect off
    .Rb_n     (nand_rb_n)              // ready/busy -> PTE5
);
`endif

`ifndef CV1K_NAND
// no CV1k_nand in this arm (vendor chip model / NO_NAND): the device has
// no snapshot face, so the agent's peripheral image carries zeros for it
// and its restore writes go nowhere (docs/stateagent_peripheral_state.md)
assign      nd_ss_rdata = 32'd0;
assign      nd_ss_safe  = 1'b1;
// no CV1k_nand in this arm (vendor chip model / NO_NAND): the shared
// harness's NAND client idles
wire        ndh_req  = 1'b0;
wire [28:0] ndh_addr = 29'd0;
wire [10:0] ndh_len  = 11'd0;
wire        ndh_we   = 1'b0;
wire [63:0] ndh_wdata = 64'd0;
wire        ndh_rdy, ndh_dvld, ndh_wack;
wire [63:0] ndh_data;
assign      nd_dirty = 1'b0;
wire _unused_nd = &{1'b0, ndh_rdy, ndh_dvld, ndh_data, ndh_wack, 1'b0};
`endif

//==================================================================
//  Blitter core (sim/CV1k_blit/blit_top.sv) [H0-H6 frozen; H7 refactor]
//  regs + fetch + gov + draw + video + IRQ shapers behind one boundary.
//  H7b.2: the FULL DDR3 stack is in-system - blit_top's beat channels
//  feed blit_batch (K=8-objline trains), blit_video prefetches line
//  trains (PREFETCH=1), and ONE shared CV1k_ddr3_harness arbitrates
//  video > batch > NAND onto the MiSTer DDRAM face.  The whole stack
//  runs in the 153.6 MHz blit domain on blit_pcen3 (the tb_h7-proven
//  configuration).  Board glue here: CS6 tristate drive (above) and
//  the U1 command-pin mux during fetch tenures (blit_own, above).
//
//  CDC audit (c102 merge 2026-07-26): the whole CPU-facing surface is
//  now SINGLE-DOMAIN - CS6 strobes/addr/data, BREQ_n/BACK_n, bf_*/
//  o_MEM_*, D bus fetch data, IRQ1_n/IRQ2_n all live on i_CLK @
//  CKIO_PCEN with the SH-3.  The H7b.2 pcen3 crossing class (and its
//  checker) is retired.  Remaining crossings are INSIDE blit_top
//  (dual-clock attribute FIFO, dual-clock line store, exec/steal/busy
//  syncs - see its CDC block) plus, at this level: the blit beat
//  channels/dsc sideband/o_steal (VRAM domain, same 153.6 as u_batch/
//  u_harness - no crossing), CPLD u2 strobes + D_O[7:0] into CV1k_nand
//  (unchanged: edge-detects CKIO-rate strobes at 153.6), and the
//  overlay's forensics counters (quasi-static, ovl_m-class).  The
//  STATUS busy draw-floor term is now a 2-FF synced level inside
//  blit_top (the old mid-grid SDC note is moot).
//==================================================================
reg          irq1_en   = 1'b1;         // +noirq1 A/B knob (sim-only plusarg)
reg          irq2_en   = 1'b1;         // +noirq2: hold vblank IRQ2 off so a
                                       // parked game never wakes (+blitreplay)
`ifndef SYNTHESIS
initial if ($test$plusargs("noirq1")) irq1_en = 1'b0;
initial if ($test$plusargs("noirq2")) irq2_en = 1'b0;
`endif

// H8i/H8j bring-up taps (see the blitter vitals panel below)
wire         bl_exec, bl_opush;
wire [15:0]  bl_oword;
wire [28:0]  bl_list;
wire         bl_skidw, bl_wfault;        // H8l fetch taps
wire         bl_busy_w;                  // H8p: STATUS.ready complement
wire [31:0]  bl_late;                    // R4: {late events, late c153 cycles}

// color campaign Phase 1: reg 0x30/0x34, consumed by the DAC law below
wire [4:0]   blit_contrast;
wire [3:0]   blit_brightness;

// R10: live SCROLL_X/Y faces -> CV1k_rotscan's per-frame shadow latch
wire [15:0]  blit_scrx, blit_scry;

blit_top #(
    .PREFETCH    (1'b1)                // H7b.2: 1-hline line-train prefetch
) u_blit (
    .i_DSW_S2    (i_DSW_S2),           // DIP S2 (H7b.1: OSD-fed runtime input)
    .i_HS_OFS    (i_HS_OFS),           // H9b OSD picture-position trim
    .i_VS_OFS    (i_VS_OFS),
    .i_FLIP      (i_FLIP),             // R9 screen flip (scanout re-index)
    .i_CLK       (i_CLK),              // c102 merge: CKIO side in the CPU domain
    .i_CKIO_PCEN (CKIO_PCEN),          //   on HS3's own ckio_ph enable
    .i_RST_n     (sys_rst_n),
    .i_RST_VID_n (vid_rst_n),          // free-running sync generator (above)
    .i_CLK_VRAM  (blit_clk),           // draw/fill side stays 153.6 (DDR3 stack)
    .i_RST_VRAM_n(blit_srst_n),
    .i_RST_VID_VRAM_n(blit_vrst_n),

    // CS6 slave
    .i_CPU_CS_n  (blit_n),             // U13 o_BLITTER_n (= CS6_n)
    .i_CPU_RD_n  (RD_n),
    .i_CPU_WE_n  (WE_n),
    .i_CPU_RD_WR (RD_WR),
    .i_CPU_A     (A[6:2]),
    .i_CPU_D     (D_O),                // SH-3 write-data view
    .o_CPU_D     (blit_D),
    .o_CPU_D_OE  (blit_D_OE),

    // BREQ/BACK bus mastering (pin mux keyed on ~BACK_n, blit_own above).
    // The grant view is masked while the pump owns a maintenance steal -
    // the fetch's open-loop pin schedule must never start under a grant
    // that is not its own - and, since the CL3 respin, while an AREF's
    // tRFC cools (ref_cool): the fetch anchors its fixed capture
    // schedule at THIS grant observation, so delaying the view delays
    // the whole deadline coherently, and the pump's tRFC-held dispatch
    // can no longer squeeze the serve (report PHASE 0b #5).  ref_cool
    // can only FALL mid-tenure (no AREF class can launch during one).
    .o_BREQ_n    (blit_breq_n),
    .i_BACK_n    (BACK_n | mnt_own | ref_cool | hold_cool),
    .o_SDRAM_A     (bf_A),
    .o_SDRAM_CS_n  (bf_CS_n),
    .o_SDRAM_RAS_n (bf_RAS_n),
    .o_SDRAM_CAS_n (bf_CAS_n),
    .o_SDRAM_WE_n  (bf_WE),
    .o_SDRAM_DQM   (bf_DQM),
    .i_SDRAM_DQ    (blit_rd_bus),      // blitter read bus (memory serve face)
    .i_SDRAM_DQ_OE (blit_rd_bus_oe),   // served-word tick (round-2a fix)
    .o_MEM_REQ   (bf_mem_req),         // o_MEM_* transaction sideband (chunk
    .o_MEM_WR    (bf_mem_wr),          //   announce; feeds the pump predictor
    .o_MEM_ADDR  (bf_mem_addr),        //   until controller #1 lands)
    .o_MEM_LEN   (bf_mem_len),
    .o_MEM_DE    (bf_mem_de),

    // interrupts
    .i_IRQ1_EN   (irq1_en),
    .o_IRQ1_n    (pth_irq1_n),
    .o_IRQ2_n    (pth_irq2_n),

    // round 2a: the governor cost-table poke port is GONE (blit_gov is a
    // cycle-stepped twin, not a fitted formula - design doc SS E.2, "drop
    // the table port entirely").

    // VRAM beat channels -> blit_batch (H7b.2)
    .o_srd_req   (bv_srd_req),
    .o_srd_addr  (bv_srd_addr),
    .i_srd_data  (bv_srd_data),
    .o_drd_req   (bv_drd_req),
    .o_drd_addr  (bv_drd_addr),
    .i_drd_data  (bv_drd_data),
    .o_wr_req    (bv_wr_req),          // steal-gated inside blit_top
    .o_wr_addr   (bv_wr_addr),
    .o_wr_data   (bv_wr_data),
    .o_wr_mask   (bv_wr_mask),
    .i_wr_rdy    (bv_wr_rdy),
    .i_rd_vld    (bv_rd_vld),          // batch read-stall protocol
    .o_vrd_req   (),                   // beat-wise video channel idle
    .o_vrd_addr  (),                   //   (PREFETCH=1)
    .i_vrd_data  (64'd0),
    .o_lf_req    (lf_req),             // line-train client -> harness
    .o_lf_y      (lf_y),
    .o_lf_x0     (lf_x0),
    .i_lf_dvld   (lf_dvld),
    .i_lf_data   (lf_data),
    .o_steal     (blit_steal),
    .o_rq_v      (bv_rq_v),            // r4 raw request legs -> u_batch
    .o_rq_wr     (bv_rq_wr),
    .o_rq_blend  (bv_rq_blend),

    // H7 descriptor sideband -> blit_batch train formation (the TB
    // footprint checker taps the full set hierarchically)
    .o_dsc_vld   (dsc_vld),      .o_dsc_sx_lo (dsc_sx_lo),
    .o_dsc_sx_hi (),             .o_dsc_sy0   (dsc_sy0),
    .o_dsc_rows  (dsc_rows),     .o_dsc_npx   (dsc_npx),
    .o_dsc_dst0  (dsc_dst0),     .o_dsc_flipx (),
    .o_dsc_flipy (dsc_flipy),    .o_dsc_blend (dsc_blend),
    .o_dsc_strict(dsc_strict),   .o_dsc_px1   (dsc_px1),
    .o_dsc_wait  (dsc_wait),     .o_dsc_upl   (), .o_dsc_upl_addr (),
    .o_dsc_upl_dimx (), .o_dsc_upl_dimy (),

    // video timing + pixel stream (H7b.1: exported at the module boundary;
    // H7b.6: + the porch-split sync face and the 6.4 MHz dot CE)
    .o_hline     (o_HLINE),
    .o_vsync     (o_VSYNC),
    .o_px_de     (o_PX_DE),
    .o_px        (o_PX),
    .o_ce_pix    (o_CE_PIXEL),
    .o_hs        (o_VGA_HS),
    .o_vs        (o_VGA_VS),
    .o_hb        (o_VGA_HB),
    .o_vb        (o_VGA_VB),
    .o_contrast  (blit_contrast),    // color campaign Phase 1
    .o_brightness(blit_brightness),
    .o_scroll_x  (blit_scrx),        // R10 rotscan shadow tap
    .o_scroll_y  (blit_scry),

    // H8i bring-up taps -> the blitter pipeline vitals panel
    .o_dbg_exec  (bl_exec),
    .o_dbg_opush (bl_opush),
    .o_dbg_oword (bl_oword),
    .o_dbg_list  (bl_list),
    .o_dbg_skidw (bl_skidw),
    .o_dbg_wfault(bl_wfault),
    .i_SS_ADDR   (per_addr[2:0]),
    .o_SS_RDATA  (bl_ss_rdata),
    .i_SS_WE     (bl_ss_we),
    .i_SS_WDATA  (per_wdata),
    .o_dbg_busy  (bl_busy_w),
    .o_dbg_late  (bl_late)             // R4 gov-lateness meter -> LOAD row L7
);

//==================================================================
//  Train batcher (H7a step 3): strictly serial R/W trains exactly as
//  the DES charges, single-buffered pixel-lane staging, the whole
//  i_rd_vld read-stall protocol.  Replaces blit_vram_beh (H3) as the
//  beat-channel backend - the behavioral VRAM now lives only in the
//  H6 unit rigs.
//==================================================================
blit_batch u_batch (
    .i_CLK        (blit_clk),
    .i_RST_n      (blit_srst_n),
    .i_srd_req    (bv_srd_req),
    .i_srd_addr   (bv_srd_addr),
    .o_srd_data   (bv_srd_data),
    .i_drd_req    (bv_drd_req),
    .i_drd_addr   (bv_drd_addr),
    .o_drd_data   (bv_drd_data),
    .o_rd_vld     (bv_rd_vld),
    .i_wr_req     (bv_wr_req),
    .i_wr_addr    (bv_wr_addr),
    .i_wr_data    (bv_wr_data),
    .i_wr_mask    (bv_wr_mask),
    .o_wr_rdy     (bv_wr_rdy),
    .i_rq_v       (bv_rq_v),           // r4 raw request legs
    .i_rq_wr      (bv_rq_wr),
    .i_rq_blend   (bv_rq_blend),
    .i_steal      (blit_steal),
    .i_dsc_vld    (dsc_vld),
    .i_dsc_sx_lo  (dsc_sx_lo),
    .i_dsc_sy0    (dsc_sy0),
    .i_dsc_rows   (dsc_rows),
    .i_dsc_npx    (dsc_npx),
    .i_dsc_dst0   (dsc_dst0),
    .i_dsc_flipy  (dsc_flipy),
    .i_dsc_blend  (dsc_blend),
    .i_dsc_strict (dsc_strict),
    .i_dsc_px1    (dsc_px1),
    .i_dsc_wait   (dsc_wait),
    .o_prd_req    (prd_req),
    .o_prd_addr   (prd_addr),
    .o_prd_len    (prd_len),
    .i_prd_rdy    (prd_rdy),
    .i_prd_dvld   (prd_dvld),
    .i_prd_data   (prd_data),
    .o_pwr_req    (pwr_req),
    .o_pwr_addr   (pwr_addr),
    .o_pwr_data   (pwr_data),
    .o_pwr_be     (pwr_be),
    .i_pwr_rdy    (pwr_rdy),
    .o_rd_train   (rd_train),
    .o_wr_train   (wr_train),
    .o_idle       (),
    .o_op_srv     (),
    .o_wr_idle    ()
);

//==================================================================
//  The ONE shared DDR3 harness (H7a step 4): train-level arbiter,
//  video line fetch > batch reads/writes > NAND > YMZ, onto the MiSTer
//  DDRAM face (served by ddr3_beh in tb_cv1k, the C++ stat slave in
//  ikacore_CV1k_tb, the real f2sdram on target).  H7b.4: the face goes
//  through the download mux below - while an ioctl download (or its
//  drain) is in flight the CV1k_ioctl packer owns the command pins and
//  the harness sits in reset (POR held by dl_hold).
//==================================================================
wire        hz_ddram_rd, hz_ddram_we;
wire [7:0]  hz_ddram_burstcnt, hz_ddram_be;
wire [28:0] hz_ddram_addr;
wire [63:0] hz_ddram_din;

// client 3: YMZ sample reads.  CV1k_ymz770c drives the harness's ym_*
// command lines directly (both build arms - no more SYNTHESIS tie-off).
// i_reset_n gates on blit_srst_n (the same term the harness itself resets
// on) so the core never requests into a harness held in reset by an
// ioctl download, and on ymz_audio_rst (U13's own post-init release).
wire        ym_rdy, ym_dvld;
wire [63:0] ym_data;
wire        ym_req;
wire [28:0] ym_addr;
wire [10:0] ym_len;
wire signed [15:0] ymz_pcm_l, ymz_pcm_r;

// The YMZ runs on the core clock with a 4-of-25 enable instead of its own
// PLL output: 16.384 MHz = 102.4 * 4/25 EXACTLY, so the average rate is the
// chip's XI rate to the last digit.  Enables at counts 0/6/12/18 of a mod-25
// counter (gaps 6/6/6/7); the jitter is internal only - o_pcm_l/r are read
// as a parallel value by the framework, never as a sample stream.
reg  [4:0] ymz_ce_cnt = 5'd0;
reg        ymz_ce     = 1'b0;
wire [4:0] ymz_ce_next = (ymz_ce_cnt == 5'd24) ? 5'd0 : ymz_ce_cnt + 5'd1;
always @(posedge i_CLK) begin
    if (!i_RST_n) begin
        ymz_ce_cnt <= 5'd0;
        ymz_ce     <= 1'b0;
    end else begin
        ymz_ce_cnt <= ymz_ce_next;
        ymz_ce     <= (ymz_ce_next == 5'd0)  || (ymz_ce_next == 5'd6) ||
                      (ymz_ce_next == 5'd12) || (ymz_ce_next == 5'd18);
    end
end

// The OSD/state-agent pause is a true audio freeze: the core and the ROM path
// both hold, and o_SND_L/R keep the last sample instead of being muted.  The
// agent drives both inputs; with its YMZ leg idle they are just o_PAUSED.

// The per-stream readout / restore-set face stays available for a direct
// stream replay; the Level A restore drives it from inside the core instead,
// so on the board these pins are idle.
wire        ymz_rom_idle;
wire [3:0]  ymz_ss_id       = 4'd0;
wire        ymz_ss_active;
wire [22:0] ymz_ss_addr;
wire [10:0] ymz_ss_level;
wire        ymz_ss_set      = 1'b0;
wire [3:0]  ymz_ss_set_id   = 4'd0;
wire [22:0] ymz_ss_set_addr = 23'd0;
wire _unused_ymz_ss = &{1'b0, ymz_rom_idle, ymz_ss_active, ymz_ss_addr,
                        ymz_ss_level};

CV1k_ymz770c #(
    .U23_BASE_W (DDR3_U23_BASE_W),
    .U24_BASE_W (DDR3_U24_BASE_W)
) u_ymz770c (
    .i_reset_n   (sys_rst_n && ymz_audio_rst && blit_srst_n),
    .i_core_clk  (i_CLK),
    .i_core_ce   (ymz_ce),
    .i_freeze_core(ymz_freeze_core),
    .i_freeze_rom (ymz_freeze_rom),
    .i_host_clk  (i_CLK),
    .i_host_cs_n (ymz_cs_n),
    .i_host_wr_n (WE_n[0]),
    .i_host_ad   (A[0]),
    .i_host_data (D_O[7:0]),
    .i_ddr_clk   (i_EMU_CLK153M),
    .o_ddr_req   (ym_req),
    .o_ddr_addr  (ym_addr),
    .o_ddr_len   (ym_len),
    .i_ddr_rdy   (ym_rdy),
    .i_ddr_dvld  (ym_dvld),
    .i_ddr_data  (ym_data),
    .o_pcm_l     (ymz_pcm_l),
    .o_pcm_r     (ymz_pcm_r),
    .o_pcm_valid (),
    .o_ready     (),
    .o_rate_32k  (),
    .o_playing   (),
    .o_underflows      (),
    .o_host_overflow   (),
    .o_stream_underflow(),
    .o_unsupported     (),
    .i_ss_id     (ymz_ss_id),
    .o_ss_active (ymz_ss_active),
    .o_ss_addr   (ymz_ss_addr),
    .o_ss_level  (ymz_ss_level),
    .i_ss_set    (ymz_ss_set),
    .i_ss_set_id (ymz_ss_set_id),
    .i_ss_set_addr(ymz_ss_set_addr),
    .o_rom_idle  (ymz_rom_idle),
    .i_ss_addr   (ymz_ss_addr_w),
    .o_ss_rdata  (ymz_ss_rdata),
    .i_ss_we     (ymz_ss_we),
    .i_ss_wdata  (ymz_ss_wdata),
    .i_ss_restore(ymz_ss_restore),
    .o_ss_busy   (ymz_ss_busy),
    .o_ss_safe   (ymz_ss_safe)
);

// client 4: the .nvm save reader.  CV1k_nvram only requests while the
// HPS is uploading; between saves the client is dead silicon.
wire        nv_req, nv_ack, nv_dvld;
wire [28:0] nv_addr;
wire [7:0]  nv_len;
wire [63:0] nv_data;

CV1k_ddr3_harness #(.VRAM_BASE_W(DDR3_VRAM_BASE_W)) u_harness (
    .i_CLK        (blit_clk),
    .i_RST_n      (blit_srst_n),
    .i_lf_req     (lf_req),
    .i_lf_y       (lf_y),
    .i_lf_x0      (lf_x0),
    .o_lf_dvld    (lf_dvld),
    .o_lf_data    (lf_data),
    .i_prd_req    (prd_req),
    .i_prd_addr   (prd_addr),
    .i_prd_len    (prd_len),
    .o_prd_rdy    (prd_rdy),
    .o_prd_dvld   (prd_dvld),
    .o_prd_data   (prd_data),
    .i_pwr_req    (pwr_req),
    .i_pwr_addr   (pwr_addr),
    .i_pwr_data   (pwr_data),
    .i_pwr_be     (pwr_be),
    .o_pwr_rdy    (pwr_rdy),
    .i_rd_train   (rd_train),
    .i_wr_train   (wr_train),
    .i_nd_req     (ndh_req),
    .i_nd_addr    (ndh_addr),
    .i_nd_len     (ndh_len),
    .o_nd_rdy     (ndh_rdy),
    .o_nd_dvld    (ndh_dvld),
    .o_nd_data    (ndh_data),
    .i_nd_we      (ndh_we),
    .i_nd_wdata   (ndh_wdata),
    .o_nd_wack    (ndh_wack),
    .i_ym_req     (ym_req),
    .i_ym_addr    (ym_addr),
    .i_ym_len     (ym_len),
    .o_ym_rdy     (ym_rdy),
    .o_ym_dvld    (ym_dvld),
    .o_ym_data    (ym_data),
    .i_rs_req     (rs_req),
    .i_rs_addr    (rs_addr),
    .i_rs_len     (rs_len),
    .o_rs_ack     (rs_ack),
    .o_rs_dvld    (rs_dvld),
    .o_rs_data    (rs_data),
    .i_nv_req     (nv_req),
    .i_nv_addr    (nv_addr),
    .i_nv_len     (nv_len),
    .o_nv_ack     (nv_ack),
    .o_nv_dvld    (nv_dvld),
    .o_nv_data    (nv_data),
    .i_ss_req     (ssh_req),
    .i_ss_addr    (ssh_addr),
    .i_ss_len     (ssh_len),
    .o_ss_rdy     (ssh_rdy),
    .o_ss_dvld    (ssh_dvld),
    .o_ss_data    (ssh_data),
    .i_ss_we      (ssh_we),
    .i_ss_wdata   (ssh_wdata),
    .o_ss_wack    (ssh_wack),
    .DDRAM_CLK    (o_DDRAM_CLK),
    .DDRAM_BUSY   (i_DDRAM_BUSY),
    .DDRAM_BURSTCNT (hz_ddram_burstcnt),
    .DDRAM_ADDR   (hz_ddram_addr),
    .DDRAM_DOUT   (i_DDRAM_DOUT),
    .DDRAM_DOUT_READY (i_DDRAM_DOUT_READY),
    .DDRAM_RD     (hz_ddram_rd),
    .DDRAM_DIN    (hz_ddram_din),
    .DDRAM_BE     (hz_ddram_be),
    .DDRAM_WE     (hz_ddram_we)
);

//==================================================================
//  MiSTer .nvm save engine: serves the ioctl UPLOAD at the nvram index
//  from the EEPROM host read face and the DDR3 NAND image, and asks
//  Main for a save a second after the last EEPROM/NAND write.  The
//  restore direction is the CV1k_ioctl index-3 lane above.
//==================================================================
CV1k_nvram #(.NAND_BASE_W(DDR3_NAND_BASE_W), .NAND_WORDS(16896)) u_nvram (
    .i_CLK        (i_CLK),
    .i_RST_n      (i_EMU_INITRST_n),
    .i_UPLOAD     (i_IOCTL_UPLOAD),
    .i_RD         (i_IOCTL_RD),
    .i_ADDR       (i_IOCTL_ADDR),
    .o_DIN        (o_IOCTL_DIN),
    .o_UPLOAD_REQ (o_IOCTL_UPLOAD_REQ),
    .i_DIRTY_EE   (ee_dirty),
    .i_DIRTY_ND   (nd_dirty),
    .o_EE_RADDR   (ee_hr_addr),
    .i_EE_RDATA   (ee_hr_data),
    .i_CLK_DDR    (blit_clk),
    .i_RST_DDR_n  (blit_srst_n),
    .o_nv_req     (nv_req),
    .o_nv_addr    (nv_addr),
    .o_nv_len     (nv_len),
    .i_nv_ack     (nv_ack),
    .i_nv_dvld    (nv_dvld),
    .i_nv_data    (nv_data)
);

//==================================================================
//  R10 screen rotation: CV1k_rotscan reads the block transpose
//  DIRECTLY out of the blitter's VRAM (8-px column strips, one
//  pipelined command train per strip through the video-class rs
//  client) and emits it as the o_VGA2_* rotated raster, PHASE-LOCKED
//  to blit_video's frame via o_VSYNC - the rotated stream displays
//  the SAME frame the analog face does, so rotation adds zero frames
//  of latency.  The scanout registers are shadow-latched inside
//  rotscan once per frame (~1 ms after the vsync IRQ).  CV1k_rotate,
//  its DDR3 triple buffer and the capture pass are RETIRED.  The DDR3
//  client rides the harness rail, so it is parked through downloads
//  like every other tenant; with i_ROT=0 (ship default) it never
//  requests.  A held blitter (MRA download / OSD reset) scans out
//  black under live sync, like blit_video's own face.
//==================================================================
wire        rs_req, rs_ack, rs_dvld;
wire [28:0] rs_addr;
wire [7:0]  rs_len;
wire [63:0] rs_data;
wire [7:0]  rs_under;

CV1k_rotscan #(.VRAM_BASE_W(DDR3_VRAM_BASE_W)) u_rotscan (
    .i_CLK        (i_CLK),
    .i_RST_n      (vid_rst_n),
    .i_RST_PX_n   (sys_rst_n),
    .i_fsync      (o_VSYNC),
    .i_ROT        (i_ROT),
    .i_scroll_x   (blit_scrx),
    .i_scroll_y   (blit_scry),
    .i_contrast   (blit_contrast),
    .i_brightness (blit_brightness),
    .o_en         (o_VGA2_EN),
    .o_ce         (o_VGA2_CE),
    .o_r          (o_VGA2_R),
    .o_g          (o_VGA2_G),
    .o_b          (o_VGA2_B),
    .o_hs         (o_VGA2_HS),
    .o_vs         (o_VGA2_VS),
    .o_de         (o_VGA2_DE),
    .i_CLK_VRAM   (blit_clk),
    .i_RST_VRAM_n (blit_srst_n),
    .o_rd_req     (rs_req),
    .o_rd_addr    (rs_addr),
    .o_rd_len     (rs_len),
    .i_rd_ack     (rs_ack),
    .i_rd_dvld    (rs_dvld),
    .i_rd_data    (rs_data),
    .o_dbg_under  (rs_under)           // LOAD row L7 low half (bringup)
);

`ifndef CV1K_BRINGUP
wire _unused_rotate = &{1'b0, rs_under};
`endif

//------------------------------------------------------------------
// H7b.4 download-gated DDRAM command mux.  ic_ddr_own is a 153.6-domain
// signal that covers the whole download plus the last word's drain; the
// harness is in reset throughout (dl_hold -> POR low), and stays quiet
// for >60 us after POR release (first video line train), so the switch
// itself never races a command.
//------------------------------------------------------------------
`ifdef MISTER_SDRAM
assign o_DDRAM_RD       = ic_ddr_own ? 1'b0       : hz_ddram_rd;
assign o_DDRAM_WE       = ic_ddr_own ? ic_ddr_we  : hz_ddram_we;
assign o_DDRAM_ADDR     = ic_ddr_own ? ic_ddr_addr: hz_ddram_addr;
assign o_DDRAM_DIN      = ic_ddr_own ? ic_ddr_din : hz_ddram_din;
assign o_DDRAM_BE       = ic_ddr_own ? ic_ddr_be  : hz_ddram_be;
assign o_DDRAM_BURSTCNT = ic_ddr_own ? 8'd1       : hz_ddram_burstcnt;
`else
assign o_DDRAM_RD       = hz_ddram_rd;
assign o_DDRAM_WE       = hz_ddram_we;
assign o_DDRAM_ADDR     = hz_ddram_addr;
assign o_DDRAM_DIN      = hz_ddram_din;
assign o_DDRAM_BE       = hz_ddram_be;
assign o_DDRAM_BURSTCNT = hz_ddram_burstcnt;
`endif

//------------------------------------------------------------------
// H7b.6 MiSTer video face: contrast/brightness DAC law off the registered
// ARGB1555 stream (alpha is a blend-plane flag, not scanned out; color
// campaign Phase 1 replaces the old comb 5->8 bit replication with the
// reference law, docs/color_ref_law.md SS A.7/F.2 item 11):
//   dac8 = ((pix5*contrast5)>>2) + brightness4, per channel - comb, zero
// added latency, no clamp needed (max 31*31>>2 + 15 = 255 exactly).  All
// face signals update on the blit clock and are sampled at o_CE_PIXEL.
//------------------------------------------------------------------
function automatic [7:0] blit_dac8(input [4:0] pix, input [4:0] con, input [3:0] bri);
    logic [9:0] p;                     // full 5x5 product (max 961) - a bare
    p = pix * con;                     // 8'() cast context truncates it mod 256
    blit_dac8 = 8'((p >> 2) + bri);
endfunction

`ifndef CV1K_BRINGUP
assign o_VGA_R  = blit_dac8(o_PX[14:10], blit_contrast, blit_brightness);
assign o_VGA_G  = blit_dac8(o_PX[9:5],   blit_contrast, blit_brightness);
assign o_VGA_B  = blit_dac8(o_PX[4:0],   blit_contrast, blit_brightness);
wire _unused_late = &{1'b0, bl_late};    // R4 meter shows on the panel only
`else
// R8b: the panel's L7 shows the lateness EVENT count only; the cycle
// half feeds nothing anymore
wire _unused_late_cyc = &{1'b0, bl_late[15:0]};
//------------------------------------------------------------------
// H8 bring-up verdict circle: a filled r=12 disc at (16,16), drawn
// OVER the pixel stream (always the top layer - it renders whether or
// not the blitter ever runs).  Color = the diag ROM's PTA[3:2]:
//   00 nothing (CPU never reached the check)   01 BLUE  = SDRAM pass
//   10 RED = SDRAM fail (XIP loop, no boot)    11 WHITE = check running
// pta_o lives on i_CLK; 2-FF sync of a quasi-static 2-bit state (SDC
// false path).  x/y track the face's own DE/CE grid; VS re-anchors.
//------------------------------------------------------------------
// (c102 merge: the whole overlay/vitals presentation layer below moved
// to i_CLK with the video face - pta_o/dbg mailbox/CS6 taps are now
// same-domain; the DDR3 vitals sources (dv_*) stay on blit_clk and are
// read here as quasi-static forensics values, ovl_m-class.)
reg [1:0] ovl_m, ovl_st;
always @(posedge i_CLK) begin
    ovl_m  <= pta_o[3:2];
    ovl_st <= ovl_m;
end
reg [8:0] ovl_x = 9'd0;
reg [7:0] ovl_y = 8'd0;
reg       ovl_de_q = 1'b0;
always @(posedge i_CLK) if (o_CE_PIXEL) begin
    ovl_de_q <= o_PX_DE;
    if (o_PX_DE) ovl_x <= ovl_x + 9'd1;
    else begin
        ovl_x <= 9'd0;
        if (ovl_de_q) ovl_y <= ovl_y + 8'd1;     // active line just ended
    end
    if (o_VGA_VS) ovl_y <= 8'd0;                 // frame anchor
end
wire [7:0] ovl_ady = (ovl_y >= 8'd16) ? (ovl_y - 8'd16) : (8'd16 - ovl_y);
wire [8:0] ovl_adx = (ovl_x >= 9'd16) ? (ovl_x - 9'd16) : (9'd16 - ovl_x);
reg  [3:0] ovl_hw;                               // per-row disc half-width
always @* case (ovl_ady[3:0])
    4'd0:    ovl_hw = 4'd12;
    4'd1:    ovl_hw = 4'd11;
    4'd2:    ovl_hw = 4'd11;
    4'd3:    ovl_hw = 4'd11;
    4'd4:    ovl_hw = 4'd11;
    4'd5:    ovl_hw = 4'd10;
    4'd6:    ovl_hw = 4'd10;
    4'd7:    ovl_hw = 4'd9;
    4'd8:    ovl_hw = 4'd8;
    4'd9:    ovl_hw = 4'd7;
    4'd10:   ovl_hw = 4'd6;
    4'd11:   ovl_hw = 4'd4;
    default: ovl_hw = 4'd0;
endcase
wire ovl_hit = (ovl_st != 2'b00) && (ovl_ady <= 8'd12)
             && (ovl_adx <= {5'd0, ovl_hw});
wire [23:0] ovl_rgb = (ovl_st == 2'b01) ? 24'h2050FF :   // blue: pass
                      (ovl_st == 2'b10) ? 24'hFF2020 :   // red:  fail
                                          24'hFFFFFF;    // white: testing

//------------------------------------------------------------------
// H8c signature mailbox snapshot + DPS phase bar + capture-select dots.
//------------------------------------------------------------------
// commit-toggle snapshot of the CS0 mailbox (quasi-static payload: the
// diag wrote the halfwords microseconds before the commit landed).
// H8p: rendered again as panel rows 3-6 (H8j had dropped the display to
// make room for the op-word rows; those retired proven on board #16).
// Board #16's red/blue verdict circle = sdram_spot() failing on a
// fraction of frames - every failure commits ADDR/EXP/GOT/ERR here, so
// EXP^GOT is a live picture of WHICH bits the marginal eye corrupts,
// and sg_cmt_c counts failure events (rate = BER meter).
reg  [2:0]  sg_tgl_s;
reg         sg_valid = 1'b0;
reg  [15:0] sg_cmt_c = 16'd0;                    // H8p: failure events
reg  [31:0] sg_w [0:3];                          // ADDR / EXP / GOT / ERR|TAG
always @(posedge i_CLK) begin
    sg_tgl_s <= {sg_tgl_s[1:0], dbg_tgl};
    if (sg_tgl_s[2] ^ sg_tgl_s[1]) begin
        sg_w[0]  <= {dbg_mb[0], dbg_mb[1]};
        sg_w[1]  <= {dbg_mb[2], dbg_mb[3]};
        sg_w[2]  <= {dbg_mb[4], dbg_mb[5]};
        sg_w[3]  <= {dbg_mb[6], dbg_mb[7]};
        sg_valid <= 1'b1;
        sg_cmt_c <= sg_cmt_c + 16'd1;
    end
end
// debug inputs into the overlay domain (quasi-static; the capture-select
// dots retired with the pump - phase is the only knob left)
reg [7:0] ph_s_m, ph_s;
always @(posedge i_CLK) begin
    ph_s_m  <= i_DBG_PH;   ph_s  <= ph_s_m;
end

//------------------------------------------------------------------
// H8h DDR3 vitals - pure read-only taps on the post-mux DDRAM face,
// all in the blit domain (= DDRAM_CLK).  Board #16 (first frames ever
// drawn) retired the H8h-era proofs: rd_ret/lf_req/lf_word existed to
// show the read-return and scanout paths alive, and visible VRAM
// content on screen proves all three at once.  What stays is what still
// diagnoses: wr_cnt (write beats), rd_cmd (read bursts), out_w
// (requested-minus-returned words: stuck nonzero after a freeze = a
// stray/lost return - the H8o boundary-word class), busy_max (longest
// BUSY run: board #16 read 0x47..0x4F, the real f2sdram backpressure
// envelope), and the two activity ages driving the bar-row dots.
// Counters hold at 0 in reset (download-era BUSY storms would
// otherwise peg busy_max).  Row map: the H8j/H8p comment below.
//------------------------------------------------------------------
reg [15:0] dv_wr_cnt, dv_rdcmd_cnt;
reg [15:0] dv_out_w, dv_busy_max, dv_busy_run;
reg [21:0] dv_wr_age = 22'h3FFFFF, dv_rd_age = 22'h3FFFFF;
wire dv_wr_acc = o_DDRAM_WE & ~i_DDRAM_BUSY;
wire dv_rd_acc = o_DDRAM_RD & ~i_DDRAM_BUSY;
always @(posedge blit_clk) begin
    if (!blit_srst_n) begin
        dv_wr_cnt  <= 16'd0;  dv_rdcmd_cnt <= 16'd0;
        dv_out_w   <= 16'd0;  dv_busy_max  <= 16'd0;  dv_busy_run <= 16'd0;
    end
    else begin
        if (dv_wr_acc)           dv_wr_cnt    <= dv_wr_cnt    + 16'd1;
        if (dv_rd_acc)           dv_rdcmd_cnt <= dv_rdcmd_cnt + 16'd1;
        dv_out_w <= dv_out_w
                  + (dv_rd_acc          ? {8'd0, o_DDRAM_BURSTCNT} : 16'd0)
                  - (i_DDRAM_DOUT_READY ? 16'd1                    : 16'd0);
        if (i_DDRAM_BUSY) begin
            dv_busy_run <= dv_busy_run + 16'd1;
            if (dv_busy_run == dv_busy_max) dv_busy_max <= dv_busy_max + 16'd1;
        end
        else dv_busy_run <= 16'd0;
    end
    // activity ages free-run (~27 ms decay at 153.6 MHz): overlay dots
    // at x 48/49 (write beat) and 52/53 (read return) on the bar row
    if (dv_wr_acc)          dv_wr_age <= 22'd0;
    else if (~&dv_wr_age)   dv_wr_age <= dv_wr_age + 22'd1;
    if (i_DDRAM_DOUT_READY) dv_rd_age <= 22'd0;
    else if (~&dv_rd_age)   dv_rd_age <= dv_rd_age + 22'd1;
end

//------------------------------------------------------------------
// H8i blitter-pipeline vitals.
//
// (Historical note: this block's first revision argued the board-#10
// failure was phase-invariant because the LED pair came up both
// alternating and simultaneous with identical vitals.  RETRACTED - the
// LEDs are two free toggles whose pairing is a reset-hold lottery and
// says nothing about clock parity; the fault WAS the capture instant,
// fixed by the H8l registered return port + H8m capture-eye selector.
// Boards #13/#16 then read the UPLOAD header EXACTLY through the first
// eight parsed words, so the bl_ow header-capture rows are retired
// here [H8p] and rows 3-6 carry the sdram_spot failure signature.)
//
// The counters walk the pipeline in order so one panel read localises
// a break to a single stage: reg_w -> exec -> cas -> skw -> opw ->
// srd -> wrq (first frozen half-row is the culprit), with wflt
// flagging the walker's W_FAULT park.  H8p adds the board-#16 rate
// layer: fps (EXEC triggers per 60-vsync window), per-frame op words
// and write beats latched at each EXEC, and three freeze-forensics
// dots (CPU-alive age / blit-ready level / vblank-IRQ age) so a dead
// frame loop names its waiter at a glance.
//------------------------------------------------------------------
reg [15:0] bl_regw_c, bl_exec_c, bl_cas_c, bl_opw_c, bl_srd_c, bl_wrq_c;
reg [15:0] bl_skw_c, bl_wflt_c;              // H8l: port longwords skidded /
                                             //      walker W_FAULT entries
reg [15:0] bl_fps;                           // H8p: EXECs per 60-vsync window
reg [15:0] bl_fps_acc;
reg [5:0]  bl_vs_cnt;
reg        bl_vs_q;                          // H8u: o_VSYNC is a LEVEL (~9.8k
                                             // CKIO) - the 07-28 board session
                                             // read fps 0000 while alive because
                                             // the level closed the 60-frame
                                             // window ~160x per vsync; count
                                             // assertion EDGES only
reg [15:0] bl_opwpf, bl_opwpf_acc;           // H8p: op words in the last frame
reg [15:0] bl_wrpf,  bl_wrpf_acc;            // H8p: write beats in the last frame
reg [4:0]  bl_rega;                          // last CS6 write ADDR (A[6:2])
reg        bl_regw_q, bl_cas_q, bl_wflt_q;
wire       bl_regw_now = ~blit_n & ~WE_n;    // CS6 write strobe
wire       bl_cas_now  = blit_own & ~bf_CAS_n;
// c102 merge: this block follows the overlay to i_CLK - every pulse tap
// (bl_exec/bl_opush/bl_skidw, CS6/CAS strobes, o_VSYNC) is c102-domain
// now.  The three VRAM-rate terms (bv_srd_req/bv_wr_req/dv_wr_acc)
// undercount back-to-back 153.6 bursts by up to ~1/3 when sampled here;
// the rows exist to localise freezes (frozen vs advancing), not to
// count exactly - noted, accepted.
always @(posedge i_CLK) begin
    if (!sys_rst_n) begin
        bl_regw_c <= 16'd0;  bl_exec_c <= 16'd0;
        bl_cas_c  <= 16'd0;  bl_opw_c  <= 16'd0;
        bl_srd_c  <= 16'd0;  bl_wrq_c  <= 16'd0;
        bl_skw_c  <= 16'd0;  bl_wflt_c <= 16'd0;
        bl_rega   <= 5'd0;
        bl_fps    <= 16'd0;  bl_fps_acc   <= 16'd0;  bl_vs_cnt <= 6'd0;
        bl_opwpf  <= 16'd0;  bl_opwpf_acc <= 16'd0;
        bl_wrpf   <= 16'd0;  bl_wrpf_acc  <= 16'd0;
        bl_regw_q <= 1'b0;   bl_cas_q  <= 1'b0;  bl_wflt_q <= 1'b0;
        bl_vs_q   <= 1'b0;
    end
    else begin
        bl_regw_q <= bl_regw_now;
        bl_cas_q  <= bl_cas_now;
        bl_wflt_q <= bl_wfault;
        if (bl_regw_now && !bl_regw_q) begin
            bl_regw_c <= bl_regw_c + 16'd1;
            bl_rega   <= A[6:2];
        end
        if (bl_skidw)                  bl_skw_c  <= bl_skw_c  + 16'd1;
        if (bl_wfault && !bl_wflt_q)   bl_wflt_c <= bl_wflt_c + 16'd1;
        if (bl_cas_now  && !bl_cas_q)  bl_cas_c  <= bl_cas_c  + 16'd1;
        if (bl_exec)                   bl_exec_c <= bl_exec_c + 16'd1;
        if (bl_opush)                  bl_opw_c  <= bl_opw_c  + 16'd1;
        if (bv_srd_req)                bl_srd_c  <= bl_srd_c  + 16'd1;
        if (bv_wr_req)                 bl_wrq_c  <= bl_wrq_c  + 16'd1;
        // H8p rate layer.  fps: EXEC kicks per 60-vsync window (0x003C
        // = the loop keeps 60 Hz; less = frames are being skipped and
        // by how much).  Per-frame latches: the interval between EXEC
        // kicks is exactly one diag frame, so latching the accumulators
        // at the kick publishes "op words parsed / DDR3 write beats of
        // the frame just built" (events landing on the kick cycle slip
        // one frame - <=1 count, irrelevant at 13k/37k scale).
        if (bl_exec) begin
            bl_opwpf     <= bl_opwpf_acc;
            bl_wrpf      <= bl_wrpf_acc;
            bl_opwpf_acc <= 16'd0;
            bl_wrpf_acc  <= 16'd0;
            bl_fps_acc   <= bl_fps_acc + 16'd1;
        end
        else begin
            if (bl_opush)  bl_opwpf_acc <= bl_opwpf_acc + 16'd1;
            if (dv_wr_acc) bl_wrpf_acc  <= bl_wrpf_acc  + 16'd1;
        end
        bl_vs_q <= o_VSYNC;
        if (o_VSYNC && !bl_vs_q) begin
            if (bl_vs_cnt == 6'd59) begin
                bl_vs_cnt  <= 6'd0;
                bl_fps     <= bl_fps_acc;
                bl_fps_acc <= 16'd0;
            end
            else bl_vs_cnt <= bl_vs_cnt + 6'd1;
        end
    end
end

// H8p freeze-forensics ages (blit domain).  pta_o[0] is the diag ROM's
// per-frame software heartbeat - an i_CLK ioport register, observed
// through a 2-FF sync of a slow toggle (SDC false path, same class as
// ovl_m).  pth_irq2_n is blit_top's own vblank IRQ shaper output -
// already this domain; its shift register is just the edge detector.
// An age clears on any toggle and saturates otherwise: the CPU dot
// goes dark 0.87 s after the frame loop stops writing port A, the
// vblank dot 27 ms after IRQ2 edges stop.  With bl_busy_w (the STATUS.ready
// complement, already blit-domain) the three dots name the waiter of a
// dead loop: CPU dark + ready lit + vblank lit = the CPU itself died
// (the corrupted-fetch endgame board #16 showed); CPU dark + ready
// DARK = the blitter wedged and the loop sits in blit_ready_wait (read
// row 2's out_w for the stray-return class); vblank dark = the video
// face / IRQ2 shaper stopped and the loop sits in vsync_wait.
reg [2:0]  pta0_s  = 3'd0;
reg [2:0]  iq2_s   = 3'd0;
reg [2:0]  vtg_s   = 3'd0;                    // H8r: vt_tgl 2-FF (SDC f.p.)
reg [26:0] cpu_age = 27'h7FFFFFF;
reg [21:0] iq2_age = 22'h3FFFFF;
reg [26:0] act_age  = 27'h7FFFFFF;            // H8r: any-payload CPU activity
reg [26:0] regw_age = 27'h7FFFFFF;            // H8r: CS6 register-write age
wire _unused_h8p = &{1'b0, bl_oword, 1'b0};  // H8p: header capture retired
always @(posedge i_CLK) begin
    pta0_s <= {pta0_s[1:0], pta_o[0]};
    iq2_s  <= {iq2_s[1:0],  pth_irq2_n};
    vtg_s  <= {vtg_s[1:0],  vt_tgl};
    if (pta0_s[2] ^ pta0_s[1]) cpu_age <= 27'd0;
    else if (~&cpu_age)        cpu_age <= cpu_age + 27'd1;
    if (iq2_s[2] ^ iq2_s[1])   iq2_age <= 22'd0;
    else if (~&iq2_age)        iq2_age <= iq2_age + 22'd1;
    if (vtg_s[2] ^ vtg_s[1])          act_age  <= 27'd0;
    else if (~&act_age)               act_age  <= act_age + 27'd1;
    if (bl_regw_now && !bl_regw_q)    regw_age <= 27'd0;
    else if (~&regw_age)              regw_age <= regw_age + 27'd1;
end

// H8r CPU-vitals snapshot receiver: toggle-handshake copy of the ~10 ms
// c102-side sample (payload regs hold for the full period - quasi-static
// by the time the synced toggle edge lands; ovl_m-class SDC false path).
reg [2:0]  vsg_s    = 3'd0;
reg [28:0] vsb_addr = 29'd0;
reg [15:0] vsb_txn  = 16'd0, vsb_txf = 16'd0;
// H8s: the download-forensics payload rides the SAME toggle (vf_* were
// latched on the identical &vs_tmr edge, so one handshake stays coherent)
reg [31:0] vfb_cnt = 32'd0, vfb_sum = 32'd0, vfb_bw  = 32'd0;
reg [31:0] vfb_nrw = 32'd0, vfb_idx = 32'd0, vfb_dcn = 32'd0;
// H8x exception-forensics payload rides the same beat (rows L9-L11)
reg [31:0] vxb_ex1 = 32'd0, vxb_ex2 = 32'd0, vxb_ex3 = 32'd0;
// H8z quiet-reboot payload, same beat (rows L4/L5 + L8 high half)
reg [31:0] vrb_1 = 32'd0, vrb_2 = 32'd0;
reg [15:0] vrb_c = 16'd0;
always @(posedge i_CLK) begin
    vsg_s <= {vsg_s[1:0], vs_tgl};
    if (vsg_s[2] ^ vsg_s[1]) begin
        vsb_addr <= vs_addr;
        vsb_txn  <= vs_txn_s;
        vsb_txf  <= vs_txf_s;
        vfb_cnt  <= vf_cnt;
        vfb_sum  <= vf_sum;
        vfb_bw   <= vf_bw;
        vfb_nrw  <= vf_nrw;
        vfb_idx  <= vf_idx;
        vfb_dcn  <= vf_dcn;
        vxb_ex1  <= vs_ex1_s;
        vxb_ex2  <= vs_ex2_s;
        vxb_ex3  <= vs_ex3_s;
        vrb_1    <= vs_rb1_s;
        vrb_2    <= vs_rb2_s;
        vrb_c    <= vs_rbc_s;
    end
end
// H8s panel select (OSD "Panel: Off/Run/Load"; live toggle, display
// only - 2-FF sync per bit, ovl_m-class SDC false path).  0 = OFF is the
// ship default and MASTER-GATES the whole overlay (verdict circle, phase
// bar, dot strip, hex panel) - gameplay composites pure game pixels.
reg [1:0] pnl_s0 = 2'b00, pnl_q = 2'b00;
always @(posedge i_CLK) begin pnl_s0 <= i_DBG_PANEL; pnl_q <= pnl_s0; end
wire pnl_en   = (pnl_q != 2'b00);
wire pnl_load = (pnl_q == 2'd2);

// 5x7 hex font in an 8x8 cell (row 7 blank, MSB = leftmost column)
function [7:0] ovl_font(input [3:0] n, input [2:0] ln);
    reg [55:0] g;                                // 7 rows x 8 bits
    begin
        case (n)
        4'h0: g = {8'h3C,8'h66,8'h66,8'h66,8'h66,8'h66,8'h3C};
        4'h1: g = {8'h18,8'h38,8'h18,8'h18,8'h18,8'h18,8'h3C};
        4'h2: g = {8'h3C,8'h66,8'h06,8'h0C,8'h18,8'h30,8'h7E};
        4'h3: g = {8'h3C,8'h66,8'h06,8'h1C,8'h06,8'h66,8'h3C};
        4'h4: g = {8'h0C,8'h1C,8'h2C,8'h4C,8'h7E,8'h0C,8'h0C};
        4'h5: g = {8'h7E,8'h60,8'h7C,8'h06,8'h06,8'h66,8'h3C};
        4'h6: g = {8'h1C,8'h30,8'h60,8'h7C,8'h66,8'h66,8'h3C};
        4'h7: g = {8'h7E,8'h06,8'h0C,8'h18,8'h18,8'h18,8'h18};
        4'h8: g = {8'h3C,8'h66,8'h66,8'h3C,8'h66,8'h66,8'h3C};
        4'h9: g = {8'h3C,8'h66,8'h66,8'h3E,8'h06,8'h0C,8'h38};
        4'hA: g = {8'h3C,8'h66,8'h66,8'h7E,8'h66,8'h66,8'h66};
        4'hB: g = {8'h7C,8'h66,8'h66,8'h7C,8'h66,8'h66,8'h7C};
        4'hC: g = {8'h3C,8'h66,8'h60,8'h60,8'h60,8'h66,8'h3C};
        4'hD: g = {8'h7C,8'h66,8'h66,8'h66,8'h66,8'h66,8'h7C};
        4'hE: g = {8'h7E,8'h60,8'h60,8'h7C,8'h60,8'h60,8'h7E};
        default: g = {8'h7E,8'h60,8'h60,8'h7C,8'h60,8'h60,8'h60};
        endcase
        ovl_font = (ln == 3'd7) ? 8'h00 : g[{3'd6 - ln, 3'b000} +: 8];
    end
endfunction

// H8j vitals panel: TWELVE rows of 8 hex digits, 8x8 cells on a 16-line
// row pitch, in three 64-line windows filling the overlay exactly -
// (40,40)..(103,103) / (40,108)..(103,171) / (40,176)..(103,239) at
// VACT=240.  Everything except rows 3-6 is fabric counters with NO CPU
// term, so the panel shows even when the program is dead.
//
// H8p row map (board #16: first frames ever drawn - the op-word header
// rows read EXACTLY 2000 0000 / 0000 0000 / 0000 0F80 / 0007 0007 on
// boards #13 and #16, so that capture is retired and rows 3-6 now
// carry the sdram_spot failure signature the H8j repack had dropped;
// board #16's red-flashing verdict circle makes it the live payload):
//
//   r0  list      LIST_ADDR latched at EXEC   expect 0C1{0,8}0000
//                 (alternating: the diag double-buffers LIST0/LIST1)
//   r1  {skw, wflt}  H8l port longwords into the skid | walker
//                 W_FAULT entries.  skw tracks cas (row 7): every CAS
//                 word must arrive through the port.
//   r2  {busy_max, out_w}  longest DDRAM_BUSY run | read words
//                 outstanding (stuck nonzero after a freeze = a lost/
//                 stray return, the H8o boundary-word class).  Board
//                 #16 read busy_max 0x47..0x4F, out_w 0.
//   r3  spot ADDR | CPU last-transaction address [H8r]: until the
//                 first sdram_spot failure ever (sg_valid), shows the
//                 ~10 ms-sampled last accepted bus address - for a
//                 game payload (which never runs the spot check) this
//                 IS the row: a hang shows 1-3 alternating loop
//                 addresses, the disasm names the function
//   r4  spot EXP | {txn, fresh-txn} counters [H8r]: same gating -
//                 transaction rate visible as digit churn
//   r5  spot GOT     word actually read - EXP^GOT names the bad bits
//   r6  {events, err}  spot failures since reset | bad points in the
//                 last event (of 16 readbacks).  events climbing =
//                 the live BER meter behind the red circle flashes.
//   r7  {exec, cas}    EXEC triggers | fetch-bus CAS beats
//   r8  {opw, srd}     op words parsed | draw source-read reqs
//   r9  {wrq, wr_cnt}  blitter write reqs | DDR3 writes accepted
//   r10 {rdcmd, fps}   DDR3 read bursts | EXECs per 60-vsync window
//                 (expect 003C; less = the frame loop skips frames)
//   r11 {wrpf, opwpf}  DDR3 write beats | op words of the LAST frame
//                 (steady-state diag frame expects ~0x92xx / ~0x34xx;
//                 a short frame names where the list walk cut off)
wire        pn_xw   = (ovl_x >= 9'd40) && (ovl_x < 9'd104);
wire        pn1_yw  = (ovl_y >= 8'd40)  && (ovl_y < 8'd104);
wire        pn2_yw  = (ovl_y >= 8'd108) && (ovl_y < 8'd172);
wire        pn3_yw  = (ovl_y >= 8'd176);         // .. 239 = end of overlay
wire [6:0]  pn_xo7  = ovl_x[6:0] - 7'd40;        // window spans a 64-bit
wire [5:0]  pn_xo   = pn_xo7[5:0];               // crossing - 7-bit subtract
wire [6:0]  pn1_yo7 = ovl_y[6:0] - 7'd40;        // same mod-128 trick
wire [6:0]  pn2_yo7 = ovl_y[6:0] - 7'd108;
wire [7:0]  pn3_yo8 = ovl_y - 8'd176;            // clear of the 256 wrap
wire [5:0]  pn_yos  = pn3_yw ? pn3_yo8[5:0] :
                      pn2_yw ? pn2_yo7[5:0] : pn1_yo7[5:0];
wire [3:0]  pn_row_ix = {pn3_yw ? 2'd2 : pn2_yw ? 2'd1 : 2'd0, pn_yos[5:4]};
reg  [31:0] pn_w;
// H8s LOAD page (OSD "Panel: Load") - download forensics, golds in
// docs/blitter_todo.md Part V H8s:
//   L0  {0, cnt}       WR strobes, ALL parts of the load session
//   L1  sum            additive byte checksum of the same
//   L2  {bw0, bw1}     NOR-window words 0/1 (the CPU's first two opcodes)
//   L3  {0, norw}      pump NOR-window write beats
//   L4  first rb-prev  H8z: last ordinary bus address before the FIRST
//                      quiet flash-0 re-entry (0C04A14x = the game's
//                      deliberate jmp-@0 reboot; else = silent-crash
//                      neighborhood - the BL=1 manual-reset class).
//                      H8B OVERRIDE once the SR-literal victim watch
//                      trips (pump served 0C04A0D4 != 40000000): the
//                      bad word AS SERVED.  Trip = memory-side proof;
//                      a wedge with L4/L5 still rb-prev = the
//                      corruption arises INSIDE the CPU (fill/cache/
//                      pipeline) - the silicon HS3-vs-pump bisect.
//   L5  last rb-prev   same for the LATEST re-entry; H8B override:
//                      {events[31:16], 0, beat phase[1:0]}
//   L6  {idx, oth}     ioctl index census | strobes at unknown indices
//   L7  {hs|ev, 0, un}  rotation-health row.  High half = 4853 while
//                      the R4 gov-lateness meter has NEVER fired, else
//                      the saturating lateness EVENT count (structural
//                      on pinkswts - late-by-design telemetry).  Low
//                      half is ALWAYS {8'h00 (R10: the write side and
//                      its drop counter are retired), stale-strip
//                      underruns[7:0] (R10 rotscan, saturating)} -
//                      xxxx0000 = the rotation path fully healthy.
//   L8  {rbc, dec}     H8z quiet-reboot COUNT (high) | decoder byte
//                      counter low half (H8t post-skid oracle).  rbc
//                      climbing with L9 frozen = the silent-reset
//                      class; compare against L9's dispatch count
//   L9  {cnt, 0, code} H8x exception forensics: fatal-dispatch count |
//                      FIRST event code (180=illegal insn -> corrupted
//                      CODE, 0E0/100=address error -> wild pointer /
//                      corrupted DATA; 000 = no crash ever)
//   L10 first prev     last ordinary bus address BEFORE the first
//                      fatal dispatch = crash neighborhood (disasm it)
//   L11 last prev      same for the LATEST dispatch - equal to L10 =
//                      the crash repeats at one site; differing =
//                      roaming corruption
always @* begin
    if (pnl_load) case (pn_row_ix)
    4'd0:    pn_w = vfb_cnt;
    4'd1:    pn_w = vfb_sum;
    4'd2:    pn_w = vfb_bw;
    4'd3:    pn_w = vfb_nrw;
    4'd4:    pn_w = srl_trig ? srl_got : vrb_1;   // H8B: victim watch owns
    4'd5:    pn_w = srl_trig ? srl_cnt : vrb_2;   //  L4/L5 after a trip
    4'd6:    pn_w = vfb_idx;
    4'd7:    pn_w = {(bl_late[31:16] != 16'd0) ? bl_late[31:16] : 16'h4853,
                     8'h00,                      // R10: write side retired
                     rs_under};
    4'd8:    pn_w = {vrb_c, vfb_dcn[15:0]};
    4'd9:    pn_w = vxb_ex1;
    4'd10:   pn_w = vxb_ex2;
    4'd11:   pn_w = vxb_ex3;
    default: pn_w = 32'd0;
    endcase
    else case (pn_row_ix)
    4'd0:    pn_w = {3'd0, bl_list};
    4'd1:    pn_w = {bl_skw_c, bl_wflt_c};
    4'd2:    pn_w = {dv_busy_max, dv_out_w};
    4'd3:    pn_w = sg_valid ? sg_w[0] : {3'd0, vsb_addr};
    4'd4:    pn_w = sg_valid ? sg_w[1] : {vsb_txn, vsb_txf};
    4'd5:    pn_w = sg_valid ? sg_w[2] : 32'd0;
    4'd6:    pn_w = {sg_cmt_c, sg_valid ? sg_w[3][31:16] : 16'd0};
    4'd7:    pn_w = {bl_exec_c, bl_cas_c};
    4'd8:    pn_w = {bl_opw_c,  bl_srd_c};
    4'd9:    pn_w = {bl_wrq_c,  dv_wr_cnt};
    4'd10:   pn_w = {dv_rdcmd_cnt, bl_fps};
    default: pn_w = {bl_wrpf, bl_opwpf};
    endcase
end
wire [3:0]  pn_nib = pn_w[{3'd7 - pn_xo[5:3], 2'b00} +: 4];
// NOTE: part-selecting a function-call result is a Quartus 17 syntax
// error (10170, the documented gotcha) - land the row in a wire first
wire [7:0]  pn_row = ovl_font(pn_nib, pn_yos[2:0]);
wire        pn_on  = (pn1_yw || pn2_yw || pn3_yw) && pn_xw
                   && (pn_yos[3] == 1'b0)
                   && pn_row[3'd7 - pn_xo[2:0]];

// DPS phase bar at y 30..31: center tick at x=16, one tick per knob
// click (4 taps) right for +, left for -; then the dot strip (2-px
// pairs; LIT = bright green, and every position renders a DARK-green
// placeholder when off [H8r, user ask] so the strip is self-locating):
//   x36/40/44 = CPU capture-select bits (x44 lit = the baked +1 coarse)
//   x48 = DDR3 write activity, x52 = DDR3 read-return activity (both
//         ~27 ms decay; board #16's "center dot blinks rapidly" was
//         x48 - write bursts separated by >27 ms gaps)
//   x56 = DIAG CPU heartbeat (port-A writes within 0.87 s; dark is
//         NORMAL for a game payload - diag-only vital)
//   x60 = blit READY level (shimmer-lit while drawing; solid dark =
//         wedged; solid lit + no EXECs = nothing asks)
//   x64 = vblank IRQ2 edges within 27 ms
//   x68 = ANY-payload CPU activity [H8r]: fresh-address bus
//         transactions within 0.87 s - the game-usable CPU-alive sign
//         board #18 lacked (lit + zero rows = executing but never
//         reaching the blitter; dark = CPU dead/held/crash-spinning)
//   x72 = CS6 register-write within 0.87 s [H8r]: lit = the boot
//         reached blitter init (past copy loop / FPGA upload / RTC)
wire signed [5:0] ph_q4 = $signed(ph_s[7:2]);
wire signed [6:0] ph_e  = {ph_q4[5], ph_q4};     // sign-extended, stays signed
wire signed [6:0] bar_d = $signed({1'b0, ovl_x[5:0]}) - 7'sd16;
wire bar_row = (ovl_y == 8'd30) || (ovl_y == 8'd31);
wire bar_on  = bar_row && (ovl_x < 9'd33) &&
               ((bar_d == 0) ||
                ((ph_q4 > 0) && (bar_d > 0) && (bar_d <= ph_e)) ||
                ((ph_q4 < 0) && (bar_d < 0) && (bar_d >= ph_e)));
wire dot_on  = bar_row && (
                        // H8h DDR3 activity dots (~27 ms decay); x36/40/44
                        // (capture selects) retired with the pump
                           ((ovl_x == 9'd48) || (ovl_x == 9'd49)) & ~&dv_wr_age
                        || ((ovl_x == 9'd52) || (ovl_x == 9'd53)) & ~&dv_rd_age
                        // H8p freeze-forensics trio
                        || ((ovl_x == 9'd56) || (ovl_x == 9'd57)) & ~&cpu_age
                        || ((ovl_x == 9'd60) || (ovl_x == 9'd61)) & ~bl_busy_w
                        || ((ovl_x == 9'd64) || (ovl_x == 9'd65)) & ~&iq2_age
                        // H8r game-payload vitals
                        || ((ovl_x == 9'd68) || (ovl_x == 9'd69)) & ~&act_age
                        || ((ovl_x == 9'd72) || (ovl_x == 9'd73)) & ~&regw_age);
// H8r: every dot position, independent of state - pairs at x = 36+4k,
// k = 0..9 (the low two bits of x-36 are 00/01 inside a pair)
wire [8:0] dot_dx  = ovl_x - 9'd36;
wire       dot_pos = bar_row && (ovl_x >= 9'd36) && (ovl_x <= 9'd73)
                  && !dot_dx[1];

// registered overlay decision: the coordinates advance only at CE
// instants (24 fast clocks apart at the 6.4 MHz dot rate), so a
// 1-clock-registered decision is sub-dot invisible - and it keeps the
// font/window comb out of the sys-side video capture cone (the c153
// head family of the first H8c fit)
reg        ovl_hit_q = 1'b0, acc_on_q = 1'b0, pn_on_q = 1'b0;
reg        dot_off_q = 1'b0;                 // H8r: dark placeholder rank
reg [23:0] ovl_rgb_q = 24'd0;
always @(posedge i_CLK) begin
    ovl_hit_q <= ovl_hit  & pnl_en;      // panel Off = master overlay gate
    acc_on_q  <= (bar_on | dot_on) & pnl_en;
    dot_off_q <= dot_pos & ~dot_on & pnl_en;
    pn_on_q   <= pn_on    & pnl_en;
    ovl_rgb_q <= ovl_rgb;
end
wire [23:0] mix_rgb = ovl_hit_q ? ovl_rgb_q :
                      acc_on_q  ? 24'h40FF80 :
                      dot_off_q ? 24'h0E3A1C :
                      pn_on_q   ? 24'hFFE080 :
                      // color campaign Phase 1: only the pixel arm goes
                      // through the DAC law - the hardcoded overlay
                      // colors above stay raw
                      {blit_dac8(o_PX[14:10], blit_contrast, blit_brightness),
                       blit_dac8(o_PX[9:5],   blit_contrast, blit_brightness),
                       blit_dac8(o_PX[4:0],   blit_contrast, blit_brightness)};
assign o_VGA_R  = mix_rgb[23:16];
assign o_VGA_G  = mix_rgb[15:8];
assign o_VGA_B  = mix_rgb[7:0];
`endif
assign o_VGA_DE = o_PX_DE;

endmodule
`default_nettype wire
