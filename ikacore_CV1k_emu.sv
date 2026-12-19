//============================================================================
// ikacore_CV1k_emu.sv - MiSTer framework wrapper (module emu)  [H7b.1]
//
// The MiSTer-ONLY half of the two-file split (plan of record 2026-07-16,
// the Arcade-Psychic5 pattern): framework port list (`srcs/sys/emu_ports.vh`
// verbatim - the include IS the port-parity guarantee), hps_io, the PLL,
// CONF_STR (DIP S2 / key map / OSD), the reset policy, and the video output
// stage.  Everything CV1000 lives in the portable core top `ikacore_CV1k.sv`.
//
// This file is QUARTUS-ONLY: simulation drives ikacore_CV1k directly
// (tb_cv1k / ikacore_CV1k_tb).  It still elaborates under Verilator with
// the lint stubs in tb/stubs/ (`./build_emu_lint.sh`) so port/name drift is
// caught long before the H7b.8 Quartus pass.
//
// Clocking (H7b.8, built; phase plan re-qualified 2026-07-28): ONE
// fractional PLL VCO at (exact - 6 mHz) 1228.8 MHz, STATIC plan
// hand-authored in srcs/rtl/pll/pll_0002.v via the advanced physical
// parameters - outclk_0 = 153.6 MHz (blit/DDR3 domain), outclk_1 =
// 102.4 MHz (CPU/board/SDRAM domain), outclk_2 = SDRAM_CLK (102.4 MHz,
// C2 phase preset +43 VCO/8 taps = +4374 ps = the SDRAMTest-QUALIFIED
// operating point: the old +19-tap/+1933 ps bake PLUS the eye
// campaign's +24 DPS units - sweep cell 44, center of chip 1's
// 20-minute-qualified bin; docs/sdram_experiments.md sect.3).
// ONE timing knob remains (SDRAM Phase, both arms): a +-16-click x
// 4-tap trim around the preset, executed by the SDRAMTest-proven
// full-reconfig walk below - no frequency retune ever happens at
// runtime, and the PLL is only reset inside a knob-triggered walk, so
// POR determinism (the soft-reset CKIO-parity carry-over) has no PLL
// term beyond pll_locked itself during normal operation.
//
// Reset policy (MiSTer compliance, recorded 2026-07-16; download term
// refined at H7b.4):
//   hard reset = RESET | ~pll_locked      -> full chain (pump JEDEC
//                re-init + CPU POR)
//   ioctl_download                        -> handled INSIDE the core: the
//                reset sequencer's dl_hold keeps the CPU in POR for the
//                whole download + the decoder's drain, then re-runs the
//                POR/RESETM stagger.  It must NOT drive the hard reset -
//                the pump's loader and JEDEC-init state have to be alive
//                to accept the stream (H7b.4).
//   soft reset = OSD status[0] | buttons[1] -> CPU/blitter reboot only;
//                pump init state and SDRAM/DDR3 contents preserved
//============================================================================

module emu
(
	`include "sys/emu_ports.vh"
);

///////// Default values for ports not used in this core /////////

assign ADC_BUS  = 'Z;
// H9c SNAC DB15: USER_OUT[1:0] carry the scan, [6:2] stay released
// (open-drain, 1 = Z).  This is JTFRAME's stock 7-pin mapping verbatim
// (jtframe_joymux.v: `USER_OUT = db15_en ? {5'h1f, joy_clk, joy_load}`) -
// NOT the DB9-Pro fork's 8-pin form, which additionally pulls its own
// bit 4 low as a SNAC8 mode strap.  R2: gated by the OSD "SNAC7-DB15"
// switch O[24] (default Off) - Off releases the WHOLE port, so another
// USER-port device (MT32-pi etc.) no longer sees the scan clock.
assign USER_OUT = snac_en ? {5'b11111, snac_clk, snac_load} : 7'b1111111;
assign {UART_RTS, UART_TXD, UART_DTR} = 0;
assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;

assign VGA_F1         = 0;
assign VGA_SCALER     = 0;
assign VGA_DISABLE    = 0;
assign HDMI_FREEZE    = 0;
assign HDMI_BLACKOUT  = 0;
assign HDMI_BOB_DEINT = 0;

assign AUDIO_S   = 1;              // YMZ770C-F emits signed PCM (later phase)
assign AUDIO_MIX = 0;

assign LED_POWER = 0;              // LED_DISK: vital-sign heartbeat (STATUS section)
assign BUTTONS   = 0;

// R8 aspect law (the Arcade-Psychic5 pattern, user request 2026-09-02):
// direct video is pinned 4:3 (the DAC frames on the raw timing); the OSD
// "Full Screen" choice stretches to 16:9; otherwise the ratio follows
// the stream the scaler actually receives - 3:4 while the rotated
// VGA2 face is live, 4:3 for the normal face.  VGA2_EN is quasi-static
// (changes at a rotated frame boundary), so the ARX/ARY step is clean.
wire ar_full = status[8];
assign VIDEO_ARX = direct_video ? 13'd4 : ar_full ? 13'd16
                                        : VGA2_EN ? 13'd3  : 13'd4;
assign VIDEO_ARY = direct_video ? 13'd3 : ar_full ? 13'd9
                                        : VGA2_EN ? 13'd4  : 13'd3;

//////////////////////////////////////////////////////////////////

`include "build_id.v"
localparam CONF_STR = {
	"CV1k;SS26000000:2900000;",
	// H9 video chain: fx drives the arcade_video scandoubler/scanline
	// select (word-0 O[] only - the lowercase-o parser trap).
	"O[3:1],Scandoubler Fx,None,HQ2x,CRT 25%,CRT 50%,CRT 75%;",
	// R8 aspect option (Arcade-Psychic5 pattern): Original follows the
	// live stream (4:3 normal / 3:4 rotated), Full Screen = 16:9.
	// Direct video pins 4:3 regardless (see the VIDEO_ARX law).
	"O[8],Aspect Ratio,Original,Full Screen;",
	"P3,Screen;",
	// H9b picture-position trim (ANALOG/direct video only - the scaler
	// frames on DE/blanking, which these do not move).  + = right/down.
	// One H click = 1 dot = 1 of the 320 active pixels (156.25 ns); one V
	// click = 1 line (63.59 us).  The core ADDS these to the game's own
	// 0x38/0x3c registers and saturates inside the blanking interval.
	// H: the 29-dot sync must stay inside the 87-dot interval => reg
	// 0..57, so from the reset default 16 there are 16 dots of RIGHT and
	// 41 of LEFT - the whole 5-bit field is live.
	"P3O[21:17],H Position,0,+1,+2,+3,+4,+5,+6,+7,+8,+9,+10,+11,+12,+13,+14,+15,-16,-15,-14,-13,-12,-11,-10,-9,-8,-7,-6,-5,-4,-3,-2,-1;",
	// V: the 22-line vblank carries a 3-line sync => reg 0..19, and the
	// reset default 3 leaves only THREE lines of DOWN travel (against 16
	// of UP).  The 4-bit field is mapped -12..+3 instead of two's
	// complement so every click moves the picture - a signed field would
	// spend 12 of its 16 codes on saturated DOWN detents.
	"P3O[31:28],V Position,0,+1,+2,+3,-12,-11,-10,-9,-8,-7,-6,-5,-4,-3,-2,-1;",
	// R1/R8 rotation: the core-side rotator block-transposes the scanout
	// into its own buffer (3 x 8 MB at 0x2400_0000) and the core scans
	// it back out as a second, rotated raster that sys_top feeds to the
	// HDMI scaler's capture input (the MISTER_FB path is retired - the
	// board proved ascal's FB-input reads starve under this core's DDR3
	// load, while capture does not).  Off is request-free, the blitter
	// is never throttled.  HDMI only; analog/direct video keeps the
	// original blitter timing unconditionally (15 kHz CRT chain).
	// R9 (user request 2026-09-03): the 4th code, 180, is a screen-flip -
	// a 180-degree scanout re-index done entirely inside blit_video
	// (fetch row 239-line + mirrored readout), zero DDR3 traffic and no
	// rotator involvement.  Applies to analog VGA and HDMI together.  It
	// rides this spare rotation code because word-0 status is full and
	// lowercase o[] (word 1) is off-limits on this user's MiSTer Main
	// (parses case-insensitively into word 0 - the July trap).
	"P3O[23:22],Rotation,Off,CCW,CW,180;",
	"-;",
	// state agent (CV1k_stateagent): OSD-gated software pause, bit 32 -
	// the first free bit past the fully-committed word-0 status[31:0]
	// (see the per-field map on ar_full..V Position above).  Gated by
	// OSD_STATUS (menu open) as well, so the game only parks while the
	// OSD is actually on screen.
	"O[32],Pause in OSD,On,Off;",
	// Save states.  R = pulse item (Main raises the bit with the menu still
	// open, then closes the OSD); the core takes the RISING edge.  Word-0
	// status is fully committed (see the map above), so these live past
	// bit 32 like the pause bit - uppercase O[]/R[] with an explicit index,
	// never lowercase o[] (this user's Main parses that into word 0).
	// MiSTer OSD options always default to STATUS==0, so the choice lists
	// are ordered to make 0 the default: slot 1, SD saving On.
	"O[35],Savestate slot,1,2;",
	"R[33],Save state;",
	"R[34],Load state;",
	"O[36],Save states to SD card,On,Off;",
	// Arcade-IGSPGM's "Autoincrement Slot": after a joystick SAVE chord the
	// slot advances (two slots here, so it toggles).  Default Off = 0.
	"O[37],Autoincrement Slot,Off,On;",
	"-;",
	// R10 (user request 2026-09-05): the R8e "may reduce performance"
	// notice is REMOVED - it described the retired capture architecture
	// (a full write pass plus a read pass, 600 KB/frame).  R10 reads the
	// transpose straight out of VRAM: 150 KB/frame, no write pass, one
	// video-class strip train per 327 us, and the rotated raster is
	// phase-locked to the source frame (zero added latency).  Both
	// removed lines were static text (P3-), so no status bit moves.
	// R3c/R6 SNAC selector (top-level menu entry, user request): one
	// selector = enable + scan-clock rate.  Off
	// (default, STATUS==0) releases the whole USER port and drops the
	// pad merge.  Rate ladder: 1.6 MHz = half the jtcores-proven 3 MHz,
	// then /2 steps toward Arcade-TNKIII's ~209 kHz floor - the 3.2 MHz
	// first cut failed on a real 74HC597x3 adapter (open-drain CLK rises
	// never crossed VIH), so slower = safer; pick the fastest that works.
	"O[25:24],SNAC7-DB15,Off,1.6 MHz,800 kHz,400 kHz;",
	// 2026-09-24 (user request via a 2P-side Reco player with ONE stick):
	// exchange the two USB pads, so the only pad reaches the 2P start and
	// the 2P stick.  Keyboard (both sides mapped) and SNAC (two ports) are
	// not swapped.  Default Off = today's behaviour.
	"O[38],Swap 1P/2P pads,Off,On;",
	"P2,Timing;",
	// THE one timing knob (both arms, controller #1): SDRAM_CLK phase
	// trim around the C2 static preset (+43 taps = the SDRAMTest-
	// qualified point; knob 0 = that point).  One click = FOUR VCO/8
	// taps (406.8 ps), so the +-16 span (13.0 ns) covers a full 9.77 ns
	// period - the whole eye stays walkable against the diag verdict
	// circle.  Every DQ-capture knob is RETIRED - the controller has ONE
	// sampling instant, the eye-instrument-qualified +3.0 rise tap
	// (docs/sdram_experiments.md sect.3).  (MiSTer OSD options always
	// default to STATUS==0; an MRA can only default DIP SWITCHES -
	// never OSD.)
	"P2O[13:9],SDRAM Phase x4,0,+1,+2,+3,+4,+5,+6,+7,+8,+9,+10,+11,+12,+13,+14,+15,-16,-15,-14,-13,-12,-11,-10,-9,-8,-7,-6,-5,-4,-3,-2,-1;",
	// Refresh pacing (2026-08-04): JEDEC-tREF-multiple ladder, default
	// x0.32 = today's proven constants (byte-identical scheduler
	// behavior).  x1.0 = the JEDEC 64 ms floor; above that relies on
	// real silicon retention margin (typ. many x spec at room temp).
	// Every value is +refage-proven (bound m*64 ms) before listing.
	"P2O[16:14],Refresh (xJEDEC),0.32,1.0,1.5,2.0,4.0;",
`ifdef CV1K_BRINGUP
	"P2O[27:26],Panel,Off,Run,Load;",
`endif
	"P1,DIP S2;",
	"P1O[4],S2-1,Off,On;",
	"P1O[5],S2-2,Off,On;",
	"P1O[6],S2-3,Off,On;",
	"P1O[7],S2-4,Off,On;",
	"-;",
	// SS<base>:<size> - the framework save-state region (step 5,
	// docs/savestate_ui_and_persistence.md).  Main_MiSTer maps FOUR
	// consecutive chunks of <size> at <base>, zeroes them at ROM load,
	// preloads /media/fat/savestates/<Core>/<rom>_N.ss into them, and once
	// a second copies a chunk back out to its file when the chunk's first
	// 32-bit word (the change counter) moves.  41 MB per chunk x 4 =
	// 0x2600_0000..0x3040_0000; a CORE slot is a PAIR of chunks, so this
	// gives two core slots.
	"T[0],Reset;",
	"R[0],Reset and close OSD;",
	// J1 maps straight onto the MiSTer joystick word from bit 4:
	//   [4]B1 [5]B2 [6]B3 [7]B4 [8]Start [9]Coin [10]Test [11]Service
	//   [12]Save State
	// "Save State" is the Arcade-IGSPGM pattern: a J1 entry the user binds
	// in "Define buttons", held as a shift key for the chords decoded in
	// CV1k_savestate_ui (SS+Left/Right = slot -/+, SS+Down = save,
	// SS+Up = load).  As in PGM, the pad is NOT masked from the game while
	// Save State is held (USER 2026-09-24: match PGM exactly).
	"J1,B1,B2,B3,B4,Start,Coin,Test,Service,Save State;",
	// info popups - 1-based indices into this list, sent through info_req
	"I,",
	"Saved to slot 1,",
	"Saved to slot 2,",
	"Loaded slot 1,",
	"Loaded slot 2,",
	"Slot empty,",
	"Save failed,",
	"Load=DPAD Up|Save=Down|Slot=L+R;",
	"V,v",`BUILD_DATE
};

wire  [1:0] buttons;
wire [127:0] status;
wire        forced_scandoubler;    // consumed by the H9 arcade_video chain
wire        direct_video;          // R8: pins the aspect law to 4:3
wire [21:0] gamma_bus;

wire        ioctl_download, ioctl_wr, ioctl_wait;
wire [15:0] ioctl_index;
wire [26:0] ioctl_addr;
wire [15:0] ioctl_dout;               // WIDE=1: {odd,even} bytes per strobe
wire        ioctl_upload, ioctl_rd;   // .nvm save (MRA <nvram index="3">)
wire [15:0] ioctl_din;
wire        ioctl_upload_req;

wire [31:0] joystick_0, joystick_1;
wire [10:0] ps2_key;                  // {toggle, pressed, extended, code}
wire [127:0] ss_status_in;            // save-state UI: slot push-back
wire         ss_status_set;
wire         ss_info_req;             // save-state UI: info popups
wire  [7:0]  ss_info;
wire        key_reset;                // F3 (CV1k_mame_keys), into rst_soft
wire [64:0] rtc;                      // host calendar (BCD), [64] = update toggle

// hps_io's core-extension bus.  This core has no ext-bus commands: it only
// TAPS the SPI handshake off it.  Only bits [34:33] are read; [32] and
// [15:0] - the core's ext-bus data-out enable and data - are left UNDRIVEN,
// exactly as they were when this port was `.EXT_BUS()`, because hps_io feeds
// EXT_BUS[32] straight into the mux that drives HPS_BUS[15:0] and an
// undriven (weak/zero) enable is what selects its own io_dout.  Driving them
// here would put this core on the ext-bus data path.
wire [35:0] ext_bus;

hps_io #(.CONF_STR(CONF_STR), .WIDE(1)) hps_io
(
	.clk_sys(clk_102m4),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(ext_bus),
	.gamma_bus(gamma_bus),

	.forced_scandoubler(forced_scandoubler),
	.direct_video(direct_video),

	.buttons(buttons),
	.status(status),
	.status_menumask(),
	.status_in(ss_status_in),
	.status_set(ss_status_set),
	.info_req(ss_info_req),
	.info(ss_info),

	.ioctl_download(ioctl_download),
	.ioctl_index(ioctl_index),
	.ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_wait(ioctl_wait),

	.ioctl_upload(ioctl_upload),
	.ioctl_rd(ioctl_rd),
	.ioctl_din(ioctl_din),
	.ioctl_upload_req(ioctl_upload_req),
	.ioctl_upload_index(8'd3),

	.RTC(rtc),

	.joystick_0(joystick_0),
	.joystick_1(joystick_1),
	.ps2_key(ps2_key)
);

///////////////////////   CLOCKS   ///////////////////////////////

wire clk_153m6;                    // blit/DDR3 domain (consumed at H7b.2)
wire clk_102m4;                    // CPU/board/SDRAM domain (= 2x CKIO)
wire clk_sdram;                    // SDRAM_CLK: 102.4 MHz, phase-tunable
wire clk_51m2;                     // H8h grid-parity tap (C3, +270 deg; the
                                   // core's POR quantizer samples it as DATA)
wire clk_16m384;                   // PLL C4, 16.384 MHz - UNUSED since the YMZ
                                   // moved to clk_102m4 + a 4-of-25 enable;
                                   // the output is left fitted (harmless)
wire pll_locked;

wire [63:0] reconfig_to_pll, reconfig_from_pll;

// Both arms: the phase walk below resets the PLL after its parameter
// commit (the FAQ order the SDRAMTest campaign proved on silicon); the
// PLL is never reset outside a knob-triggered walk.
reg  pll_rst_req = 0;

pll pll
(
	.refclk(CLK_50M),
	.rst(pll_rst_req),
	.outclk_0(clk_153m6),
	.outclk_1(clk_102m4),
	.outclk_2(clk_sdram),
	.outclk_3(clk_51m2),
	.outclk_4(clk_16m384),
	.reconfig_to_pll(reconfig_to_pll),
	.reconfig_from_pll(reconfig_from_pll),
	.locked(pll_locked)
);

// SDRAM_CLK leaves through a DDIO output cell (H7b.8): the pad toggles from
// the IOE register pair clocked by clk_sdram, so the chip-clock lag vs the
// fabric is the IOE tCO (~2 ns) plus the C2 phase preset -- fit #2 measured
// ~13.8 ns of PLL->pad clock-network route with a plain assign, which
// swallowed the entire CL2 read window.  The preset is (re)derived against
// the DDIO numbers; the OSD phase nudge remains the per-module trim.

// H8h: SDRAM CLK Invert CONFIRMED Off on silicon (board #9: On does not
// run with the coarse+1 serve arm; the +taps lead class is the working
// convention) - the H8d runtime knob is retired, polarity is a constant
// on every arm again.
wire sdrclk_inv = 1'b0;

`ifdef SYNTHESIS
altddio_out #(
    .extend_oe_disable("OFF"),
    .intended_device_family("Cyclone V"),
    .invert_output("OFF"),
    .lpm_hint("UNUSED"),
    .lpm_type("altddio_out"),
    .oe_reg("UNREGISTERED"),
    .power_up_high("OFF"),
    .width(1)
) u_sdrclk_ddio (
    .datain_h(~sdrclk_inv),
    .datain_l(sdrclk_inv),
    .outclock(clk_sdram),
    .dataout(SDRAM_CLK),
    .aclr(1'b0), .aset(1'b0), .oe(1'b1),
    .outclocken(1'b1), .sclr(1'b0), .sset(1'b0)
);
`else
assign SDRAM_CLK = clk_sdram ^ sdrclk_inv;   // sim face: ideal clock, no IOE model
`endif

// OSD SDRAM-phase control.  The frequency plan is STATIC - rtl/pll/
// pll_0002.v bakes the exact 1228.8 MHz fractional VCO and the C2 phase
// preset (+43 VCO/8 taps = +4374 ps against the DDIO exit - the
// SDRAMTest-qualified operating point, sweep cell 44).  BOTH arms run
// the same knob machinery: the SDRAMTest silicon-PROVEN full walk
// (docs/sdram_experiments.md sect.4).  DPS reg 6 encoding: [15:0] step
// count, [20:16] cnt_sel (C2 = 2), [21] up/dn.  Runs on CLK_50M, free
// of the clocks it trims.
wire        cfg_waitrequest;
reg         cfg_write = 0;
reg   [5:0] cfg_address;
reg  [31:0] cfg_data;

pll_cfg pll_cfg
(
	.mgmt_clk(CLK_50M),
	.mgmt_reset(0),
	.mgmt_waitrequest(cfg_waitrequest),
	.mgmt_read(0),
	.mgmt_readdata(),
	.mgmt_write(cfg_write),
	.mgmt_address(cfg_address),
	.mgmt_writedata(cfg_data),
	.reconfig_to_pll(reconfig_to_pll),
	.reconfig_from_pll(reconfig_from_pll)
);

// Phase axis (both arms, 2026-07-28): FULL-reconfig backbone + ONE
// absolute DPS op + a SECOND START - the exact silicon-proven sequence
// from the eye campaign (benchmarks/MiSTerSDRAMTest-CV1k/SDRAMTest.sv;
// docs/sdram_experiments.md sect.4).  History that shaped it:
//   * board #3: incremental DPS writes (reg 6 alone) have ZERO effect
//     on this silicon - the vendor FAQ blames reconfig-IP-vs-PLL reset
//     ordering (IP first, THEN the PLL), hence the MemTest-style
//     backbone: rewrite the static parameters, START, pulse the PLL
//     reset, wait for relock.  The commit DPRIO-writes ONLY what was
//     touched (verified in altera_pll_reconfig_core.v), so CP/BW and
//     the C2/C3 phase presets survive every walk.
//   * SDRAMTest fits #1-#8: the DPS write (addr 6) only LATCHES the
//     request - the reconfig core's DPS FSM sits in DPS_CHANGED until a
//     START (addr 2) fires pll_start_valid.  Without the second START
//     the shift NEVER executes and the next walk consumes the pending
//     request into its reset wipe - a SILENT no-op (the board's
//     physically-impossible all-green phase strip was the smoking gun).
//     The old H8d bring-up arm and the old mainline incremental nudge
//     BOTH carried this bug; both are replaced by this block.
// The knob applies as one ABSOLUTE DPS op (|knob|*4 taps) on the
// freshly-relocked PLL, so it is reset-idempotent around the pll_0002.v
// bake.  ph_busy holds the core in hard reset for the WHOLE walk
// (atomic apply): the DPS fires ~10 us AFTER relock, so ~pll_locked
// alone leaves a tail gap - a phase jump under a live pad command
// double-latches it on the chip (ACT twice = corruption).
localparam [31:0] PLLC_M  = 32'h0000_0C0C;  // M  /24 even  (hi 12 / lo 12)
localparam [31:0] PLLC_K  = 32'h9374_BC6A;  // K  = .576 * 2^32
localparam [31:0] PLLC_N  = 32'h0001_0000;  // N  bypass    (N = 1)
localparam [31:0] PLLC_C0 = 32'h0000_0404;  // C0 /8   153.6 MHz
localparam [31:0] PLLC_C1 = 32'h0004_0606;  // C1 /12  102.4 MHz
localparam [31:0] PLLC_C2 = 32'h0008_0606;  // C2 /12  SDRAM_CLK
reg signed [7:0] ph_applied = 0;            // knob taps applied (overlay bar)
// NBA-target state at module scope: an in-block static initializer counts
// as a blocking write and trips Verilator BLKANDNBLK against the <= uses
reg  [4:0] ph_osd_m = 0, ph_osd = 0;        // 2-FF sync (quasi-static)
reg  [1:0] lock_ok  = 0;
reg  [1:0] dl_50    = 0;                    // download guard (see state 0)
reg  [3:0] ph_state = 0;
reg  [8:0] ph_dwell = 0;
reg signed [7:0] ph_goal = 0;               // latched knob for this pass
wire signed [7:0] ph_target_w = $signed({ph_osd[4], ph_osd, 2'b00});  // x4 taps
// walk in progress OR pending -> hard reset (atomic apply, see header)
wire ph_busy = (ph_state != 4'd0) || (ph_applied != ph_target_w);
always @(posedge CLK_50M) begin : sdram_phase_reconfig
	reg  [7:0] ph_mag;                      // blocking temp, no initializer

	ph_osd_m <= status[13:9];
	ph_osd   <= ph_osd_m;
	lock_ok  <= {lock_ok[0], pll_locked};
	dl_50    <= {dl_50[0], ioctl_download};
	ph_mag    = ph_goal[7] ? (~ph_goal + 1'd1) : ph_goal;

	cfg_write <= 0;
	case (ph_state)
	// idle: arm on a knob change (PLL locked, IP idle).  NEVER arm while
	// a download is in flight - the walk stops every fabric clock and
	// would wedge the HPS stream mid-transfer; the pending change is
	// picked up right after (ph_busy keeps the core in reset meanwhile,
	// and the emu download-reset mask never masks ph_busy or pll_locked).
	4'd0: if ((&lock_ok) && !cfg_waitrequest && !cfg_write
	          && !dl_50[1] && ph_applied != ph_target_w) begin
		ph_goal <= ph_target_w;
		ph_state <= 4'd1;
	end
	// 1..7: the MemTest write list.  Each write self-throttles: with the
	// mode register at 0 (waitrequest mode, also the power-up default)
	// waitrequest holds until the internal DPRIO transaction finishes.
	4'd1, 4'd2, 4'd3, 4'd4, 4'd5, 4'd6, 4'd7:
	if (!cfg_waitrequest && !cfg_write) begin
		cfg_write <= 1;
		ph_state  <= ph_state + 1'd1;
		case (ph_state)
		4'd1:    begin cfg_address <= 6'd0; cfg_data <= 32'd0;   end // mode: waitrequest
		4'd2:    begin cfg_address <= 6'd4; cfg_data <= PLLC_M;  end
		4'd3:    begin cfg_address <= 6'd7; cfg_data <= PLLC_K;  end
		4'd4:    begin cfg_address <= 6'd3; cfg_data <= PLLC_N;  end
		4'd5:    begin cfg_address <= 6'd5; cfg_data <= PLLC_C0; end
		4'd6:    begin cfg_address <= 6'd5; cfg_data <= PLLC_C1; end
		default: begin cfg_address <= 6'd5; cfg_data <= PLLC_C2; end
		endcase
	end
	4'd8: if (!cfg_waitrequest && !cfg_write) begin        // START (commit)
		cfg_address <= 6'd2;  cfg_data <= 32'd0;  cfg_write <= 1;
		ph_state <= 4'd9;
	end
	4'd9: if (!cfg_waitrequest && !cfg_write) begin        // commit done ->
		pll_rst_req <= 1;  ph_dwell <= 9'd0;  ph_state <= 4'd10; // reset the PLL
	end                                                    // (IP live first,
	4'd10: begin                                           // THEN the PLL:
		ph_dwell <= ph_dwell + 1'd1;                             // the FAQ order)
		if (ph_dwell[3]) begin pll_rst_req <= 0; ph_state <= 4'd11; end
	end
	4'd11: begin                                           // let lock fall
		ph_dwell <= ph_dwell + 1'd1;                             // before waiting
		if (&ph_dwell) ph_state <= 4'd12;                        // on the relock
	end
	// DPS reg (addr 6) only LATCHES the request (see header) ...
	4'd12: if ((&lock_ok) && !cfg_waitrequest && !cfg_write) begin
		if (ph_mag != 8'd0) begin                          // ONE absolute DPS
			cfg_address <= 6'd6;
			cfg_data    <= {10'd0, ~ph_goal[7], 5'd2, 8'd0, ph_mag};
			cfg_write   <= 1;
			ph_state    <= 4'd13;
		end
		else ph_state <= 4'd15;              // zero offset: nothing to shift
	end
	// ... so a SECOND START must fire pll_start_valid to execute it
	4'd13: if (!cfg_waitrequest && !cfg_write) begin
		cfg_address <= 6'd2;  cfg_data <= 32'd1;  cfg_write <= 1;
		ph_dwell    <= 9'd0;                 // START: execute the shifts
		ph_state    <= 4'd14;
	end
	4'd14: begin                             // waitrequest needs 1-2 clk to
		ph_dwell <= ph_dwell + 1'd1;         // rise after the START write
		if (ph_dwell[3]) ph_state <= 4'd15;
	end
	4'd15: if (!cfg_waitrequest && !cfg_write) begin
		ph_applied <= ph_goal;               // shifts complete (waitrequest
		ph_state   <= 4'd0;                  // clears when dps_done returns)
	end
	default: ph_state <= 4'd0;
	endcase
end

// RTC 32.768 kHz crystal: CLK_AUDIO (24.576 MHz) / 750 = exactly 32,768 Hz
reg [9:0] rtc_div = 10'd0;
reg       rtc_32k = 1'b0;
always @(posedge CLK_AUDIO) begin
	if (rtc_div == 10'd374) begin
		rtc_div <= 10'd0;
		rtc_32k <= ~rtc_32k;
	end
	else rtc_div <= rtc_div + 10'd1;
end

///////////////////////   RESETS   ///////////////////////////////
// ioctl_download deliberately NOT in rst_hard (H7b.4): the core's own
// sequencer holds the CPU during a download (dl_hold), while the pump
// loader - which needs its init state - accepts the stream.
//
// H8h (board #8/#9: OSD resets randomly froze the LEDs): pll_locked
// is an ASYNCHRONOUS PLL output (Intel UG-01087) - it is 2-FF'd into
// the 102.4 domain BEFORE joining any reset term, and the hard reset
// then gets the Cummings SNUG2002/2003 reset synchronizer: assertion
// asynchronous and immediate, release waits two clean 102.4 edges.
// The remaining per-reset lottery - WHICH 102.4 edge releases POR,
// setting CKIO's grid parity against the 153.6 domain - is closed by
// the core's H8h POR quantizer on the PLL C3 tap (see ikacore_CV1k.sv).
reg [1:0] plock_s = 2'b00;
always @(posedge clk_102m4) plock_s <= {plock_s[0], pll_locked};

// Phase-walk busy into the core domain (SDRAMTest atomic-apply rule):
// the DPS op fires ~10 us AFTER relock, so ~pll_locked alone would
// release the core into the middle of the shift - ph_busy covers the
// whole walk plus the pending window.  While the walk's clock-stop is
// in force these flops hold, but ~pll_locked covers reset until they
// catch up.  Masked by an in-flight download ONLY for the pending
// window (the walk itself never arms during a download - state 0
// guard), so a mid-download knob turn can never reset the stream.
reg [1:0] phb_s = 2'b00;
always @(posedge clk_102m4) phb_s <= {phb_s[0], ph_busy};

`ifdef CV1K_BRINGUP
// bring-up: the OSD Reset runs the FULL chain (pump JEDEC re-init included)
// so a new SDRAM_CLK phase re-initializes the module cleanly - a badly
// phased clock can corrupt even command/mode-register capture, so a soft
// (contents-preserving) reboot is not sufficient after a phase step.  The
// phase state itself lives in the CLK_50M reconfig block and SURVIVES this
// reset.  H8d: capture knob changes hard-reset automatically (the
// old init is invalid under the new clocking); phase steps need no term
// here - the reconfig sequence drops pll_locked, already a member.  Sweep
// flow: turn any knob, wait for the re-init, read the verdict circle.
// Controller #1: the capture knobs are gone; boot-BRAM retirement
// (2026-07-30) took the CS0 Boot knob with it, so NO watched status
// window remains.  (Phase steps assert ph_busy -> rst_hard for the
// whole walk: the atomic apply covers the post-relock DPS tail that
// ~pll_locked misses.)  Panel page (status[27:26] since R3c) is
// display-only and deliberately NOT watched.
// H8t (board #20 root cause): the framework can hold RESET while an MRA
// ROM streams - INITRST then kept the ioctl decoder AND the pump's
// loader window in reset for the WHOLE download, while the reset-less
// LOAD-page census counted every byte perfectly: L0/L1/L6 golden with
// L3=0, empty boot BRAM, reset-vector death (ibara boards #18/#19,
// DiagNT board #20).  Four fits passed every gate because NO sim drives
// the emu reset chain - both TBs release INITRST at ~2 us and stream
// with the subsystem alive.  Fix: requestable resets are MASKED while a
// download is in flight; the core's own dl_hold already holds the CPU
// (RESETM) for the duration, and a request that outlives the download
// applies right after it (content-safe: pump re-init is non-destructive,
// BRAM and SDRAM survive a hard reset).  ~pll_locked is NEVER masked -
// clocks trump downloads.
wire rst_req    = RESET | status[0] | buttons[1];
wire rst_hard_a = ~plock_s[1] | (phb_s[1] & ~ioctl_download)
                | (rst_req & ~ioctl_download);
`else
wire rst_hard_a = ~plock_s[1] | (phb_s[1] & ~ioctl_download)
                | (RESET & ~ioctl_download);
`endif
// reset synchronizer (async assert / 2-edge synchronous release)
reg [1:0] rsth_s = 2'b00;
always @(posedge clk_102m4 or posedge rst_hard_a) begin
	if (rst_hard_a) rsth_s <= 2'b00;
	else            rsth_s <= {rsth_s[0], 1'b1};
end
wire rst_hard = ~rsth_s[1];
// R5 (board report: CRT black through the whole ROM send): Main_MiSTer's
// core init SETS STATUS BIT 0 (user_io.cpp "send a reset") and clears it
// only AFTER the MRA send - so the unmasked soft term held cpu_por_go low
// for the entire cold-start upload and the H9 video rail (vid_seen) never
// released; the CRT lost sync exactly as before the fix, while HDMI's
// self-timed scaler hid it.  Same H8t policy as rst_hard_a: requestable
// resets are masked while a download is in flight and apply right after
// it (dl_hold already holds the CPU for the duration).  No sim drives
// this chain (the H8t lesson) - board-verified only.
wire rst_soft = (status[0] | buttons[1] | key_reset) & ~ioctl_download;

///////////////////////   INPUTS   ///////////////////////////////
// H9c SNAC DB15 (Neo-Geo / supergun) on the USER port, merged with the HPS
// pads.  Both sources are active-high here and OR together: the core
// boundary inverts once, below.  With no adapter the open-drain DATA line
// floats high, the reader shifts in all-ones and decodes to zero presses.
// R2: OSD "SNAC7-DB15" O[24] (default Off) gates both the port drive
// (above) and the pad merge - Off is truly off even if another USER-port
// device happens to drive the DATA pin.
//
// DB15 -> this core's J1 order (B1,B2,B3,B4,Start,Coin,Test,Service at bits
// 4..11): buttons A,B,C,D and the four directions land bit-for-bit, Start
// comes from Start and Coin from Select.  Test/Service have no equivalent
// on an AES-class stick and stay USB-only.
wire [1:0]  snac_mode = status[25:24];  // quasi-static, same clk_102m4 domain
wire        snac_en   = (snac_mode != 2'd0);
wire        snac_clk, snac_load;
wire [11:0] snac1, snac2;

CV1k_snac_db15 u_snac (
	.i_CLK  (clk_102m4),
	.i_MODE (snac_mode),
	.i_DATA (USER_IN[5]),
	.o_CLK  (snac_clk),
	.o_LOAD (snac_load),
	.o_JOY1 (snac1),
	.o_JOY2 (snac2)
);

function automatic [11:0] snac_map(input [11:0] s);
	snac_map = {2'b00,      // [11] service / [10] test - not on a DB15 stick
	            s[11],      // [9]  coin  <- Select
	            s[10],      // [8]  start <- Start
	            s[7:4],     // [7:4] B4..B1 <- D,C,B,A
	            s[3:0]};    // [3:0] up,down,left,right (same order)
endfunction

// MAME-convention keyboard (5/1/arrows/LCtrl.. for P1, 6/2/RFDG/ASQW for
// P2, F8 test, 9 service, F3 soft reset) - decoded here in the MiSTer
// joystick bit order and OR-merged like the SNAC pads.
wire [11:0] key1, key2;

CV1k_mame_keys u_keys (
	.i_CLK     (clk_102m4),
	.i_PS2_KEY (ps2_key),
	.o_JOY1    (key1),
	.o_JOY2    (key2),
	.o_RESET   (key_reset)
);

// game-facing pads, passed through CV1k_savestate_ui below.  Since
// 2026-09-24 it masks NOTHING here (PGM parity), but the chain stays in
// place: everything downstream - the coin one-shot, p1/p2/sys - sees these.
wire [11:0] pad1, pad2;
wire        ss_kb_b2_mask;

// Pad merge, 13 bits wide: bit 12 is the J1 "Save State" shift button, which
// only the USB/OSD-mapped pads carry (there is no SNAC or keyboard source for
// it - the keyboard has its own F1/F2 chord).  key1[5] (LAlt = P1 button 2 in
// the MAME map) is dropped for the rest of an Alt+F1/F2 chord, so the bomb is
// not held down for the whole job.
// O[38] Swap 1P/2P pads: the two USB pads exchange sides (keyboard and
// SNAC keep theirs).  Bit 12 (Save State) travels with its pad; the chord
// source is pad1|pad2, so the swap cannot change it.
wire        pad_swap = status[38];
wire [12:0] js_a = pad_swap ? joystick_1[12:0] : joystick_0[12:0];
wire [12:0] js_b = pad_swap ? joystick_0[12:0] : joystick_1[12:0];
wire [12:0] pad1_raw = js_a
                     | {1'b0, key1 & ~(ss_kb_b2_mask ? 12'h020 : 12'h000)}
                     | (snac_en ? {1'b0, snac_map(snac1)} : 13'd0);
wire [12:0] pad2_raw = js_b
                     | {1'b0, key2}
                     | (snac_en ? {1'b0, snac_map(snac2)} : 13'd0);

// Coin one-shot.  The game's coin task (u4 FUN_0c04f000, run once per
// vblank IRQ) accepts a chute held for 1..8 samples, silently drops 9..15
// and raises COIN ERROR at >= 16 (~270 ms) - a held button trips it.  Each
// press becomes a 4-frame pulse, 2 dead frames follow, and the next pulse
// needs a release first.  SERVICE is a plain edge in the game: unshaped.
reg  vsync_q = 1'b0;
wire frame_tick = vsync & ~vsync_q;    // o_VSYNC is a c102-domain level
always @(posedge clk_102m4) vsync_q <= vsync;

wire coin1, coin2;
CV1k_coin_pulse u_coin1 (.i_CLK(clk_102m4), .i_FRAME(frame_tick), .i_BTN(pad1[9]), .o_COIN(coin1));
CV1k_coin_pulse u_coin2 (.i_CLK(clk_102m4), .i_FRAME(frame_tick), .i_BTN(pad2[9]), .o_COIN(coin2));

// MiSTer joystick bits: [3:0] = up/down/left/right? no - [0]=right, [1]=left,
// [2]=down, [3]=up; J1 buttons from bit 4 in CONF_STR order:
//   [4]=B1 [5]=B2 [6]=B3 [7]=B4 [8]=Start [9]=Coin [10]=Test [11]=Service [12]=Save State (shift key, never reaches the core)
// The core boundary is PCB truth = ACTIVE LOW (MAME cv1k.cpp PORT_C/D/F/L).

wire [7:0] p1 = {pad1[7:4],                             // b4 b3 b2 b1
                 pad1[0], pad1[1],                      // right left
                 pad1[2], pad1[3]};                     // down  up
wire [7:0] p2 = {pad2[7:4],
                 pad2[0], pad2[1],
                 pad2[2], pad2[3]};
wire [5:0] sys = {pad2[8],                              // start2
                  pad1[8],                              // start1
                  coin2,                                // coin2 (one-shot)
                  coin1,                                // coin1 (one-shot)
                  pad1[10] | pad2[10],                  // test (JAMMA edge)
                  pad1[11] | pad2[11]};                 // service coin

///////////////////////   CORE   /////////////////////////////////

wire [15:0] px;
wire        px_de, vsync, hline;
wire        ce_pixel, vga_hs, vga_vs, vga_de, vga_hb, vga_vb;
wire [7:0]  vga_r, vga_g, vga_b;
wire [15:0] snd_l, snd_r;
wire        init_done;
wire        vital_act, vital_frm;

wire [12:0] sdram_a;
wire  [1:0] sdram_ba, sdram_dqm;
wire        sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe, sdram_cke;
wire [15:0] sdram_dq_o;
wire        sdram_dq_oe;

`ifdef CV1K_BRINGUP
// Controller #1 (2026-07-27): the three DQ-capture selectors (dbg_cap /
// dbg_bcap / dbg_ncap and their OSD case tables) are RETIRED - one
// sampling instant, eye-instrument-qualified.  What remains: the applied
// DPS taps for the overlay phase bar, the CS0 boot source, the panel page.
reg [7:0] dbg_ph_m  = 0, dbg_ph  = 0;
// H8s: panel page (live).  Quasi-static; 2-FF here, consumers re-sync
// in their own domains.  (CS0 boot-source knob retired 2026-07-30 with
// the boot BRAM.)
reg [1:0] dbg_panel_m = 2'b00, dbg_panel = 2'b00;   // 0=Off (default)/1=Run/2=Load
always @(posedge clk_102m4) begin
	dbg_ph_m  <= ph_applied;             dbg_ph  <= dbg_ph_m;
	dbg_panel_m <= status[27:26];        dbg_panel <= dbg_panel_m;
end
`else
wire [7:0] dbg_ph  = 8'h00;
wire [1:0] dbg_panel = 2'b00;
`endif

// Refresh pacing preset (shipping knob, NOT bring-up-gated).  Quasi-
// static; 2-FF here, CV1k_sdram re-syncs in its own domain.
reg [2:0] ref_pace_m = 3'd0, ref_pace = 3'd0;
always @(posedge clk_102m4) begin
	ref_pace_m <= status[16:14];         ref_pace <= ref_pace_m;
end

// H9b picture-position trim.  H is a plain 5-bit two's complement field
// (0,+1..+15,-16..-1 in CONF_STR order).  V's 4-bit field is mapped
// -12..+3 - codes 0-3 are the DOWN travel the CV1000's 3-line front porch
// actually has, codes 4-15 are -12..-1, which is exactly what the value
// reads as once bit 4 is set: {1,c} in 5-bit two's complement == c-16.
// Quasi-static; 2-FF into c102, and blit_video re-samples them once per
// frame at the top-left of active video.
wire [4:0] hpos_ofs = status[21:17];
wire [3:0] vpos_code = status[31:28];
wire [4:0] vpos_ofs = {(vpos_code > 4'd3), vpos_code};

reg [4:0] hpos_m = 5'd0, hpos = 5'd0;
reg [4:0] vpos_m = 5'd0, vpos = 5'd0;
always @(posedge clk_102m4) begin
	hpos_m <= hpos_ofs;                  hpos <= hpos_m;
	vpos_m <= vpos_ofs;                  vpos <= vpos_m;
end

// R1/R8 rotation select.  Quasi-static (the core re-syncs in its own
// domains); the whole FB face is internal to the core now - the emu
// just forwards the rotated raster to sys_top's scaler-input mux.
// R8e: the MENU order is Off,CCW,CW (user request) while the core
// keeps its original encoding (0=off, 1=CW, 2=CCW) - swap here.
wire [1:0] rot_osd  = status[23:22];
wire [1:0] rot_sel  = (rot_osd == 2'd1) ? 2'd2
                    : (rot_osd == 2'd2) ? 2'd1 : 2'd0;

// R9 screen flip = rotation code 3; quasi-static, blit_video frame-latches
// it at vblank entry (rot_sel already falls to 2'd0/Off for this code).
wire flip_osd = (rot_osd == 2'd3);
reg flip_m = 1'b0, flip = 1'b0;
always @(posedge clk_102m4) begin flip_m <= flip_osd; flip <= flip_m; end

// state agent (CV1k_stateagent): OSD "Pause in OSD" (status[32]) only
// parks the game while the OSD menu is actually open (OSD_STATUS) - a
// background toggle of the option with the menu closed does nothing.
wire pause_osd = OSD_STATUS & ~status[32];   // menu order On,Off -> 0 = On (default)
wire sa_paused;
wire [3:0] sa_state;
wire [7:0] sa_err;
wire       sa_empty;
wire       sa_save_done, sa_rest_done;

// Save-state front end: the two OSD pulse items, the F1/F2 (+Alt) keyboard
// hotkeys, the J1 "Save State" joystick chords and the pad shaping they
// need, the slot and its push-back into the menu, the info popups, and the
// SELF-PARK that holds i_PAUSE_REQ for the duration of a job (the agent
// only latches a command while the SH-3 is parked).  status[36] = 0 is
// "On", so the copy engine's header write - the thing that makes Main copy
// the chunks out to the SD card - is enabled by default.
wire pause_req, ss_save_req, ss_rest_req, ss_slot;

// HPS heartbeat for the agent's SD write hold.  EXT_BUS[33] is hps_io's raw
// SPI strobe and EXT_BUS[34] its io_enable (the UIO chip select, which is the
// channel Main's per-loop core poll rides on); sys_top forms both out of
// clk_sys-clocked registers and clk_sys IS clk_102m4 here (hps_io drives it
// onto HPS_BUS[36]), so this is an in-domain resample, not a CDC.  One flop,
// one pulse per SPI transaction: when Main blocks its main loop for the
// synchronous ~6 s .ss write, the pulses stop, and CV1k_stateagent keeps the
// SH-3 parked until they come back (docs/savestate_ui_and_persistence.md,
// "SD write hold").
reg hps_hb = 1'b0;
always @(posedge clk_102m4) hps_hb <= ext_bus[33] & ext_bus[34];

CV1k_savestate_ui #(.SLOT_BIT(35)) u_ss_ui (
	.i_CLK         (clk_102m4),
	.i_RST_n       (~rst_hard),
	.i_OSD_OPEN    (OSD_STATUS),
	.i_STATUS      (status),
	.i_OSD_SAVE    (status[33]),
	.i_OSD_LOAD    (status[34]),
	.i_OSD_SLOT    (status[35]),
	.i_AUTOINC     (status[37]),
	.i_PAUSE_OSD   (pause_osd),
	.i_PS2_KEY     (ps2_key),
	.i_PAD1        (pad1_raw),
	.i_PAD2        (pad2_raw),
	.o_PAD1        (pad1),
	.o_PAD2        (pad2),
	.o_KB_B2_MASK  (ss_kb_b2_mask),
	.i_PAUSED      (sa_paused),
	.i_SAVE_DONE   (sa_save_done),
	.i_RESTORE_DONE(sa_rest_done),
	.i_SS_EMPTY    (sa_empty),
	.i_SA_ERR      (sa_err),
	.o_PAUSE_REQ   (pause_req),
	.o_SAVE_REQ    (ss_save_req),
	.o_RESTORE_REQ (ss_rest_req),
	.o_SLOT        (ss_slot),
	.o_STATUS_SET  (ss_status_set),
	.o_STATUS_IN   (ss_status_in),
	.o_INFO_REQ    (ss_info_req),
	.o_INFO        (ss_info)
);

ikacore_CV1k core
(
	.i_EMU_CLK102M   (clk_102m4),
	.i_EMU_CLK153M   (clk_153m6),
	.i_EMU_CLK51M    (clk_51m2),
	.i_EXTAL2        (rtc_32k),
	.i_RTC           (rtc),

	.i_EMU_INITRST_n (~rst_hard),
	.i_EMU_SOFTRST_n (~rst_soft),

	.i_SYS_n         (~sys),
	.i_P1_n          (~p1),
	.i_P2_n          (~p2),
	.i_S3_TEST_n     (~pad1[10]),      // PCB S3 push button = P1 Test
	.i_DSW_S2        (status[7:4]),

	.o_PX            (px),
	.o_PX_DE         (px_de),
	.o_VSYNC         (vsync),
	.o_HLINE         (hline),
	.o_CE_PIXEL      (ce_pixel),
	.o_VGA_R         (vga_r),
	.o_VGA_G         (vga_g),
	.o_VGA_B         (vga_b),
	.o_VGA_HS        (vga_hs),
	.o_VGA_VS        (vga_vs),
	.o_VGA_DE        (vga_de),
	.o_VGA_HB        (vga_hb),
	.o_VGA_VB        (vga_vb),

	.o_SND_L         (snd_l),
	.o_SND_R         (snd_r),

	.i_IOCTL_DOWNLOAD(ioctl_download),
	.i_IOCTL_WR      (ioctl_wr),
	.i_IOCTL_ADDR    (ioctl_addr),
	.i_IOCTL_DATA    (ioctl_dout),
	.i_IOCTL_INDEX   (ioctl_index),
	.o_IOCTL_WAIT    (ioctl_wait),

	.i_IOCTL_UPLOAD  (ioctl_upload),
	.i_IOCTL_RD      (ioctl_rd),
	.o_IOCTL_DIN     (ioctl_din),
	.o_IOCTL_UPLOAD_REQ(ioctl_upload_req),

	.o_SDRAM_A       (sdram_a),
	.o_SDRAM_BA      (sdram_ba),
	.o_SDRAM_nCS     (sdram_ncs),
	.o_SDRAM_nRAS    (sdram_nras),
	.o_SDRAM_nCAS    (sdram_ncas),
	.o_SDRAM_nWE     (sdram_nwe),
	.o_SDRAM_DQM     (sdram_dqm),
	.o_SDRAM_CKE     (sdram_cke),
	.o_SDRAM_DQ_O    (sdram_dq_o),
	.o_SDRAM_DQ_OE   (sdram_dq_oe),
	.i_SDRAM_DQ_I    (SDRAM_DQ),

	.o_DDRAM_CLK     (DDRAM_CLK),
	.i_DDRAM_BUSY    (DDRAM_BUSY),
	.o_DDRAM_BURSTCNT(DDRAM_BURSTCNT),
	.o_DDRAM_ADDR    (DDRAM_ADDR),
	.i_DDRAM_DOUT    (DDRAM_DOUT),
	.i_DDRAM_DOUT_READY(DDRAM_DOUT_READY),
	.o_DDRAM_RD      (DDRAM_RD),
	.o_DDRAM_DIN     (DDRAM_DIN),
	.o_DDRAM_BE      (DDRAM_BE),
	.o_DDRAM_WE      (DDRAM_WE),

	.o_INIT_DONE     (init_done),

	.o_VITAL_ACT     (vital_act),
	.o_VITAL_FRM     (vital_frm),

	.i_DBG_PANEL     (dbg_panel),
	.i_REF_PACE      (ref_pace),
	.i_DBG_PH        (dbg_ph),

	.i_HS_OFS        (hpos),            // H9b OSD picture-position trim
	.i_VS_OFS        (vpos),
	.i_FLIP          (flip),            // R9 screen flip (Rotation=180)

	.i_ROT           (rot_sel),         // R1/R8 rotation
	.i_PAUSE_REQ     (pause_req),       // OSD "Pause in OSD" OR the UI self-park
	.o_PAUSED        (sa_paused),
	// save state (step 5): the UI above owns the requests, the slot and the
	// SD-persistence toggle.  i_SCRAM_REQ is a board-sim test command only.
	.i_SAVE_REQ      (ss_save_req),
	.i_RESTORE_REQ   (ss_rest_req),
	.i_SCRAM_REQ     (1'b0),
	.i_SS_SLOT       (ss_slot),
	.i_SS_SD         (~status[36]),    // menu order is On,Off -> 0 = On
	.i_HPS_HB        (hps_hb),         // SD write hold heartbeat (above)
	.o_SS_EMPTY      (sa_empty),
	.o_SAVE_DONE     (sa_save_done),
	.o_RESTORE_DONE  (sa_rest_done),
	.o_SCRAM_DONE    (),
	.o_SA_STATE      (sa_state),
	.o_SA_ERR        (sa_err),
	.o_VGA2_EN       (VGA2_EN),
	.o_VGA2_CE       (VGA2_CE),
	.o_VGA2_R        (VGA2_R),
	.o_VGA2_G        (VGA2_G),
	.o_VGA2_B        (VGA2_B),
	.o_VGA2_HS       (VGA2_HS),
	.o_VGA2_VS       (VGA2_VS),
	.o_VGA2_DE       (VGA2_DE)
);

// SDRAM module pad tristate (split-DQ recipe, owned here)
assign SDRAM_DQ   = sdram_dq_oe ? sdram_dq_o : 16'hZZZZ;
assign SDRAM_A    = sdram_a;
assign SDRAM_BA   = sdram_ba;
assign SDRAM_nCS  = sdram_ncs;
assign SDRAM_nRAS = sdram_nras;
assign SDRAM_nCAS = sdram_ncas;
assign SDRAM_nWE  = sdram_nwe;
assign SDRAM_DQML = sdram_dqm[0];
assign SDRAM_DQMH = sdram_dqm[1];
assign SDRAM_CKE  = sdram_cke;

///////////////////////   VIDEO   ////////////////////////////////
// H9 mixer chain: the core face (5->8 expanded RGB, porch-split syncs,
// separate blank levels, 6.4 MHz dot CE on the 102.4 MHz c102 domain)
// feeds sys/arcade_video: sync_fix polarity normalization + video_mixer
// (scandoubler honoring forced_scandoubler and the OSD fx, HQ2x, gamma)
// + VGA_SL.  The HDMI scaler path re-times everything itself; this
// chain is what the analog/direct-video outputs were missing (they get
// the emu face raw).  102.4 = 16x the 6.4 MHz CE, over the mixer's
// 4x-CE floor.  320x240 @ 60.0184 Hz (853,072 CKIO exact); porch
// widths provisional until M-1 (blit_video parameters).

arcade_video #(.WIDTH(320), .DW(24), .GAMMA(1)) arcade_video
(
	.clk_video       (clk_102m4),
	.ce_pix          (ce_pixel),

	.RGB_in          ({vga_r, vga_g, vga_b}),
	.HBlank          (vga_hb),
	.VBlank          (vga_vb),
	.HSync           (vga_hs),
	.VSync           (vga_vs),

	.CLK_VIDEO       (CLK_VIDEO),
	.CE_PIXEL        (CE_PIXEL),
	.VGA_R           (VGA_R),
	.VGA_G           (VGA_G),
	.VGA_B           (VGA_B),
	.VGA_HS          (VGA_HS),
	.VGA_VS          (VGA_VS),
	.VGA_DE          (VGA_DE),
	.VGA_SL          (VGA_SL),

	.fx              (status[3:1]),
	.forced_scandoubler(forced_scandoubler),
	.gamma_bus       (gamma_bus)
);

wire _unused_video = &{1'b0, px, px_de, hline, vga_de,
                       HDMI_WIDTH, HDMI_HEIGHT, 1'b0};

///////////////////////   AUDIO   ////////////////////////////////

// The state agent's pause freezes the YMZ core itself (i_freeze_core /
// i_freeze_rom inside ikacore_CV1k), so o_SND_L/R HOLD the last decoded
// sample while parked - no mute term here.
assign AUDIO_L = snd_l;
assign AUDIO_R = snd_r;

///////////////////////   STATUS   ///////////////////////////////
// CPU vital-sign LEDs (core testing).  Hard rate cap by construction:
// a LED may toggle ONLY at a 2^24-cycle window boundary (102.4 MHz /
// 2^24 = 6.1 windows/s -> ~3 Hz blink, under the 10-15 Hz LED limit),
// and only when that window saw its qualifying core tap event - so no
// workload can drive an LED faster, and a stalled source freezes it.
//   LED_USER : solid during download/init; then blinks while the CPU
//              keeps issuing bus transactions to fresh addresses -
//              freezes on a bus wedge or a one-address crash spin.
//   LED_DISK : blinks while diag-1k's MB_FRAME mailbox beat advances
//              (frame loop alive) - freezes when frames stop.

reg [23:0] led_win      = 24'd0;
reg        led_act_seen = 1'b0, led_frm_seen = 1'b0;
reg        led_alive    = 1'b0, led_frame    = 1'b0;
always @(posedge clk_102m4) begin
	led_win <= led_win + 24'd1;
	if (&led_win) begin
		if (led_act_seen | vital_act) led_alive <= ~led_alive;
		if (led_frm_seen | vital_frm) led_frame <= ~led_frame;
		led_act_seen <= 1'b0;
		led_frm_seen <= 1'b0;
	end
	else begin
		led_act_seen <= led_act_seen | vital_act;
		led_frm_seen <= led_frm_seen | vital_frm;
	end
end

assign LED_USER = ioctl_download | ~init_done | led_alive;
assign LED_DISK = {1'b1, led_frame};      // b[1]=1: core-controlled, no system OR

// status[27:26] rides the anchor unconditionally: consumed only in the
// CV1K_BRINGUP arm (double fanout there is harmless - lint anchor only).
// status[36:32] are consumed above (pause + the save-state UI);
// status[127:37] stays free.
// sa_state/sa_err (state agent FSM state + sticky error flags) have no
// HPS-visible debug row yet - anchored here like every other unused tap.
wire _unused_misc = &{1'b0, status[27:22],
                      status[127:37],
                      UART_CTS, UART_RXD, UART_DSR, USER_IN[6:6],
                      USER_IN[4:0],
                      SD_MISO, SD_CD, sa_state, sa_err, 1'b0};

endmodule

//============================================================================
// CV1k_snac_db15 - SNAC DB15 (Neo-Geo / supergun) controller reader   [H9c]
//
// MiSTer glue, deliberately in THIS file: it owns USER_IN/USER_OUT and must
// never be pulled into the portable core (sim/ikacore_CV1k.sv), whose input
// face is PCB-true JAMMA and knows nothing about adapters.
//
// Protocol = the ENCC "joy_db15" scan every DB9-fork / JTFRAME core drives
// (Antonio Villena's DB15 splitter, decoder by Aitor Pelaez): a 4021-class
// parallel-in shift chain, LOAD + CLK out and DATA in, 26 steps per poll of
// which 24 carry data.  The wire is active LOW; the outputs are inverted so
// they share the MiSTer joystick bit order
//   [0]R [1]L [2]D [3]U [4]A [5]B [6]C [7]D(btn) [8]E [9]F [10]Start [11]Sel
//
// Rate: OSD-selectable (R3c SNAC page) - 1.6 MHz /64, 800 kHz /128,
// 400 kHz /256.  1.6 MHz = half the ~3 MHz the jtcores /16 variant
// proves on this adapter class; the /2 ladder walks toward
// Arcade-TNKIII's ~209 kHz floor.  The first cut's fixed 3.2 MHz
// failed on a real 74HC597x3 adapter (R3 field failure, divider note
// below).  NO new clock: o_CLK is an output PIN, every flop here runs
// on i_CLK.  One full poll is 26 bits x 625 ns..2.5 us = 16.25..65 us
// -> the sticks are read ~250-1000x per frame - the point of SNAC
// (latency) is intact at every rate.
//
// Unconnected adapter: the USER lines are open-drain with external pull-ups,
// so DATA idles high, the accumulators fill with ones and both outputs read
// zero.  Safe to leave permanently enabled.
//============================================================================
module CV1k_snac_db15 (
	input  wire        i_CLK,          // 102.4 MHz emu clock
	input  wire [1:0]  i_MODE,         // OSD selector: 0 parked (emu gates the
	                                   // port), 1 = 1.6 MHz, 2 = 800 kHz,
	                                   // 3 = 400 kHz (quasi-static)
	input  wire        i_DATA,         // USER_IN[5]
	output wire        o_CLK,          // USER_OUT[1] - scan clock
	output wire        o_LOAD,         // USER_OUT[0] - parallel load, low
	output wire [11:0] o_JOY1,
	output wire [11:0] o_JOY2
);
	// OSD-selected bit rate: /64, /128, /256 (R3c).  R3 field lesson kept
	// on record: the first cut's fixed 3.2 MHz showed the no-shift
	// signature on a real three-x-74HC597 adapter (LOAD's driven-low
	// edges arrive, the open-drain CLK rises never cross VIH -> DATA
	// mirrors chain bit 0 = P1 button D into all 24 slots: one button
	// "presses everything", the rest dead).  The USER lines are pull-up
	// RC on every rising edge - never race that margin (jtcores' /16
	// ~3 MHz is the proven ceiling; Arcade-TNKIII runs this same FSM at
	// ~209 kHz).  A rate change mid-poll can runt one o_CLK phase and
	// corrupt that single poll - quasi-static knob, self-heals next poll.
	// The tick is the edge that drives o_CLK high, matching the
	// reference's "sample as the clock rises" instant.
	reg  [7:0] ctr = 8'd0;
	always @(posedge i_CLK) ctr <= ctr + 8'd1;
	wire sel16 = (i_MODE == 2'd1);     // 1.6 MHz
	wire sel8  = (i_MODE == 2'd2);     // 800 kHz
	wire tick  = sel16 ? (ctr[5:0] == 6'b10_0000)
	           : sel8  ? (ctr[6:0] == 7'b100_0000)
	           :         (ctr      == 8'b1000_0000);
	assign o_CLK = sel16 ? ctr[5] : sel8 ? ctr[6] : ctr[7];

	reg        renew = 1'b1;
	reg  [4:0] step  = 5'd0;
	reg [11:0] j1 = 12'hFFF, j2 = 12'hFFF;
	assign o_LOAD = renew;

	always @(posedge i_CLK) if (tick) begin
		renew <= (step != 5'd0);
		step  <= (step == 5'd25) ? 5'd0 : step + 5'd1;
		case (step)
		5'd2  : j1[7]  <= i_DATA;      // P1 button D
		5'd3  : j1[6]  <= i_DATA;      // P1 button C
		5'd4  : j1[5]  <= i_DATA;      // P1 button B
		5'd5  : j1[4]  <= i_DATA;      // P1 button A
		5'd6  : j1[0]  <= i_DATA;      // P1 right
		5'd7  : j1[1]  <= i_DATA;      // P1 left
		5'd8  : j1[2]  <= i_DATA;      // P1 down
		5'd9  : j1[3]  <= i_DATA;      // P1 up
		5'd10 : j2[0]  <= i_DATA;      // P2 right
		5'd11 : j2[1]  <= i_DATA;      // P2 left
		5'd12 : j2[2]  <= i_DATA;      // P2 down
		5'd13 : j2[3]  <= i_DATA;      // P2 up
		5'd14 : j1[9]  <= i_DATA;      // P1 button F
		5'd15 : j1[8]  <= i_DATA;      // P1 button E
		5'd16 : j1[11] <= i_DATA;      // P1 select
		5'd17 : j1[10] <= i_DATA;      // P1 start
		5'd18 : j2[9]  <= i_DATA;      // P2 button F
		5'd19 : j2[8]  <= i_DATA;      // P2 button E
		5'd20 : j2[11] <= i_DATA;      // P2 select
		5'd21 : j2[10] <= i_DATA;      // P2 start
		5'd22 : j2[7]  <= i_DATA;      // P2 button D
		5'd23 : j2[6]  <= i_DATA;      // P2 button C
		5'd24 : j2[5]  <= i_DATA;      // P2 button B
		5'd25 : j2[4]  <= i_DATA;      // P2 button A
		default: ;
		endcase
	end

	assign o_JOY1 = ~j1;
	assign o_JOY2 = ~j2;
endmodule

//============================================================================
// CV1k_coin_pulse - one-shot coin shaper (see the u_coin1/u_coin2 note)
//============================================================================
module CV1k_coin_pulse (
	input  wire i_CLK,
	input  wire i_FRAME,           // 1-clk tick per video frame
	input  wire i_BTN,             // raw request, active high, any length
	output wire o_COIN             // active high: 4 frames per press
);
reg [2:0] cnt   = 3'd0;            // 7..3 = coin asserted, 2..1 = dead time
reg       armed = 1'b1;

always @(posedge i_CLK) begin
	if (!i_BTN) armed <= 1'b1;
	if (armed && i_BTN && cnt == 3'd0) begin
		cnt   <= 3'd7;
		armed <= 1'b0;
	end else if (i_FRAME && cnt != 3'd0)
		cnt <= cnt - 3'd1;
end

assign o_COIN = (cnt > 3'd2);
endmodule

//============================================================================
// CV1k_mame_keys - MAME-convention keyboard decode (PS/2 set-2 codes from
// hps_io ps2_key: [10] toggles per event, [9] pressed, [8] E0-extended,
// [7:0] code).  Output bit order = MiSTer joystick / this core's J1 line:
//   [0]R [1]L [2]D [3]U [4]B1 [5]B2 [6]B3 [7]B4 [8]Start [9]Coin [10]Test
//   [11]Service.  Same table as jtframe_ps2key_decoder; arrows need E0.
//   (Bit 12, J1 "Save State", has no keyboard source - the keyboard uses
//   the standard MiSTer F1/F2 + Alt chord instead.)
//
// DEVIATION from the MAME map, 2026-09-17: TEST moved F2 -> F8.  F1/F2 are
// the save-state hotkeys (CV1k_savestate_ui), and a double binding would
// have dropped the machine into test mode on every "load slot 2".  F3 keeps
// soft reset.
//
// LAlt stays button 2, and that HAS a cost on an arcade core: the standard
// MiSTer save chord is Alt-then-F1, so the Alt hold reaches the game as a
// B2 (bomb) press BEFORE the chord lands and before the self-park - a
// pre-park press that cannot be taken back, inherent to the standard chord.
// What the core does do: from the moment Alt+F1/F2 LANDS, CV1k_savestate_ui
// raises o_KB_B2_MASK and key1[5] is dropped at the pad merge until Alt
// breaks, so B2 is not held down for the whole job.  The joystick chord
// (J1 "Save State" + Start + Down/Up) has no such collision - it eats its
// own Start and directions before they reach the game.
//============================================================================
module CV1k_mame_keys (
	input  wire        i_CLK,
	input  wire [10:0] i_PS2_KEY,
	output reg  [11:0] o_JOY1  = 12'd0,
	output reg  [11:0] o_JOY2  = 12'd0,
	output reg         o_RESET = 1'b0    // F3
);
reg  tog_q = 1'b0;
wire pressed = i_PS2_KEY[9];

always @(posedge i_CLK) begin
	tog_q <= i_PS2_KEY[10];
	if (tog_q != i_PS2_KEY[10]) case (i_PS2_KEY[8:0])
		// player 1
		9'h174: o_JOY1[0]  <= pressed;   // right
		9'h16B: o_JOY1[1]  <= pressed;   // left
		9'h172: o_JOY1[2]  <= pressed;   // down
		9'h175: o_JOY1[3]  <= pressed;   // up
		9'h014: o_JOY1[4]  <= pressed;   // LCtrl  B1
		9'h011: o_JOY1[5]  <= pressed;   // LAlt   B2
		9'h029: o_JOY1[6]  <= pressed;   // Space  B3
		9'h012: o_JOY1[7]  <= pressed;   // LShift B4
		9'h016: o_JOY1[8]  <= pressed;   // 1      start
		9'h02E: o_JOY1[9]  <= pressed;   // 5      coin
		9'h00A: o_JOY1[10] <= pressed;   // F8     test (F2 = save-state slot 2)
		9'h046: o_JOY1[11] <= pressed;   // 9      service
		// player 2
		9'h034: o_JOY2[0]  <= pressed;   // G      right
		9'h023: o_JOY2[1]  <= pressed;   // D      left
		9'h02B: o_JOY2[2]  <= pressed;   // F      down
		9'h02D: o_JOY2[3]  <= pressed;   // R      up
		9'h01C: o_JOY2[4]  <= pressed;   // A      B1
		9'h01B: o_JOY2[5]  <= pressed;   // S      B2
		9'h015: o_JOY2[6]  <= pressed;   // Q      B3
		9'h01D: o_JOY2[7]  <= pressed;   // W      B4
		9'h01E: o_JOY2[8]  <= pressed;   // 2      start
		9'h036: o_JOY2[9]  <= pressed;   // 6      coin
		// system
		9'h004: o_RESET    <= pressed;   // F3     soft reset
		default: ;
	endcase
end
endmodule
