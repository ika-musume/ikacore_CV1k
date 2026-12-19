`default_nettype none
//============================================================================
// CV1k_stateagent.sv - state-management agent: software PAUSE + SAVE/RESTORE
//
// Parks the SH-3 by SOFTWARE (never by clock or enable): on i_PAUSE_REQ it
// waits for a safe instant, makes the NMI vector line absent from the
// cache, raises NMI, substitutes the vector-line fill with a 16-byte
// trampoline that jumps into a routine served from an unused NOR-window
// range (P2, uncached), and lets that routine spin on a status word until
// the request drops; the routine invalidates the trampoline line and RTEs.
//
// While parked the routine also DUMPS and RELOADS the whole architectural
// state of the CPU through the agent's window: the STATE BUFFER "SBUF" is
// 32 KB of agent-owned RAM that the routine writes with mov.l stores during
// SAVE (the agent captures the CS0 write beats) and reads back with mov.l
// loads during RESTORE (the overlay serves SBUF words).  Nothing outside
// the CPU is touched: SBUF is a plain 1W1R RAM.
//
// Bus model: a pure OVERLAY on the CPU read bus.  The agent snoops the HS3
// transaction port (REQ/fields/DE), never filters a request, and drives
// o_RD_OE/o_RDATA in place of the pump's parked data for exactly the beats
// it owns: the vector fill (CS3, 4 x 32-bit pops) and window reads (CS0,
// 16-bit port: LEN 16-bit pops, halfword sel = addr[1]).  The pump serves
// the same units into the void, so its schedule and the BSC's sample
// instants are untouched.  A read unit may START on an odd halfword (a
// branch target at addr[1]=1 is fetched as a LONGWORD read AT that address -
// cache.sv S_IBYP_REQ) and then walk across the longword boundary, so the
// overlay holds TWO consecutive words per unit.  Window writes are dropped
// by the pump already;
// the agent captures them (one logical 32-bit push per write unit on a
// narrow port - Transaction Port Guide sect.6 A8).
//
// HS3 hooks used (tied off = stock silicon): o_NMI_AGENT/o_NMI_HOLD gate
// the NMI accept to SR.BL=0 AND "vector line absent" (closes the race where
// a game interrupt refills the line between our invalidate and the accept);
// i_INV_* is the external clean-line invalidate (re-drives the associative
// address-array path); i_SR/i_VBR/i_EXC_ENTRY are read-only exports.
//
// Window map (byte offsets from WIN_PA, P2 alias 0xA0F00000 by default;
// the window is 128 KB so the SBUF page has its own address bit):
//   0x00000-0x01FFF ROM   (2048 x 32-bit BE words; trampoline at 0x1FF0)
//   0x08000 STATUS (read)  {hello, restored, scram, restore, save, pause}
//   0x08004 AA_ADDR           address-array write address of the vector line
//   0x08008 AA_DATA           tag word for that write (V=U=0)
//   0x0800C HANDSHAKE (write, mov.w) 1 hello / 2 bye / 3 saved / 4 restored
//                                    5 scrambled
//   0x10000-0x17FFF SBUF  (8192 x 32-bit words, mov.l only)
//
// SBUF word map: 0x0000-0x14FF the CPU image the routine writes,
// 0x1500-0x155F the YMZ770C Level A image, 0x1560-0x178F the PERIPHERAL
// image (NAND + blitter registers + U13 CPLD latches) - the last two are
// filled and read back by the agent's own legs, through a source mux in
// front of SBUF's single write port.
//============================================================================
module CV1k_stateagent #(
    parameter [28:0] WIN_PA   = 29'h00F0_0000,      // window physical base (CS0)
    parameter integer YMZ_WORDS = 96,               // Level A image size
    parameter [12:0]  YMZ_BASE  = 13'h1500,         // SBUF word index of it
    parameter integer PER_WORDS = 560,              // peripheral image size
    parameter [12:0]  PER_BASE  = 13'h1560,         // SBUF word index of it
    //----------------------------------------------------------------
    // SD WRITE HOLD (see the block above w_status).  All three are in
    // i_CLK cycles at 102.4 MHz; the bench scales them down.
    //----------------------------------------------------------------
    parameter [23:0]  HB_TMO    = 24'd10_240_000,   // 100 ms without a strobe
    parameter [30:0]  HB_START  = 31'd153_600_000,  // 1.5 s: give up waiting
    parameter [30:0]  HB_END    = 31'd2_048_000_000 // 20 s: backstop on a write
)(
    input  wire        i_CLK,
    input  wire        i_RST_n,

    input  wire        i_PAUSE_REQ,      // level: hold the game parked
    output wire        o_PAUSED,         // routine running and request still high

    // state commands - 1-cycle pulses, honoured only while parked
    input  wire        i_SAVE_REQ,
    input  wire        i_RESTORE_REQ,
    input  wire        i_SCRAM_REQ,      // test: garble every restorable register
    output reg         o_SAVE_DONE,      // level, cleared when the next command latches
    output reg         o_RESTORE_DONE,
    output reg         o_SCRAM_DONE,
    input  wire        i_SS_SD,          // "Save states to SD card": this SAVE's
                                         //   chunk headers WILL be written, so
                                         //   Main will copy the slot to the card
    input  wire        i_HPS_HB,         // HPS heartbeat: one pulse per hps_io
                                         //   SPI transaction (the wrapper's flop)

    // HS3 exports / hooks
    input  wire [31:0] i_SR,
    input  wire [31:0] i_VBR,
    input  wire        i_EXC_ENTRY,      // redirect edge (entry AND rte) - observability only
    output reg         o_NMI_n,          // HS3 i_NMI (idle high)
    output reg         o_NMI_AGENT,
    output reg         o_NMI_HOLD,
    output wire        o_INV_REQ,        // = RDY & want: rides the same edge the hook samples
    output wire [28:0] o_INV_ADDR,
    input  wire        i_INV_RDY,
    input  wire        i_INV_DONE,
    input  wire        i_INV_HIT,
    input  wire        i_INV_DIRTY,
    input  wire        i_DMAC_DETE,      // HS3 o_DMAC_DETE: some DMAC channel
                                         //   holds DE=1 & TE=1.  CHCR.TE is
                                         //   hardware-set and write-0-only, so
                                         //   a park taken here saves a CHCR no
                                         //   restore can reproduce - the write
                                         //   back would re-enable the channel
                                         //   with DMATCR=0 and it would wrap.
                                         //   The park waits the window out
                                         //   (ibara: median 1.16 us, max 155 us).
    input  wire [3:0]  i_TMU_REQ,        // HS3 o_TMU_REQ: {TICPI2,TUNI2,TUNI1,
                                         //   TUNI0} = flag & enable.  TCR.UNF/
                                         //   ICPF are write-0-only too: a park
                                         //   taken with one pending saves a
                                         //   flag no restore can set again, and
                                         //   the interrupt is lost.  The park
                                         //   waits for the game's handler.

    // transaction-port snoop (HS3 o_MEM_*); the EREQ trio is registered
    // on entry only (guide sect.9.1) and pre-addresses the ROM one edge early
    input  wire        i_MEM_EREQ,
    input  wire [28:0] i_MEM_EADDR,
    input  wire        i_MEM_EWR,
    input  wire        i_MEM_REQ,
    input  wire        i_MEM_WR,
    input  wire [28:0] i_MEM_ADDR,
    input  wire [4:0]  i_MEM_LEN,
    input  wire        i_MEM_DE,
    input  wire [31:0] i_MEM_WDATA,

    // read-bus overlay
    output wire        o_RD_OE,
    output wire [31:0] o_RDATA,

    // YMZ770C save-state leg.  The agent owns both freeze inputs: with the
    // leg idle they simply follow o_PAUSED (the plain OSD pause freeze).
    output reg         o_YMZ_FREEZE_CORE,
    output reg         o_YMZ_FREEZE_ROM,
    input  wire        i_YMZ_SS_SAFE,
    output reg  [7:0]  o_YMZ_SS_ADDR,
    input  wire [31:0] i_YMZ_SS_RDATA,
    output reg         o_YMZ_SS_WE,
    output reg  [31:0] o_YMZ_SS_WDATA,
    output reg         o_YMZ_SS_RESTORE,
    input  wire        i_YMZ_SS_BUSY,

    // peripheral snapshot leg (docs/stateagent_peripheral_state.md): the
    // NAND device, the blitter register file and the U13 CPLD latches, as
    // ONE versioned image the agent walks word by word.  o_PER_ADDR is the
    // IMAGE word index - each device decodes its own range out of it and
    // returns 0 elsewhere - and is parked at 0 while the leg is idle,
    // which is also what hands the NAND its page-register read port back.
    output reg  [9:0]  o_PER_ADDR,
    output reg  [31:0] o_PER_WDATA,
    input  wire [31:0] i_ND_SS_RDATA,
    input  wire        i_ND_SS_SAFE,    // NAND quiescent: no train in flight
    output reg         o_ND_SS_WE,
    input  wire [31:0] i_BL_SS_RDATA,
    output reg         o_BL_SS_WE,
    input  wire [5:0]  i_CL_SS_RDATA,
    output reg         o_CL_SS_WE,

    // memory copy engine (CV1k_sscopy).  The agent owns the ORDER: a SAVE
    // copies memory AFTER the routine's dump and the YMZ leg (so the SBUF
    // image the engine writes to the slot is the finished one); a RESTORE
    // copies memory BEFORE the routine ever sees the command, so the
    // register/cache reload lands on top of the restored memory and reads
    // the restored SBUF.
    output reg         o_CP_GO,          // 1-cycle pulse
    output reg         o_CP_LOAD,        // 0 = save, 1 = restore
    input  wire        i_CP_DONE,        // 1-cycle pulse
    input  wire        i_CP_EMPTY,       // the engine refused: the slot is empty
    output reg         o_SS_EMPTY,       // level: the last RESTORE was refused
    input  wire        i_BLIT_BUSY,      // arming term: blitter + its queue
    // the engine's SBUF face (third source of the write port; it owns the
    // read port while i_CP_SB_RD is up)
    input  wire [12:0] i_CP_SB_ADDR,
    input  wire        i_CP_SB_RD,
    output wire [31:0] o_CP_SB_RDATA,
    input  wire        i_CP_SB_WE,
    input  wire [31:0] i_CP_SB_WDATA,

    // observability
    output wire [3:0]  o_STATE,
    output reg  [7:0]  o_ERR             // sticky error flags (see below)
);

//------------------------------------------------------------------
// vector line: PA of VBR+0x600 (P1 -> PA is a mask), must be CS3 and
// 16-byte aligned - otherwise the pause is refused (o_ERR[0])
//------------------------------------------------------------------
wire [28:0] vec_pa   = i_VBR[28:0] + 29'h600;
wire        vec_ok   = (vec_pa[28:26] == 3'd3) && (vec_pa[3:0] == 4'd0) && (i_VBR[31:29] == 3'b100);
assign      o_INV_ADDR = vec_pa;
wire        sr_bl    = i_SR[28];
// park arming term: no write-0-only hardware flag may be pending at the park
wire        arm_block = i_DMAC_DETE || (|i_TMU_REQ);
reg         inv_want;                   // an invalidate is wanted (S_INV / a refill in S_WAIT_VEC)
assign      o_INV_REQ = inv_want && i_INV_RDY;
wire        inv_taken = o_INV_REQ;      // the hook accepts exactly on this edge

//------------------------------------------------------------------
// ROM: 2048 x 32-bit words, synchronous read (Quartus infers M10K)
//------------------------------------------------------------------
reg  [31:0] rom [0:2047];
initial begin
`ifdef SYNTHESIS
    $readmemh("rtl/stateagent/ss_rom.hex", rom);    // Quartus: project-relative
`else
    $readmemh("stateagent/ss_rom.hex", rom);        // sim: cwd = sim/
`endif
end
reg  [10:0] rom_a;
reg  [31:0] rom_q;
reg  [31:0] tr [0:3];       // trampoline words, prefetched from ROM in S_NMI
always @(posedge i_CLK) rom_q <= rom[rom_a];

localparam [10:0] TR_WORD = 11'h7FC;    // trampoline = ROM bytes 0x1FF0..0x1FFF

//------------------------------------------------------------------
// SBUF: 8192 x 32-bit words = 32 KB, one write port (capture) and one
// read port (overlay); they are never used in the same phase.  ONE
// write statement, no hierarchical refs - Quartus 17 infers M10K.
//------------------------------------------------------------------
(* ramstyle = "M10K" *) reg [31:0] sbuf [0:8191];
reg  [12:0] sbuf_ra;
reg  [31:0] sbuf_q;
reg         sbuf_we;
reg  [12:0] sbuf_wa;
reg  [31:0] sbuf_wd;
always @(posedge i_CLK) begin
    if (sbuf_we) sbuf[sbuf_wa] <= sbuf_wd;
    sbuf_q <= sbuf[sbuf_ra];
end

//------------------------------------------------------------------
// transaction-port decode.  The window is 128 KB: off[16] selects the
// SBUF page, off[15] the register page, everything below is the ROM.
//------------------------------------------------------------------
wire        req_rd     = i_MEM_REQ && !i_MEM_WR;
wire        req_wr     = i_MEM_REQ &&  i_MEM_WR;
wire        addr_win   = (i_MEM_ADDR[28:17]  == WIN_PA[28:17]);
wire        eaddr_win  = (i_MEM_EADDR[28:17] == WIN_PA[28:17]);
wire        addr_vec   = (i_MEM_ADDR[28:4]  == vec_pa[28:4]);

//------------------------------------------------------------------
// FSM
//------------------------------------------------------------------
localparam [3:0] S_IDLE     = 4'd0,
                 S_INV      = 4'd1,   // arm the clean-line invalidate
                 S_INV_WAIT = 4'd2,
                 S_NMI      = 4'd3,   // NMI pin pulse (both edges -> any ICR0.NMIE)
                 S_WAIT_VEC = 4'd4,   // hold released; wait for OUR vector fill
                 S_FILL     = 4'd5,   // serving the trampoline beats
                 S_RUN      = 4'd6,   // routine polling STATUS
                 S_EXIT     = 4'd7,   // routine said bye; let RTE happen
                 S_DTE      = 4'd8;   // hold the NMI pulse while a DMAC channel
                                      //   has DE & TE or a TMU interrupt is
                                      //   pending (see arm_block)

reg  [3:0]  state;
assign      o_STATE = state;

reg         line_present;   // conservative: set on any fill REQ of the line
reg         entry_seen;     // an exception was accepted after the hold release
reg         hello, bye;
reg  [7:0]  pulse_cnt;
reg  [21:0] tmo;            // 4 ms @ 102.4 MHz = 409600 cycles
reg  [2:0]  fill_left;
reg  [1:0]  fill_idx;
reg         fill_act;
reg         win_act;
reg  [16:0] win_addr;       // byte address within the window
reg  [4:0]  win_left;
reg  [31:0] win_word;       // the word the unit STARTS in
reg  [31:0] win_word2;      // the NEXT word - a unit that starts on an odd
                            // halfword (a branch target at addr[1]=1, whose
                            // fetch is a LONGWORD read at that address, see
                            // cache.sv S_IBYP_REQ: req_size = LONG, req_addr =
                            // cur_addr) walks halfwords ACROSS the longword
                            // boundary, so its second beat comes from here
reg  [1:0]  win_ld;         // word-load sequencer after REQ (see below)
reg         win_w2;         // this unit has crossed into win_word2

//------------------------------------------------------------------
// YMZ770C leg (docs/ymz_freeze_and_state.md sect. 7).  SAVE: release the
// freeze until the core reports a coherent instant, re-freeze, copy the
// image words into SBUF.  RESTORE: write them back, replay the stream sets
// through the core's own restore sequencer, wait for the natural refill,
// and leave the core frozen - the pause release arms the one-frame mute.
//------------------------------------------------------------------
localparam [2:0] Y_IDLE = 3'd0,
                 Y_ARM  = 3'd1,
                 Y_RD   = 3'd2,
                 Y_WR   = 3'd3,
                 Y_REST = 3'd4,
                 Y_WAIT = 3'd5,
                 Y_END  = 3'd6;
reg  [2:0]  ystate;
reg  [7:0]  yi;
reg  [1:0]  yph;
reg         ysave;          // this leg belongs to a SAVE (else a RESTORE)
reg  [21:0] ytmo;
reg         ystart_save, ystart_rest;
wire        ymz_sbuf_we = (ystate == Y_RD) && (yph == 2'd1);
wire        ymz_ra_own  = (ystate == Y_WR);

//------------------------------------------------------------------
// peripheral snapshot leg (docs/stateagent_peripheral_state.md).  Same
// shape as the YMZ leg: on a SAVE it waits for the NAND to be quiescent
// and copies the image into SBUF (3 cycles per word - the NAND's page
// words come off a REGISTERED array read, so the data is valid two
// cycles after the address); on a RESTORE it walks SBUF back out into
// the three devices (4 cycles per word, the YMZ leg's write timing).
// Order in the whole job: a SAVE runs it after the YMZ leg and BEFORE
// the memory copy (so the SBUF image the copy stores is complete); a
// RESTORE runs it after the memory copy and BEFORE the routine is shown
// the command, so every device is back in place before the CPU reloads
// a register - and long before the resume restarts the DMAC.
//------------------------------------------------------------------
localparam [2:0] X_IDLE = 3'd0,
                 X_ARM  = 3'd1,
                 X_RD   = 3'd2,
                 X_WR   = 3'd3,
                 X_END  = 3'd4;
localparam [31:0] PER_MAGIC = 32'h50455241;   // 'PERA'
localparam [31:0] PER_VER   = 32'h0001_0001;  // major.minor - v1.1 added
                                              // word 0x21F (blitter IRQ
                                              // pending, 2026-09-18); the
                                              // v1.0 layout is unchanged,
                                              // so a v1.0 image read as
                                              // v1.1 only loses that word
reg  [2:0]  xstate;
reg  [9:0]  xi;
reg  [1:0]  xph;
reg         xsave;
reg  [21:0] xtmo;
reg         xstart_save, xstart_rest;
// image ranges (the devices decode the same numbers)
wire        xi_nand = (xi >= 10'h004) && (xi <  10'h218);
wire        xi_blit = (xi >= 10'h218) && (xi <  10'h220);
wire        xi_cpld = (xi == 10'h220);
wire [31:0] per_rd  = (xi == 10'd0) ? PER_MAGIC :
                      (xi == 10'd1) ? PER_VER   :
                      xi_nand ? i_ND_SS_RDATA :
                      xi_blit ? i_BL_SS_RDATA :
                      xi_cpld ? {26'd0, i_CL_SS_RDATA} : 32'd0;
wire        per_sbuf_we = (xstate == X_RD) && (xph == 2'd2);
wire        per_ra_own  = (xstate == X_WR);

//------------------------------------------------------------------
// memory copy leg (docs/savestate_agent_requirements.md sect. 4).  One
// job per SAVE and per RESTORE, armed only at a moment where nothing
// else can be writing the memories: the CPU parked (the dispatch loop
// runs entirely inside the agent's window), the blitter idle with its
// op queue drained (i_BLIT_BUSY is blit_top's three-term STATUS.ready
// complement - governor ready AND fetch idle AND draw idle, i.e. no
// DDR3 write can still be in flight), the YMZ frozen with its ROM
// client quiet (i_YMZ_SS_SAFE is NOT the term here: the core is frozen
// across the copy and would never reach a safe point), and the DMAC
// halted, which the agent's own NMI already did (DMAOR.NMIF).
// o_ERR has no free bit (all eight are taken), so a copy that cannot
// arm only warns in simulation.
//------------------------------------------------------------------
localparam [1:0] P_IDLE = 2'd0, P_ARM = 2'd1, P_RUN = 2'd2;
reg  [1:0]  pstate;
reg         psave;              // this job belongs to a SAVE
reg         pstart_save, pstart_rest;
reg  [26:0] ptmo;
reg         cmd_rest_p;         // RESTORE latched but NOT yet shown to the
                                // routine: its memory copy runs first

// state commands
reg         cmd_save, cmd_rest, cmd_scr;
reg         sd_job;             // this SAVE's chunk headers are being written
reg         sd_arm;             // 1-cycle: that SAVE's copy has just finished
reg  [26:0] cmd_tmo;        // ~1.31 s @ 102.4 MHz - a full cache dump is ~20 ms
reg         restored;       // a RESTORE was acknowledged in THIS park: the
                            // routine's exit must take its registers from SBUF
                            // instead of popping the game stack
wire        cmd_any  = cmd_save | cmd_rest | cmd_scr;
wire        parked   = (state == S_RUN) && hello;

// A JOB IS IN FLIGHT: a command latched but not yet acknowledged, or any of
// the three agent legs (YMZ image, peripheral image, memory copy) still
// running.  While this is up the SH-3 MUST stay in the dispatch loop: the
// copy engine holds `o_MEM_OWN` for the WHOLE job (CV1k_sscopy.sv:91), which
// muxes the CPU off the pump's request port (ikacore_CV1k.sv:1435-1444) and
// forces its read data to zero (:1324).  A CPU released into that window
// fetches zeros, takes an illegal-instruction exception under SR.BL=1 - the
// SH-3's MANUAL RESET - and reboots from the NOR reset vector, which is the
// 2026-09-17 board report (a SAVE taken in gameplay resets the game while the
// saved image itself is good).  The park request is an OUTSIDE level
// (`CV1k_savestate_ui` drops it on any agent-error change or a 2 s budget
// overrun, both reachable in a busy game), so the agent owns this invariant
// itself instead of trusting the requester.  `pstate != P_IDLE` also covers
// P_ARM, which waits on `parked` and would otherwise deadlock.
wire        job_busy = cmd_any | cmd_rest_p
                     | ystart_save | ystart_rest | (ystate != Y_IDLE)
                     | xstart_save | xstart_rest | (xstate != X_IDLE)
                     | pstart_save | pstart_rest | (pstate != P_IDLE);

assign o_PAUSED = hello && (state == S_RUN);
assign o_RD_OE  = fill_act | win_act;
wire [31:0] win_cur = win_w2 ? win_word2 : win_word;
assign o_RDATA  = fill_act ? tr[fill_idx]
                           : {16'h0000, win_addr[1] ? win_cur[15:0] : win_cur[31:16]};

// the fill REQ of the vector line (ours or the game's)
wire vec_fill_req = req_rd && addr_vec && (i_MEM_ADDR[28:26] == 3'd3);
//------------------------------------------------------------------
// SD WRITE HOLD.  With "Save states to SD card" On the copy engine ends a
// SAVE by moving Main's two chunk headers.  Main notices inside its 1 Hz
// header poll and then writes ~82 MB to the card SYNCHRONOUSLY - about 6 s
// in which its main loop never runs, so no keyboard or joystick update
// reaches the core.  The game must not be live for that, so the SH-3 is kept
// parked until the write is over.  The routine needs no new code: this bit
// is ORed into the STATUS bit0 its dispatch loop already spins on.
//
// "Main's loop is blocked" is read off i_HPS_HB, one pulse per hps_io SPI
// transaction.  Main services the core every main-loop iteration (~1 ms), so
// HB_TMO = 100 ms is far outside a normal gap and tiny against the write.
//
//   IDLE -> the SAVE's copy has finished AND its headers were written AND
//           the heartbeat is ALIVE right now                      -> WAIT
//   WAIT -> the heartbeat goes quiet: Main is writing              -> HOLD
//        -> HB_START (1.5 s) with the heartbeat still running: Main is not
//           going to write this one (no SS entry, framework ignoring
//           it - Main's header poll is 1 Hz, so 1.5 s covers it)   -> IDLE
//   HOLD -> the heartbeat returns: the write is over               -> IDLE
//        -> HB_END (20 s): backstop, release rather than hang      -> IDLE
//
// Arming on "alive RIGHT NOW" is what keeps every heartbeat-free rig (and a
// framework that never polls this core) at ZERO added cycles: hb_live is
// low, the FSM never leaves IDLE, and STATUS is bit-identical to before.
//------------------------------------------------------------------
localparam [1:0] SH_IDLE = 2'd0, SH_WAIT = 2'd1, SH_HOLD = 2'd2;

reg  [23:0] hbm;                    // cycles since the last HPS strobe (saturating)
reg  [1:0]  shst;
reg  [30:0] shc;                    // the cap counter of whichever phase is up
wire        hb_live = (hbm != HB_TMO);
wire        sd_hold = (shst != SH_IDLE);

always @(posedge i_CLK) begin
    if (!i_RST_n) begin
        hbm  <= HB_TMO;
        shst <= SH_IDLE;
        shc  <= 31'd0;
    end else begin
        if      (i_HPS_HB) hbm <= 24'd0;
        else if (hb_live)  hbm <= hbm + 24'd1;

        case (shst)
        SH_IDLE: if (sd_arm && hb_live) begin
            shst <= SH_WAIT;
            shc  <= 31'd0;
        end
        SH_WAIT: begin
            shc <= shc + 31'd1;
            if      (!hb_live)        begin shst <= SH_HOLD; shc <= 31'd0; end
            else if (shc == HB_START) shst <= SH_IDLE;
        end
        SH_HOLD: begin
            shc <= shc + 31'd1;
            if      (hb_live)       shst <= SH_IDLE;
            else if (shc == HB_END) shst <= SH_IDLE;
        end
        default: shst <= SH_IDLE;
        endcase
    end
end

// window status words (read side)
// bit0 is the routine's "keep waiting" bit: the park request OR a job still
// in flight (see `job_busy` above) OR the SD write hold.  With the agent idle
// it is exactly i_PAUSE_REQ, so an unassisted run is byte-identical.
// bit5 is the hold on its own - bench observability, and a future OSD tell.
wire [31:0] w_status  = {23'd0, hello, 2'd0, sd_hold,
                         restored, cmd_scr, cmd_rest, cmd_save,
                         i_PAUSE_REQ | job_busy | sd_hold};
wire [31:0] w_aa_addr = {8'hF0, 12'd0, vec_pa[11:4], 4'b1000};        // assoc bit = addr[3]
wire [31:0] w_aa_data = {3'b000, vec_pa[28:10], 10'd0};             // tag, V=U=0

// --- window write unit tracking (one logical push per unit, guide A8) ---
reg         wr_act;
reg         wr_first;
reg  [16:0] wr_off;
wire        w_start   = req_wr && addr_win;
wire        w_own     = w_start || wr_act;
wire [16:0] w_off     = w_start ? i_MEM_ADDR[16:0] : wr_off;
wire        w_firstnw = w_start ? 1'b1 : wr_first;
wire        w_push    = i_MEM_DE && i_MEM_WR && w_own && w_firstnw;
wire        w_sbuf    = w_push &&  w_off[16];
wire        w_hsk     = w_push && !w_off[16] && w_off[15] && (w_off[3:2] == 2'b11);
// the handshake byte can ride either lane of the mov.w push
wire [7:0]  w_hval    = (i_MEM_WDATA[7:0] != 8'd0) ? i_MEM_WDATA[7:0] : i_MEM_WDATA[23:16];

// SBUF write port (combinational drive of the registered RAM write).  ONE
// write statement, two sources behind this mux: the CPU's window store
// capture and the YMZ save leg.  They are time-disjoint - the leg only runs
// after the routine has pushed its "save done" handshake.
assign o_CP_SB_RDATA = sbuf_q;

always @* begin
    if (i_CP_SB_WE) begin
        sbuf_we = 1'b1;
        sbuf_wa = i_CP_SB_ADDR;
        sbuf_wd = i_CP_SB_WDATA;
    end else if (ymz_sbuf_we) begin
        sbuf_we = 1'b1;
        sbuf_wa = YMZ_BASE + {5'd0, o_YMZ_SS_ADDR};
        sbuf_wd = i_YMZ_SS_RDATA;
    end else if (per_sbuf_we) begin
        sbuf_we = 1'b1;
        sbuf_wa = PER_BASE + {3'd0, xi};
        sbuf_wd = per_rd;
    end else begin
        sbuf_we = w_sbuf;
        sbuf_wa = w_off[14:2];
        sbuf_wd = i_MEM_WDATA;
    end
end

// window read-side page select of the LATCHED unit
wire        win_rom  = !win_addr[16] && !win_addr[15];
wire        win_sbuf =  win_addr[16];

always @(posedge i_CLK) begin
    if (!i_RST_n) begin
        state        <= S_IDLE;
        o_NMI_n      <= 1'b1;
        o_NMI_AGENT  <= 1'b0;
        o_NMI_HOLD   <= 1'b1;
        inv_want     <= 1'b0;
        o_ERR        <= 8'd0;
        line_present <= 1'b1;
        entry_seen   <= 1'b0;
        hello        <= 1'b0;
        bye          <= 1'b0;
        pulse_cnt    <= 8'd0;
        tmo          <= 22'd0;
        fill_act     <= 1'b0;
        fill_left    <= 3'd0;
        fill_idx     <= 2'd0;
        win_act      <= 1'b0;
        win_addr     <= 17'd0;
        win_left     <= 5'd0;
        win_word     <= 32'd0;
        win_word2    <= 32'd0;
        win_ld       <= 2'd0;
        win_w2       <= 1'b0;
        rom_a        <= 11'd0;
        sbuf_ra      <= 13'd0;
        wr_act       <= 1'b0;
        wr_first     <= 1'b0;
        wr_off       <= 17'd0;
        cmd_save     <= 1'b0;
        cmd_rest     <= 1'b0;
        cmd_scr      <= 1'b0;
        cmd_tmo      <= 27'd0;
        restored     <= 1'b0;
        sd_job         <= 1'b0;
        sd_arm         <= 1'b0;
        o_SAVE_DONE    <= 1'b0;
        o_RESTORE_DONE <= 1'b0;
        o_SCRAM_DONE   <= 1'b0;
        o_SS_EMPTY     <= 1'b0;
        ystate            <= Y_IDLE;
        yi                <= 8'd0;
        yph               <= 2'd0;
        ysave             <= 1'b0;
        ytmo              <= 22'd0;
        ystart_save       <= 1'b0;
        ystart_rest       <= 1'b0;
        o_YMZ_FREEZE_CORE <= 1'b0;
        o_YMZ_FREEZE_ROM  <= 1'b0;
        o_YMZ_SS_ADDR     <= 8'd0;
        o_YMZ_SS_WE       <= 1'b0;
        o_YMZ_SS_WDATA    <= 32'd0;
        o_YMZ_SS_RESTORE  <= 1'b0;
        xstate            <= X_IDLE;
        xi                <= 10'd0;
        xph               <= 2'd0;
        xsave             <= 1'b0;
        xtmo              <= 22'd0;
        xstart_save       <= 1'b0;
        xstart_rest       <= 1'b0;
        o_PER_ADDR        <= 10'd0;
        o_PER_WDATA       <= 32'd0;
        o_ND_SS_WE        <= 1'b0;
        o_BL_SS_WE        <= 1'b0;
        o_CL_SS_WE        <= 1'b0;
        pstate            <= P_IDLE;
        psave             <= 1'b0;
        pstart_save       <= 1'b0;
        pstart_rest       <= 1'b0;
        ptmo              <= 27'd0;
        cmd_rest_p        <= 1'b0;
        o_CP_GO           <= 1'b0;
        o_CP_LOAD         <= 1'b0;
    end else begin
        // --- line presence tracking (any fill of the vector line) ---
        if (vec_fill_req) line_present <= 1'b1;
        if (i_INV_DONE && !i_INV_DIRTY) line_present <= 1'b0;

        // --- window overlay: reads (always armed; harmless outside a pause) ---
        // EREQ announces the unit one edge early: the RAM row is addressed at
        // the REQ edge, q valid one cycle after REQ, first pop >= 1.5 CKIO later
        if (i_MEM_EREQ && !i_MEM_EWR && eaddr_win) begin
            rom_a   <= i_MEM_EADDR[12:2];
            sbuf_ra <= i_MEM_EADDR[14:2];
        end
        // REQ: latch the unit and re-aim the RAM at the NEXT word, so a
        // misaligned unit's second beat has a word to come from.  win_ld then
        // captures rom_q/sbuf_q on two consecutive edges: the start word at
        // REQ+1 and the next word at REQ+2, both long before the first pop
        // (>= 1.5 CKIO = 3 core cycles after REQ).
        if (win_ld != 2'd0) win_ld <= win_ld + 2'd1;
        if (win_ld == 2'd1) begin
            if (win_rom)  win_word <= rom_q;
            if (win_sbuf) win_word <= sbuf_q;
        end
        if (win_ld == 2'd2) begin
            if (win_rom)  win_word2 <= rom_q;
            if (win_sbuf) win_word2 <= sbuf_q;
            win_ld <= 2'd0;
        end
        if (req_rd && addr_win) begin
            win_act  <= 1'b1;
            win_addr <= i_MEM_ADDR[16:0];
            win_left <= i_MEM_LEN;
            win_w2   <= 1'b0;
            win_ld   <= 2'd1;
            rom_a    <= i_MEM_ADDR[12:2] + 11'd1;
            sbuf_ra  <= i_MEM_ADDR[14:2] + 13'd1;
            case (i_MEM_ADDR[16:2])
                15'h2001: win_word <= w_aa_addr;         // 0x08004
                15'h2002: win_word <= w_aa_data;         // 0x08008
                default:  win_word <= w_status;          // 0x08000 (and reg aliases)
            endcase
        end
        if (win_act && i_MEM_DE && !i_MEM_WR) begin
            win_addr <= win_addr + 17'd2;
            if (win_addr[1]) win_w2 <= 1'b1;   // this beat closed a longword
            win_left <= win_left - 5'd1;
            if (win_left <= 5'd1) win_act <= 1'b0;
        end

        // --- window overlay: writes (SBUF capture + the handshake pushes) ---
        if (w_start) begin
            win_act  <= 1'b0;                    // a write unit owns the DE pulses
            wr_act   <= 1'b1;
            wr_off   <= i_MEM_ADDR[16:0];
            wr_first <= 1'b1;
        end
        else if (i_MEM_REQ) wr_act <= 1'b0;      // any other unit ends ours
        if (w_push) wr_first <= 1'b0;
        if (w_hsk) begin
            case (w_hval)
                8'd1: hello <= 1'b1;
                8'd2: bye   <= 1'b1;
                8'd3: begin cmd_save <= 1'b0; ystart_save <= 1'b1; end
                8'd4: begin cmd_rest <= 1'b0; ystart_rest <= 1'b1; restored <= 1'b1; end
                8'd5: begin cmd_scr  <= 1'b0; o_SCRAM_DONE   <= 1'b1; end
                default: ;
            endcase
        end

        // --- state commands: latched only while the routine is parked ---
        if (parked) begin
            if (i_SAVE_REQ    && !cmd_save) begin cmd_save <= 1'b1; o_SAVE_DONE    <= 1'b0; end
            if (i_RESTORE_REQ && !cmd_rest && !cmd_rest_p) begin
                cmd_rest_p     <= 1'b1;         // memory first, routine after
                pstart_rest    <= 1'b1;
                o_RESTORE_DONE <= 1'b0;
                o_SS_EMPTY     <= 1'b0;
            end
            if (i_SCRAM_REQ   && !cmd_scr ) begin cmd_scr  <= 1'b1; o_SCRAM_DONE   <= 1'b0; end
        end
        if (!cmd_any) cmd_tmo <= 27'd0;
        else begin
            cmd_tmo <= cmd_tmo + 27'd1;
            if (cmd_tmo == 27'h7FF_FFFF) begin
                if (cmd_save || cmd_scr) o_ERR[6] <= 1'b1;   // save/scramble never acked
                if (cmd_rest)            o_ERR[7] <= 1'b1;   // restore never acked
            end
        end

        // --- vector fill overlay ---
        if (fill_act && i_MEM_DE && !i_MEM_WR) begin
            fill_idx  <= fill_idx + 2'd1;
            fill_left <= fill_left - 3'd1;
            if (fill_left <= 3'd1) fill_act <= 1'b0;
        end

        // --- pause sequencer ---
        case (state)
            S_IDLE: begin
                o_NMI_n     <= 1'b1;
                o_NMI_AGENT <= 1'b0;
                o_NMI_HOLD  <= 1'b1;
                hello       <= 1'b0;
                bye         <= 1'b0;
                entry_seen  <= 1'b0;
                tmo         <= 22'd0;
                if (i_PAUSE_REQ) begin
                    if (!vec_ok)           o_ERR[0] <= 1'b1;  // VBR not in CS3 / unaligned
                    // DMAC transfer-end arming term: a channel that has
                    // finished its count but whose DE is still set cannot be
                    // snapshotted (CHCR.TE is write-0-only, see i_DMAC_DETE);
                    // likewise a pending TMU interrupt (see i_TMU_REQ).
                    // Stay in S_IDLE and re-evaluate every cycle; there is no
                    // free o_ERR bit and none is wanted - a game that never
                    // clears DE is caught by the caller's park timeout.
                    else if (!arm_block) state <= S_INV;
                end
            end

            S_INV: begin
                // `restored` is cleared HERE, not in S_IDLE.  The routine
                // pushes its "bye" handshake BEFORE it reads STATUS bit 4 to
                // choose its exit tail, and that push drops the agent into
                // S_IDLE within two cycles while the routine's next window
                // read is ~3 us away (P2, uncached).  Clearing the bit in
                // S_IDLE therefore made bit 4 read 0 on EVERY load, the
                // post-restore tail never ran, and TSTR/DMAOR were never put
                // back - measured 2026-09-17: the TMU stayed stopped after a
                // load (TCNT0/TCNT1 frozen at their saved values 12 frames
                // later).  Clearing it at the start of the NEXT park keeps the
                // bit readable for the whole exit and still gives every park a
                // fresh flag.
                restored <= 1'b0;
                inv_want <= 1'b1;
                if (inv_taken) begin
                    inv_want <= 1'b0;
                    state    <= S_INV_WAIT;
                    tmo      <= 22'd0;
                end
            end

            S_INV_WAIT: begin
                tmo <= tmo + 22'd1;
                if (i_INV_DONE) begin
                    if (i_INV_DIRTY) begin
                        o_ERR[1] <= 1'b1;               // P1 is write-through: never expected
                        state    <= S_INV;
                    end else begin
                        state     <= S_DTE;
                    end
                end else if (tmo == 22'd256) begin
                    o_ERR[5] <= 1'b1;                   // no DONE: re-request
                    state    <= S_INV;
                end
            end

            S_DTE: begin
                // The invalidate is done and the NMI pulse is next.  That
                // pulse is the point of no return for the DMAC: the INTC's
                // NMI edge sets DMAOR.NMIF, which drops every ch_en, so the
                // channel registers the routine will read are frozen from
                // there on.  Hold the pulse while any channel has DE=1 and
                // TE=1 (i_DMAC_DETE): CHCR.TE is hardware-set and
                // write-0-only, so such a CHCR cannot be written back into a
                // machine whose TE is 0 - the restore would re-enable the
                // channel with DMATCR=0 and it would wrap into a runaway
                // burst.  S_IDLE checks the same term, but the invalidate
                // wait in between is hundreds of microseconds long and the
                // window opens inside it (measured 2026-09-19: request at
                // 311.974 ms with DE&TE=0, park at 312.219 ms with
                // CHCR0=0x4423), so this is the check that closes the hazard.
                // A pending TMU interrupt (i_TMU_REQ) is held the same way:
                // TCR.UNF/ICPF are write-0-only, so the restore could not
                // re-raise it; the game's handler clears it shortly.
                // A game refill of the vector line during the wait is caught
                // by line_present in S_WAIT_VEC, which re-invalidates.
                if (!arm_block) begin
                    state     <= S_NMI;
                    pulse_cnt <= 8'd0;
                end
            end

            S_NMI: begin
                // low for 16 cycles then high: exactly one edge of each polarity,
                // so ICR0.NMIE=0 (falling) and =1 (rising) both latch one request.
                // hold stays up until the INTC's 2-FF sync + edge detect have
                // surely latched the request (>= 8 cycles after the first edge).
                o_NMI_AGENT <= 1'b1;
                pulse_cnt   <= pulse_cnt + 8'd1;
                o_NMI_n     <= (pulse_cnt >= 8'd16);
                // prefetch the trampoline (ROM words TR_WORD..+3) while the pin
                // pulses; rom_a lands at edge N, rom_q at N+1, capture trails by 2
                if (pulse_cnt < 8'd4) rom_a <= TR_WORD + {9'd0, pulse_cnt[1:0]};
                if (pulse_cnt >= 8'd2 && pulse_cnt <= 8'd5) tr[pulse_cnt[1:0] - 2'd2] <= rom_q;
                if (pulse_cnt == 8'd31) begin
                    state      <= S_WAIT_VEC;
                    entry_seen <= 1'b0;
                    tmo        <= 22'd0;
                end
            end

            S_WAIT_VEC: begin
                // release the accept hold only while the line is provably absent;
                // a game refill re-raises it and we invalidate again
                o_NMI_HOLD <= line_present;
                inv_want   <= line_present;             // a game refill: invalidate again
                // OUR fill: a vector-line fill whose CRITICAL WORD IS THE LINE
                // BASE, while the hold is released.  The critical-word term is
                // what makes the fill ours: the NMI redirect sets PC = VBR+0x600
                // exactly (vec_ok proves the line is 16-byte aligned), so our
                // entry fetch always misses at offset 0.  A fill of the same line
                // at offset 4/8/C belongs to somebody ELSE walking through it -
                // measured 2026-09-17: a maskable interrupt accepted a few cycles
                // before our invalidate is already executing the game's real
                // handler AT VBR+0x600; our invalidate then pulls the line out
                // from under it, and its next sequential fetch (offset 8) took the
                // trampoline, executed the literal a0f00000 as an instruction and
                // reset-liked the SH-3 (general exception under BL=1) into the NOR
                // reset vector.  Such a fill is left to the pump - the handler gets
                // its real instructions - and only re-arms the invalidate through
                // line_present, so our NMI still waits for a clean line.
                if (vec_fill_req && !o_NMI_HOLD && (i_MEM_ADDR[3:2] == 2'd0)) begin
                    if (i_MEM_LEN == 5'd4) begin
                        inv_want  <= 1'b0;
                        fill_act  <= 1'b1;
                        fill_left <= 3'd4;
                        fill_idx  <= 2'd0;
                        o_NMI_HOLD <= 1'b1;
                        state     <= S_FILL;
                    end else begin
                        o_ERR[2] <= 1'b1;      // line base, but not a 16-byte fill
                    end
                end
                tmo <= tmo + 22'd1;
                if (tmo == 22'd409_600) begin
                    o_ERR[3] <= 1'b1;                    // 4 ms without our fill
                    tmo      <= 22'd0;
                end
            end

            S_FILL: begin
                if (!fill_act) begin
                    state <= S_RUN;
                    tmo   <= 22'd0;
                end
            end

            S_RUN: begin
                // the routine spins on STATUS.bit0 (= i_PAUSE_REQ) and pets the WDT
                if (!hello) begin
                    tmo <= tmo + 22'd1;
                    if (tmo == 22'd409_600) o_ERR[4] <= 1'b1;   // no hello in 4 ms
                end
                if (bye) state <= S_EXIT;
            end

            S_EXIT: begin
                // the routine invalidated the trampoline line itself before RTE;
                // stay conservative in our tracking until the next invalidate
                line_present <= 1'b1;
                o_NMI_AGENT  <= 1'b0;
                state        <= S_IDLE;
            end

            default: state <= S_IDLE;
        endcase

        //--------------------------------------------------------------
        // YMZ770C leg
        //--------------------------------------------------------------
        case (ystate)
            Y_IDLE: begin
                o_YMZ_FREEZE_CORE <= o_PAUSED;
                o_YMZ_FREEZE_ROM  <= o_PAUSED;
                ytmo <= 22'd0;
                yi   <= 8'd0;
                yph  <= 2'd0;
                if (ystart_save) begin
                    ystart_save <= 1'b0;
                    ysave  <= 1'b1;
                    ystate <= Y_ARM;
                end else if (ystart_rest) begin
                    ystart_rest <= 1'b0;
                    ysave  <= 1'b0;
                    o_YMZ_FREEZE_CORE <= 1'b1;   // stays frozen through the leg
                    o_YMZ_FREEZE_ROM  <= 1'b0;   // the refill needs the ROM path
                    ystate <= Y_WR;
                end
            end

            // let the core run to a coherent instant, then stop it there
            Y_ARM: begin
                o_YMZ_FREEZE_CORE <= 1'b0;
                o_YMZ_FREEZE_ROM  <= 1'b0;
                ytmo <= ytmo + 22'd1;
                if (i_YMZ_SS_SAFE || (ytmo == 22'h3F_FFFF)) begin
                    o_YMZ_FREEZE_CORE <= 1'b1;
                    o_YMZ_FREEZE_ROM  <= 1'b1;
                    yi     <= 8'd0;
                    yph    <= 2'd0;
                    ystate <= Y_RD;
                end
            end

            // image -> SBUF; o_YMZ_SS_ADDR is registered, so the word is
            // valid on the next edge and written on that same edge
            Y_RD: begin
                if (yph == 2'd0) begin
                    o_YMZ_SS_ADDR <= yi;
                    yph <= 2'd1;
                end else begin
                    yph <= 2'd0;
                    yi  <= yi + 8'd1;
                    if (yi == 8'(YMZ_WORDS-1)) ystate <= Y_END;
                end
            end

            // SBUF -> image.  sbuf_ra is aimed at phase 0, sbuf_q is valid at
            // phase 2, the write strobe rides phase 3.
            Y_WR: begin
                yph <= yph + 2'd1;
                if (yph == 2'd2) begin
                    o_YMZ_SS_ADDR  <= yi;
                    o_YMZ_SS_WDATA <= sbuf_q;
                    o_YMZ_SS_WE    <= 1'b1;
                end
                if (yph == 2'd3) begin
                    o_YMZ_SS_WE <= 1'b0;
                    yi <= yi + 8'd1;
                    if (yi == 8'(YMZ_WORDS-1)) ystate <= Y_REST;
                end
            end

            Y_REST: begin
                o_YMZ_SS_RESTORE <= 1'b1;
                ytmo   <= 22'd0;
                ystate <= Y_WAIT;
            end

            // the core's own sequencer replays the stream sets and waits for
            // the frontend to refill every live stream
            Y_WAIT: begin
                o_YMZ_SS_RESTORE <= 1'b0;
                ytmo <= ytmo + 22'd1;
                if ((ytmo > 22'd8 && !i_YMZ_SS_BUSY) || (ytmo == 22'h3F_FFFF))
                    ystate <= Y_END;
            end

            Y_END: begin
                o_YMZ_FREEZE_CORE <= o_PAUSED;
                o_YMZ_FREEZE_ROM  <= o_PAUSED;
                // a SAVE goes on to the peripheral image and then the
                // memory copy; a RESTORE's devices and memory both came
                // back before the routine ran, so it is simply done
                if (ysave) xstart_save   <= 1'b1;
                else       o_RESTORE_DONE <= 1'b1;
                ystate <= Y_IDLE;
            end

            default: ystate <= Y_IDLE;
        endcase

        //--------------------------------------------------------------
        // peripheral snapshot leg
        //--------------------------------------------------------------
        case (xstate)
            X_IDLE: begin
                o_PER_ADDR <= 10'd0;        // hands the NAND its read port back
                xi   <= 10'd0;
                xph  <= 2'd0;
                xtmo <= 22'd0;
                if (xstart_save) begin
                    xstart_save <= 1'b0;
                    xsave  <= 1'b1;
                    xstate <= X_ARM;
                end else if (xstart_rest) begin
                    xstart_rest <= 1'b0;
                    xsave  <= 1'b0;
                    xstate <= X_WR;
                end
            end

            // the NAND's page fill / program / erase trains are all short
            // and the parked CPU starts no new one, so this always closes
            X_ARM: begin
                xtmo <= xtmo + 22'd1;
                if (i_ND_SS_SAFE) xstate <= X_RD;
`ifndef SYNTHESIS
                else if (xtmo == 22'd409_600)
                    $display("[sa] WARNING peripheral arm still waiting (NAND busy) t=%0t", $time);
`endif
            end

            // image -> SBUF.  phase 0 aims the device, phase 1 is the
            // registered array read, phase 2 captures (the SBUF write is
            // the source mux above).
            X_RD: begin
                if (xph == 2'd0) begin
                    o_PER_ADDR <= xi;
                    xph <= 2'd1;
                end else if (xph == 2'd1) begin
                    xph <= 2'd2;
                end else begin
                    xph <= 2'd0;
                    xi  <= xi + 10'd1;
                    if (xi == 10'(PER_WORDS-1)) xstate <= X_END;
                end
            end

            // SBUF -> image.  sbuf_ra is aimed at phase 0, sbuf_q is valid
            // at phase 2, the write strobe rides phase 3.
            X_WR: begin
                xph <= xph + 2'd1;
                if (xph == 2'd2) begin
                    o_PER_ADDR  <= xi;
                    o_PER_WDATA <= sbuf_q;
                    o_ND_SS_WE  <= xi_nand;
                    o_BL_SS_WE  <= xi_blit;
                    o_CL_SS_WE  <= xi_cpld;
                end
                if (xph == 2'd3) begin
                    o_ND_SS_WE <= 1'b0;
                    o_BL_SS_WE <= 1'b0;
                    o_CL_SS_WE <= 1'b0;
                    xi <= xi + 10'd1;
                    if (xi == 10'(PER_WORDS-1)) xstate <= X_END;
                end
            end

            X_END: begin
                o_PER_ADDR <= 10'd0;
                if (xsave) pstart_save <= 1'b1;   // now copy memory + SBUF
                else begin
                    cmd_rest_p <= 1'b0;
                    cmd_rest   <= 1'b1;           // now the routine may reload
                end
                xstate <= X_IDLE;
            end

            default: xstate <= X_IDLE;
        endcase

        //--------------------------------------------------------------
        // memory copy leg
        //--------------------------------------------------------------
        o_CP_GO <= 1'b0;
        sd_arm  <= 1'b0;
        case (pstate)
            P_IDLE: begin
                ptmo <= 27'd0;
                if (pstart_save) begin
                    pstart_save <= 1'b0;
                    psave  <= 1'b1;
                    pstate <= P_ARM;
                end else if (pstart_rest) begin
                    pstart_rest <= 1'b0;
                    psave  <= 1'b0;
                    pstate <= P_ARM;
                end
            end

            P_ARM: begin
                ptmo <= ptmo + 27'd1;
                if (parked && !i_BLIT_BUSY && (ystate == Y_IDLE)
                    && o_YMZ_FREEZE_CORE && o_YMZ_FREEZE_ROM) begin
                    o_CP_GO   <= 1'b1;
                    o_CP_LOAD <= !psave;
                    sd_job    <= psave & i_SS_SD;   // the engine latches i_HDR_EN
                    pstate    <= P_RUN;             //   off this same edge
                end
`ifndef SYNTHESIS
                else if (ptmo == 27'd10_240_000)          // 100 ms
                    $display("[sa] WARNING copy arm still waiting: blit=%b ystate=%0d parked=%b t=%0t",
                             i_BLIT_BUSY, ystate, parked, $time);
`endif
            end

            P_RUN: if (i_CP_DONE) begin
                // the SD hold arms HERE: the payload, the SBUF image and the
                // two chunk headers are all in DDR3, so Main's next 1 Hz poll
                // is the one that starts the file write
                sd_arm <= psave & sd_job;
                if (psave)           o_SAVE_DONE <= 1'b1;
                else if (i_CP_EMPTY) begin
                    // refused before a single live word was touched: drop the
                    // command, leave `restored` clear, and let the routine
                    // exit the park exactly as it would after a plain pause
                    cmd_rest_p     <= 1'b0;
                    o_SS_EMPTY     <= 1'b1;
                    o_RESTORE_DONE <= 1'b1;
                end
                else                 xstart_rest <= 1'b1;   // devices, then routine
                pstate <= P_IDLE;
            end

            default: pstate <= P_IDLE;
        endcase

        // the leg owns the SBUF read port while it reloads the image; the
        // parked routine only reads the register page and the ROM in that
        // window, so nothing else needs sbuf_q.  Last assignment wins.
        if (ymz_ra_own) sbuf_ra <= YMZ_BASE + {5'd0, yi};
        if (per_ra_own) sbuf_ra <= PER_BASE + {3'd0, xi};
        if (i_CP_SB_RD) sbuf_ra <= i_CP_SB_ADDR;
    end
end

`ifndef SYNTHESIS
// A window write unit must produce exactly ONE logical 32-bit push on the
// narrow CS0 port (Transaction Port Guide sect.6 A8).  Anything else would
// silently drop or duplicate an SBUF word, so it is reported loudly.
always @(posedge i_CLK) if (i_RST_n) begin
    if (i_MEM_DE && i_MEM_WR && w_own && !w_firstnw)
        $display("[sa] WARNING extra write push on the window unit at off=%05x t=%0t",
                 w_off, $time);
end
`endif

endmodule
`default_nettype wire
