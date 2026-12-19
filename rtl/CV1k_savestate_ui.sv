`default_nettype none
//============================================================================
// CV1k_savestate_ui.sv - save-state OSD / hotkey front end   [step 5]
//
// MiSTer glue, deliberately OUT of the portable core top: it speaks OSD
// status bits, ps2_key scancodes, joystick bits and hps_io's status_set /
// info_req faces, none of which the CV1000 knows about.
// ikacore_CV1k_emu.sv instantiates it; sim/tb/tb_ssui.sv is its unit bench.
//
// What it owns:
//
//   * the request sources - the two OSD pulse items (R in the CONF_STR, so
//     Main raises the status bit while the menu is still open and drops it
//     again), the KEYBOARD hotkeys F1/F2 (load slot 1/2) and Alt+F1/Alt+F2
//     (save), and the JOYSTICK chords off the J1 "Save State" button
//     (Arcade-IGSPGM pattern).  Both hotkey families only count with the OSD
//     CLOSED, because that is the only time Main forwards ps2_key to a core
//     at all, and a menu keypress must never be a save;
//   * the pad path.  USER 2026-09-24: the joystick chords match
//     Arcade-IGSPGM EXACTLY, and PGM does NOT mask the D-pad or Start of
//     the SS-holding pad from the game - so neither do we.  o_PADn is
//     i_PADn[11:0] straight through, and the ports stay only so the
//     wrapper's chain (merge -> here -> coin one-shot -> core) is unchanged;
//   * the SELF-PARK.  i_SAVE_REQ / i_RESTORE_REQ are only latched by the
//     agent while the SH-3 is already parked, so a request ORs its own hold
//     into the pause request, waits for o_PAUSED, fires ONE pulse, and
//     releases the hold when the agent reports done.  If the OSD pause
//     already has the game parked this changes nothing;
//   * the slot, pushed back into the OSD through status_set/status_in when a
//     hotkey moved it, so the menu never disagrees with the core;
//   * the info popups, as an index into the CONF_STR `I,` list;
//   * a 500 ms cooldown after every HOTKEY-initiated job (keyboard or
//     joystick).  OSD items are exempt - the menu is a deliberate act.
//
// The SD toggle is not logic: it is a status bit that rides straight into
// the copy engine's header enable, so it is not a port of this module.
//
// NOTE (2026-09-18): the hold that keeps the game parked while Main writes
// the .ss files to the SD card is NOT here.  It is done in software by the
// already-parked SH-3 (sim/stateagent/ss_pause.S), off a one-flop HPS
// heartbeat routed to an HS3 GPIO pin - see docs/savestate_ui_and_persistence.md
// "SD write hold".  This module releases ss_park as soon as the agent
// reports DONE, exactly as before.
//============================================================================
module CV1k_savestate_ui #(
    parameter integer SLOT_BIT = 35,        // status bit of the slot selector
    // info-list indices (1-based, the CONF_STR "I," order)
    parameter [7:0] INFO_SAVED1 = 8'd1,
    parameter [7:0] INFO_SAVED2 = 8'd2,
    parameter [7:0] INFO_LOAD1  = 8'd3,
    parameter [7:0] INFO_LOAD2  = 8'd4,
    parameter [7:0] INFO_EMPTY  = 8'd5,
    parameter [7:0] INFO_FAIL   = 8'd6,
    parameter [7:0] INFO_HELP   = 8'd7,     // "Load=DPAD Up|Save=Down|Slot=L+R"
    // help-popup timeout while Save State is held alone.  PGM counts
    // 2^24 cycles of its 53.6 MHz clk_sys (0.31 s); 2^25 at 102.4 MHz is
    // 0.328 s - the same feel.
    parameter [25:0] INFO_TMO   = 26'd33_554_432,
    // job watchdog: a full SAVE is ~0.49 s and a LOAD ~0.43 s of copy plus
    // the ~14 ms CPU dump, so 2 s is a wide margin at 102.4 MHz
    parameter [27:0] JOB_TMO    = 28'd204_800_000,
    // hotkey cooldown: 500 ms at 102.4 MHz, counted from the END of a
    // hotkey-initiated job.  A fat-fingered chord cannot chain two jobs.
    parameter [25:0] HK_COOL    = 26'd51_200_000
)(
    input  wire         i_CLK,
    input  wire         i_RST_n,

    // ---- framework side ----
    input  wire         i_OSD_OPEN,      // OSD_STATUS: the menu is on screen
    input  wire [127:0] i_STATUS,        // hps_io status word (push-back source)
    input  wire         i_OSD_SAVE,      // "Save state" pulse item
    input  wire         i_OSD_LOAD,      // "Load state" pulse item
    input  wire         i_OSD_SLOT,      // "Savestate slot": 0 = slot 1
    input  wire         i_AUTOINC,       // "Autoincrement Slot": bump after a save
    input  wire         i_PAUSE_OSD,     // "Pause in OSD" & OSD_STATUS
    input  wire [10:0]  i_PS2_KEY,       // {toggle, pressed, extended, code}

    // ---- pads: raw merged in, game-facing out ----
    // Bit order is the wrapper's J1 line, i.e. the MiSTer joystick order:
    //   [0]R [1]L [2]D [3]U [4]B1 [5]B2 [6]B3 [7]B4 [8]Start [9]Coin
    //   [10]Test [11]Service [12]Save State
    input  wire [12:0]  i_PAD1,
    input  wire [12:0]  i_PAD2,
    output wire [11:0]  o_PAD1,
    output wire [11:0]  o_PAD2,
    // keyboard chord shaping: LAlt/RAlt is P1 button 2 in the MAME map, so
    // once Alt+F1/F2 has LANDED the wrapper drops key1[5] until Alt breaks
    output reg          o_KB_B2_MASK,

    // ---- state-agent side ----
    input  wire         i_PAUSED,        // agent o_PAUSED (the SH-3 is parked)
    input  wire         i_SAVE_DONE,
    input  wire         i_RESTORE_DONE,
    input  wire         i_SS_EMPTY,      // the restore was refused: empty slot
    input  wire [7:0]   i_SA_ERR,        // agent sticky error flags

    output wire         o_PAUSE_REQ,     // -> core i_PAUSE_REQ
    output reg          o_SAVE_REQ,      // 1-cycle pulse, only while parked
    output reg          o_RESTORE_REQ,
    output wire         o_SLOT,          // -> core i_SS_SLOT

    // ---- OSD feedback ----
    output reg          o_STATUS_SET,
    output reg [127:0]  o_STATUS_IN,
    output reg          o_INFO_REQ,
    output reg  [7:0]   o_INFO
);

wire hk_ok = !i_OSD_OPEN;

//------------------------------------------------------------------
// keyboard hotkeys.  ps2_key[10] toggles once per press/release event;
// PS/2 set-2 scancodes: F1 = 05, F2 = 06, Alt = 11 (Right Alt is the SAME
// code with the E0 extended flag, so Alt matches on the low 8 bits only -
// that is what the stock MiSTer savestate_ui.sv does, and it is why a
// right-hand Alt works).  F1/F2 keep the full 9-bit match.
//------------------------------------------------------------------
reg         tog_q;
reg         alt_held;
reg         k_f1, k_f2;
wire        pressed = i_PS2_KEY[9];
wire        ps2_ev  = (tog_q != i_PS2_KEY[10]);
wire        alt_ev  = ps2_ev && (i_PS2_KEY[7:0] == 8'h11);
wire        alt_brk = alt_ev && !pressed;

always @(posedge i_CLK) begin
    if (!i_RST_n) begin
        tog_q    <= 1'b0;
        alt_held <= 1'b0;
        k_f1     <= 1'b0;
        k_f2     <= 1'b0;
    end else begin
        tog_q <= i_PS2_KEY[10];
        k_f1  <= 1'b0;
        k_f2  <= 1'b0;
        if (alt_ev) alt_held <= pressed;
        else if (ps2_ev) begin
            case (i_PS2_KEY[8:0])
                9'h005: k_f1 <= pressed;                // F1
                9'h006: k_f2 <= pressed;                // F2
                default: ;
            endcase
        end
    end
end

//------------------------------------------------------------------
// joystick chords - Arcade-IGSPGM rtl/savestate_ui.sv, matched exactly
// (USER 2026-09-24).  The chord source is the OR of both pads, so either
// player's stick drives them; the direction is taken on its RISING edge so
// a held stick is one event.  NO Start is part of any chord.
//
//   SS + Down  -> SAVE to the current slot    SS + Right -> slot + 1
//   SS + Up    -> LOAD the current slot       SS + Left  -> slot - 1
//
// The slot moves are CLAMPED (PGM: `ss_base < 3` / `ss_base > 0`); we have
// two slots, so Right only fires on slot 1 and Left only on slot 2.
//------------------------------------------------------------------
wire [12:0] pad_any = i_PAD1 | i_PAD2;
reg  [12:0] pad_q;
always @(posedge i_CLK) pad_q <= i_RST_n ? pad_any : 13'd0;
wire [12:0] pad_re  = pad_any & ~pad_q;     // rising edges

wire        ss_hold = pad_any[12];
wire        jc_save = hk_ok && ss_hold && pad_re[2];    // Down
wire        jc_load = hk_ok && ss_hold && pad_re[3];    // Up

// PGM leaves the game's pad alone while Save State is held; so do we.
assign o_PAD1 = i_PAD1[11:0];
assign o_PAD2 = i_PAD2[11:0];

//------------------------------------------------------------------
// OSD pulse items: Main raises the bit and drops it again, so the request
// is the RISING edge.
//------------------------------------------------------------------
reg osd_sv_q, osd_ld_q, osd_sl_q;
wire osd_save = i_OSD_SAVE && !osd_sv_q;
wire osd_load = i_OSD_LOAD && !osd_ld_q;

//------------------------------------------------------------------
// job sequencer: park -> pulse -> wait -> popup -> release
//------------------------------------------------------------------
localparam [2:0] J_IDLE = 3'd0,
                 J_PARK = 3'd1,
                 J_REQ  = 3'd2,
                 J_SETL = 3'd3,
                 J_WAIT = 3'd4;

reg  [2:0]  jst;
reg         jload;                  // this job is a LOAD
reg         jslot;
reg         jhk;                    // this job came from a hotkey, not the OSD
reg         ss_park;                // our own hold on the pause request
reg  [27:0] jtmo;
reg         jbad;                   // a job that reported an agent error
reg  [25:0] cool;                   // hotkey cooldown, 0 = armed
reg  [7:0]  err_q;                  // sticky flags as they were at the start
reg  [25:0] iwait;                  // help-popup dwell while SS is held

assign o_PAUSE_REQ = i_PAUSE_OSD | ss_park;

wire cool_act = (cool != 26'd0);
wire hk_rdy   = !cool_act;

// keyboard: F1/F2 pick the slot as well as the job
wire kb_any   = hk_ok && (k_f1 || k_f2);
wire kb_slot  = k_f2;                       // F1 -> slot 1, F2 -> slot 2
wire kb_take  = kb_any && hk_rdy;
wire kb_save  = kb_take &&  alt_held;
wire kb_load  = kb_take && !alt_held;

wire hk_save  = kb_save || (jc_save && hk_rdy);
wire hk_load  = kb_load || (jc_load && hk_rdy);

//------------------------------------------------------------------
// the slot.  It follows the OSD selector; a keyboard hotkey or the
// left/right chord moves it and pushes the new value back into the menu.
// A slot chord is NOT a job, so the cooldown never blocks it.
//------------------------------------------------------------------
reg slot_r;
assign o_SLOT = slot_r;

// clamped slot chords: Right = +1 (only from slot 1), Left = -1 (only from
// slot 2).  At the end of the ladder PGM does nothing at all - no move, no
// status push, and the help counter is NOT reset.
wire  jc_sl2  = hk_ok && ss_hold && pad_re[0] && !slot_r;   // Right
wire  jc_sl1  = hk_ok && ss_hold && pad_re[1] &&  slot_r;   // Left

// "Autoincrement Slot": PGM bumps the slot on the SAVE chord itself, in the
// gamepad block, so it is a joystick-only behaviour and it happens whether
// or not the job later succeeds.  The job still runs on the OLD slot, since
// sel_now is sampled in the same cycle.
wire  jc_ainc = jc_save && hk_rdy && i_AUTOINC;

wire  sl_move = kb_take || jc_sl1 || jc_sl2 || jc_ainc;
wire  sl_new  = kb_take ? kb_slot : jc_ainc ? ~slot_r : jc_sl2;
wire  sel_now = kb_take ? kb_slot : slot_r;

//------------------------------------------------------------------
// the keyboard B2 mask.  LAlt/RAlt is P1 button 2 in the MAME map; once
// the chord has LANDED there is no reason to keep pressing it, so it is
// dropped for the rest of the hold.  The press BEFORE the chord lands is
// inherent to the standard MiSTer chord and cannot be taken back.
//------------------------------------------------------------------
always @(posedge i_CLK) begin
    if (!i_RST_n)                       o_KB_B2_MASK <= 1'b0;
    else if (kb_any && alt_held)        o_KB_B2_MASK <= 1'b1;
    else if (alt_brk)                   o_KB_B2_MASK <= 1'b0;
end

wire        job_req  = osd_save | osd_load | hk_save | hk_load;
wire        job_load = osd_load | hk_load;
wire        job_hk   = hk_save  | hk_load;
// A JOB that has already been ISSUED is never abandoned on an agent error
// bit.  Those bits are sticky and several of them mark a benign RETRY, not a
// fault - o_ERR[5] "invalidate re-requested", o_ERR[3] "4 ms without our
// fill", o_ERR[2] "line base, not a 16-byte fill" - and a busy game (real
// gameplay, or a screen with the NAND page stream live) raises them where an
// idle attract screen does not.  Abandoning the job DROPS `ss_park`, and the
// agent's copy engine owns the SH-3's SDRAM port for the WHOLE job
// (CV1k_sscopy.sv:91): the released CPU then reads zeros and reset-likes
// itself into the NOR reset vector.  That was the 2026-09-17 board report.
// The error term now only COLOURS the popup; the 2 s budget is the one
// backstop, and it is re-armed for the job in J_REQ so a slow park cannot
// eat the copy's share of it.  (The agent holds the routine parked while any
// leg runs - `job_busy` in CV1k_stateagent.sv - so even this backstop can no
// longer release the CPU under a running copy.)
wire        job_err  = (i_SA_ERR != err_q);
wire        fail_now = (jtmo == JOB_TMO);

always @(posedge i_CLK) begin
    if (!i_RST_n) begin
        osd_sv_q      <= 1'b0;
        osd_ld_q      <= 1'b0;
        osd_sl_q      <= 1'b0;
        slot_r        <= 1'b0;
        jst           <= J_IDLE;
        jload         <= 1'b0;
        jslot         <= 1'b0;
        jhk           <= 1'b0;
        ss_park       <= 1'b0;
        jtmo          <= 28'd0;
        jbad          <= 1'b0;
        cool          <= 26'd0;
        err_q         <= 8'd0;
        iwait         <= 26'd0;
        o_SAVE_REQ    <= 1'b0;
        o_RESTORE_REQ <= 1'b0;
        o_STATUS_SET  <= 1'b0;
        o_STATUS_IN   <= 128'd0;
        o_INFO_REQ    <= 1'b0;
        o_INFO        <= 8'd0;
    end else begin
        osd_sv_q      <= i_OSD_SAVE;
        osd_ld_q      <= i_OSD_LOAD;
        osd_sl_q      <= i_OSD_SLOT;
        o_SAVE_REQ    <= 1'b0;
        o_RESTORE_REQ <= 1'b0;
        o_STATUS_SET  <= 1'b0;
        o_INFO_REQ    <= 1'b0;

        if (cool_act) cool <= cool - 26'd1;

        // the menu moved the selector
        if (i_OSD_SLOT != osd_sl_q) slot_r <= i_OSD_SLOT;

        // a hotkey moved it: adopt it and tell the menu
        if (sl_move && (jst == J_IDLE)) begin
            slot_r                 <= sl_new;
            o_STATUS_IN            <= i_STATUS;
            o_STATUS_IN[SLOT_BIT]  <= sl_new;
            o_STATUS_SET           <= 1'b1;
        end

        // help popup: Save State held with no chord acted on for INFO_TMO
        // cycles (PGM's InfoWaitcnt, same 0.3 s feel).  Any chord re-arms
        // it; a clamped slot chord does nothing, exactly as in PGM.
        if (ss_hold && hk_ok && (jst == J_IDLE) && !job_req) begin
            if (jc_save || jc_load || jc_sl1 || jc_sl2)
                iwait <= 26'd0;
            else if (iwait == INFO_TMO) begin
                o_INFO     <= INFO_HELP;
                o_INFO_REQ <= 1'b1;
                iwait      <= 26'd0;
            end
            else iwait <= iwait + 26'd1;
        end
        else iwait <= 26'd0;

        case (jst)
        J_IDLE: if (job_req) begin
            jload   <= job_load;
            jslot   <= sel_now;
            jhk     <= job_hk;
            err_q   <= i_SA_ERR;
            ss_park <= 1'b1;            // self-park until the agent is done
            jtmo    <= 28'd0;
            jst     <= J_PARK;
        end

        // the agent only latches a command while the SH-3 is parked
        J_PARK: begin
            jtmo <= jtmo + 28'd1;
            if (i_PAUSED) jst <= J_REQ;
            else if (jtmo == JOB_TMO) begin
                o_INFO     <= INFO_FAIL;
                o_INFO_REQ <= 1'b1;
                ss_park    <= 1'b0;
                if (jhk) cool <= HK_COOL;
                jst        <= J_IDLE;
            end
        end

        J_REQ: begin
            o_SAVE_REQ    <= !jload;
            o_RESTORE_REQ <=  jload;
            jtmo          <= 28'd0;     // the job gets its own 2 s budget
            jbad          <= 1'b0;
            jst           <= J_SETL;
        end

        // one settling edge: the agent drops its DONE level on the same edge
        // it latches the command
        J_SETL: jst <= J_WAIT;

        J_WAIT: begin
            jtmo <= jtmo + 28'd1;
            if (job_err) jbad <= 1'b1;          // reported at the end, not acted on
            if (jload ? i_RESTORE_DONE : i_SAVE_DONE) begin
                o_INFO     <= (jbad | job_err) ? INFO_FAIL
                            : !jload      ? (jslot ? INFO_SAVED2 : INFO_SAVED1)
                            : i_SS_EMPTY  ? INFO_EMPTY
                            :               (jslot ? INFO_LOAD2  : INFO_LOAD1);
                o_INFO_REQ <= 1'b1;
                ss_park    <= 1'b0;
                if (jhk) cool <= HK_COOL;
                jst        <= J_IDLE;
            end
            else if (fail_now) begin
                o_INFO     <= INFO_FAIL;
                o_INFO_REQ <= 1'b1;
                ss_park    <= 1'b0;
                if (jhk) cool <= HK_COOL;
                jst        <= J_IDLE;
            end
        end

        default: jst <= J_IDLE;
        endcase
    end
end

endmodule
`default_nettype wire
