`default_nettype none
//============================================================================
// CV1k_rotscan.sv - rotated raster scanout DIRECT from blitter VRAM  [R10]
//
// R10 retires CV1k_rotate and its DDR3 triple buffer: the capture-
// transpose chain cost a structural frame (a frame's buffer only closed
// after blit_video had serialized it out) plus a 0..1-frame power-up
// phase against the free-running rotated raster - board-reported as a
// visible input-lag step with rotation on.  But the flipped frame
// already sits COMPLETE in VRAM the moment the game commits its vblank
// register writes, so this module reads the transpose directly from the
// blitter's own framebuffer and the rotated raster displays the SAME
// frame the analog face is displaying: rotation now adds zero frames.
//
// Correctness contract (user-accepted): the scanout registers
// (SCROLL_X/SCROLL_Y, contrast/brightness) are SHADOW-LATCHED once per
// frame at LATCH_LINE - ~1 ms after the vsync IRQ - instead of
// blit_video's per-line latch.  A game that writes them mid-frame (none
// observed; MAME survey) renders per-line on VGA and whole-frame here.
//
// Raster: the source timing TRANSPOSED - 262 dots x 407 lines on a local
// c102/16 dot CE, exactly 106,634 dots = the source frame, and PHASE-
// LOCKED to it: i_fsync (blit_video's o_vsync, source line 240 dot 0)
// snaps the counters to (0,0), so rotated line 0 sits at the source
// vblank entry and the active window (lines 32..351) opens ~1.4 source
// lines before VGA line 0 - the frame is complete in VRAM by then.
// After the first snap the wrap is naturally coincident (equal periods
// on the same clock); the lock assert below proves it every frame.
//
// Geometry (identical to the retired write-side transpose, R1..R8):
//   CW : rotated line L, pixel p  =  source (x = x0+L,     y = 239-p)
//   CCW: rotated line L, pixel p  =  source (x = x0+319-L, y = p)
// with x0 = 4*SCROLL_X[12:2] and the fetch-window wrap law of
// blit_video (per-4-px-beat & 8191; SCROLL_X[1:0] connects to nothing).
//
// Fetch: 8-px column STRIPS.  Strip s (rotated lines 8s..8s+7) = source
// words {sw, sw+1}, sw = x0/4 + (CW ? 2s : 78-2s), read once per source
// row: 240 two-beat bursts per strip, streamed through the harness rs
// client as ONE pipelined command train (req/ack level protocol, ~5 us
// tenure, video-class).  The lone wrap case (sw = 2047: the pair spans
// the 8192-px row seam) degrades that strip to 2x1-beat rows.  40
// strips/frame = 9.6k commands - the same command rate the R7 block
// writer paid, at 1/4 the data and no write pass at all.
//
// Scheduling is the proven R8b credit scheme at strip granularity: the
// frame marker (shadow-latch instant, LATCH_LINE) arms 3 credits and
// rewinds; one tick per strip boundary refunds one (cap 3); a capped
// tick SKIPS that strip whole (stale bank displayed, o_dbg_under
// saturating).  Issued strips run 1..3 ahead of the display strip, so
// the fill bank (strip mod 4) never touches the display-read bank; the
// display slack is a full strip period (327 us) against a ~5-30 us
// train.  The blitter is never throttled - the harness yields the rs
// stream to the video line client between bursts and the batch simply
// waits out the short train, exactly one more video-class tenant.
//
// Rotation off (i_ROT=0) is REQUEST-FREE: the marker arms zero credits,
// no tick toggles, the engine and both clients are dead silicon.
//============================================================================
module CV1k_rotscan #(
    parameter int unsigned HTOTAL_DOT = 262,   // = source VTOTAL
    parameter int unsigned HS_W       = 8,     // HS pulse dots 0..HS_W-1
    parameter int unsigned HACT_START = 16,
    parameter int unsigned VTOTAL     = 407,   // = source HTOTAL_DOT
    parameter int unsigned VS_W       = 3,     // VS pulse lines 0..VS_W-1
    parameter int unsigned VACT_START = 32,    // MUST be 0 mod 8 (strip grid)
    parameter int unsigned LATCH_LINE = 24,    // shadow latch + frame marker:
                                               // source line ~255 (~1 ms after
                                               // the vsync IRQ - the game's
                                               // register-write deadline), 8
                                               // rotated lines of vblank
                                               // prefetch before the window
    parameter [28:0] VRAM_BASE_W = 29'h0608_0000  // byte 0x3040_0000 >> 3
)(
    //------------------------------------------------------------------
    // c102 raster + video face (sampled at o_ce instants, same domain
    // as sys_top's scaler-input mux)
    //------------------------------------------------------------------
    input  wire        i_CLK,
    input  wire        i_RST_n,         // vid rail: raster time base
    input  wire        i_RST_PX_n,      // core rail: pixel DATA (a held
                                        // blitter scans out black under
                                        // live sync, like blit_video)
    input  wire        i_fsync,         // blit_video o_vsync: phase anchor
    input  wire [1:0]  i_ROT,           // 0=off / 1=CW / 2=CCW (quasi-static)
    input  wire [15:0] i_scroll_x,      // live blit_regs faces; shadow-
    input  wire [15:0] i_scroll_y,      //   latched below once per frame
    input  wire [4:0]  i_contrast,
    input  wire [3:0]  i_brightness,
    output reg         o_en,            // face live (frame-gated i_ROT!=0)
    output reg         o_ce,            // 6.4 MHz dot CE (1 i_CLK cycle)
    output reg  [7:0]  o_r, o_g, o_b,
    output reg         o_hs, o_vs,      // positive pulses
    output reg         o_de,

    //------------------------------------------------------------------
    // VRAM domain: DDR3 streaming read client (CV1k_ddr3_harness rs
    // port, R10 req/ack form: o_rd_req is a LEVEL, one burst per
    // i_rd_ack, addr/len advance the cycle after each ack)
    //------------------------------------------------------------------
    input  wire        i_CLK_VRAM,
    input  wire        i_RST_VRAM_n,
    output reg         o_rd_req,
    output reg  [28:0] o_rd_addr,       // burst start word address
    output reg  [7:0]  o_rd_len,        // 2 (1 on the row-seam strip)
    input  wire        i_rd_ack,
    input  wire        i_rd_dvld,
    input  wire [63:0] i_rd_data,
    output reg  [7:0]  o_dbg_under      // strips displayed stale, saturating
);

    localparam int unsigned VACT   = 320;   // rotated active lines
    localparam int unsigned HACT   = 240;   // rotated active px = source VACT
    localparam int unsigned STRIPS = 40;    // VACT / 8

    //------------------------------------------------------------------
    // c102 dot CE + raster counters, phase-locked to the source frame.
    // After the first snap the fsync instant coincides with the natural
    // wrap (equal 1,706,144-cycle periods on the same clock) - the snap
    // is then a no-op, proven by the lock check below.
    //------------------------------------------------------------------
    reg [3:0] div16;
    wire dot_ce = (div16 == 4'd15);

    reg [8:0] hcnt, vcnt;
    wire line_last = (hcnt == 9'(HTOTAL_DOT - 1));

    always_ff @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) begin
            div16 <= 4'd0;
            hcnt  <= 9'd0;
            vcnt  <= 9'd0;
        end
        else if (i_fsync) begin
            div16 <= 4'd0;
            hcnt  <= 9'd0;
            vcnt  <= 9'd0;
        end
        else begin
            div16 <= div16 + 4'd1;
            if (dot_ce) begin
                hcnt <= line_last ? 9'd0 : hcnt + 9'd1;
                if (line_last)
                    vcnt <= (vcnt == 9'(VTOTAL - 1)) ? 9'd0 : vcnt + 9'd1;
            end
        end
    end

    //------------------------------------------------------------------
    // once-per-frame shadow latch (LATCH_LINE dot 0) + the two payload-
    // free scheduling toggles: fm_t = frame marker (rewind + arm), lt_t
    // = one tick per strip boundary.  The shadows are the user-directed
    // "duplicated position registers": one coherent c102 sample of the
    // live regs, quasi-static for the whole frame that consumes them.
    //------------------------------------------------------------------
    reg        cw_q;
    reg [10:0] sxw_q;                  // SCROLL_X[12:2] = x0 word column
    reg [11:0] row0_q;                 // SCROLL_Y[11:0]
    reg [4:0]  con_q;
    reg [3:0]  bri_q;
    reg        fm_t, lt_t;

    wire [8:0] act_l    = vcnt - 9'(VACT_START);   // rotated active line index
    wire       line_act = (vcnt >= 9'(VACT_START))
                       && (vcnt <  9'(VACT_START + VACT));

    always_ff @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) begin
            o_en  <= 1'b0;
            cw_q  <= 1'b0;
            sxw_q <= 11'd0;
            row0_q<= 12'd0;
            con_q <= 5'd0;
            bri_q <= 4'd0;
            fm_t  <= 1'b0;
            lt_t  <= 1'b0;
        end
        else if (dot_ce && hcnt == 9'd0) begin
            if (vcnt == 9'(LATCH_LINE)) begin
                o_en   <= (i_ROT != 2'd0);
                cw_q   <= (i_ROT == 2'd1);
                sxw_q  <= i_scroll_x[12:2];
                row0_q <= i_scroll_y[11:0];
                con_q  <= i_contrast;
                bri_q  <= i_brightness;
                fm_t   <= ~fm_t;
            end
            else if (o_en && line_act && act_l[2:0] == 3'd0)
                lt_t <= ~lt_t;
        end
    end

    //------------------------------------------------------------------
    // VRAM-domain strip fetch engine.  R8b credit skeleton: the marker
    // latches the shadow set (quasi-static crossing behind its own
    // toggle), arms 3 credits, rewinds sfetch; a tick refunds a credit
    // (cap 3) or - capped - skips that strip whole.  One strip at a
    // time: 240 bursts streamed on req/ack, then drain to outst==0
    // before the next (one f2sdram latency per strip, ~0.3 us, so
    // return-order bookkeeping stays a single beat counter).
    //------------------------------------------------------------------
    reg        fbusy;
    reg [2:0]  fm_s, lt_s;
    reg [1:0]  pending;
    reg [5:0]  sfetch;                 // next strip to fetch, 0..STRIPS
    reg        v_cw;
    reg [10:0] v_sxw;
    reg [11:0] v_row0;
    reg [1:0]  fbank;
    reg [7:0]  rcnt;                   // source row being issued, 0..239
    reg        rphase;                 // seam strip: second (word-0) burst
    reg [10:0] sw;                     // strip word column
    reg        sw_seam;                // sw == 2047: pair spans the row seam
    reg [9:0]  outst;                  // beats commanded, not yet returned
    reg [9:0]  rbeat;                  // RAM write pointer {row,word}

    wire fm_ev = fm_s[2] ^ fm_s[1];
    wire lt_ev = lt_s[2] ^ lt_s[1];

    wire [10:0] swx = v_sxw + (v_cw ? {4'd0, sfetch, 1'b0}
                                    : (11'd78 - {4'd0, sfetch, 1'b0}));
    wire [11:0] arow_c = v_row0 + {4'd0, rcnt};            // & 4095 natural
    wire [11:0] arow_n = v_row0 + {4'd0, rcnt} + 12'd1;

    wire strip_avail = (sfetch < 6'(STRIPS));
    wire skip  = lt_ev && strip_avail && (pending == 2'd3);
    wire grant = lt_ev && strip_avail && (pending != 2'd3);
    wire start = !fbusy && !skip && strip_avail && (pending != 2'd0 || grant);

    always_ff @(posedge i_CLK_VRAM or negedge i_RST_VRAM_n) begin
        if (!i_RST_VRAM_n) begin
            fbusy   <= 1'b0;
            fm_s    <= 3'b000;
            lt_s    <= 3'b000;
            pending <= 2'd0;
            sfetch  <= 6'd0;
            v_cw    <= 1'b0;
            v_sxw   <= 11'd0;
            v_row0  <= 12'd0;
            fbank   <= 2'd0;
            rcnt    <= 8'd0;
            rphase  <= 1'b0;
            sw      <= 11'd0;
            sw_seam <= 1'b0;
            outst   <= 10'd0;
            rbeat   <= 10'd0;
            o_rd_req  <= 1'b0;
            o_rd_addr <= 29'd0;
            o_rd_len  <= 8'd2;
            o_dbg_under <= 8'd0;
        end
        else begin
            fm_s <= {fm_s[1:0], fm_t};
            lt_s <= {lt_s[1:0], lt_t};

            // in-order return / command accounting.  An ack may land the
            // cycle after an abort dropped the req (the harness sampled
            // the old level) - it is counted regardless, so the drain
            // gate below can never lose a beat.
            if (i_rd_ack)
                outst <= outst + {2'd0, o_rd_len} - {9'd0, i_rd_dvld};
            else if (i_rd_dvld)
                outst <= outst - 10'd1;
            if (i_rd_dvld)
                rbeat <= rbeat + 10'd1;

            // burst advance (only while the strip is still issuing)
            if (i_rd_ack && o_rd_req) begin
                if (sw_seam && !rphase) begin
                    rphase    <= 1'b1;
                    o_rd_addr <= VRAM_BASE_W + {6'd0, arow_c, 11'd0};
                end
                else if (rcnt == 8'd239)
                    o_rd_req <= 1'b0;              // strip fully issued
                else begin
                    rcnt      <= rcnt + 8'd1;
                    rphase    <= 1'b0;
                    o_rd_addr <= VRAM_BASE_W + {6'd0, arow_n, sw};
                end
            end

            // strip complete: everything issued and every beat home
            if (fbusy && !o_rd_req && outst == 10'd0
                && !i_rd_ack && !i_rd_dvld)
                fbusy <= 1'b0;

            if (fm_ev) begin
                // frame rewind + shadow pickup (c102 regs latched >=3
                // VRAM cycles ago at the toggle instant, stable for the
                // whole coming frame).  A strip still issuing is
                // ABANDONED (req drops, remaining rows unfetched); its
                // in-flight returns drain into the old bank during
                // vblank before the engine restarts on strip 0.
                v_cw    <= cw_q;
                v_sxw   <= sxw_q;
                v_row0  <= row0_q;
                pending <= o_en ? 2'd3 : 2'd0;
                sfetch  <= 6'd0;
                o_rd_req <= 1'b0;
            end
            else begin
                pending <= (pending + {1'd0, grant}) - {1'd0, start};
                if (skip || start)
                    sfetch <= sfetch + 6'd1;
                if (skip && o_dbg_under != 8'hFF)
                    o_dbg_under <= o_dbg_under + 8'd1;
                if (start) begin
                    fbank   <= sfetch[1:0];
                    rcnt    <= 8'd0;
                    rphase  <= 1'b0;
                    sw      <= swx;
                    sw_seam <= (swx == 11'h7FF);
                    rbeat   <= 10'd0;
                    fbusy   <= 1'b1;
                    o_rd_req  <= 1'b1;
                    o_rd_len  <= (swx == 11'h7FF) ? 8'd1 : 8'd2;
                    o_rd_addr <= VRAM_BASE_W + {6'd0, v_row0, swx};
                end
            end
        end
    end

    //------------------------------------------------------------------
    // strip RAM: 4 banks x 512 x 64-bit (dual-clock M10K).  Bank =
    // strip[1:0]; beat k of a strip is {source row k>>1, word k&1}, so
    // the write pointer IS the display's {row, word} index.  The credit
    // bound keeps every fill bank 1..3 strips ahead of the display bank.
    //------------------------------------------------------------------
    reg [63:0] sram [0:2047];
    reg [63:0] sr_q;
    reg [10:0] sr_addr;

    always_ff @(posedge i_CLK_VRAM) begin
        if (i_rd_dvld && fbusy)
            sram[{fbank, rbeat[8:0]}] <= i_rd_data;
    end

    always_ff @(posedge i_CLK) sr_q <= sram[sr_addr];

    //------------------------------------------------------------------
    // raster readout + face.  At each dot CE: latch the face for the
    // dot the counters show, then address the NEXT dot's word (15 idle
    // c102 cycles cover the registered RAM read).  Within a strip, the
    // rotated line picks the word/lane and the pixel position picks the
    // source row - reversed per direction so both match the retired
    // write-side transpose exactly.
    //------------------------------------------------------------------
    wire hs_now  = (hcnt < 9'(HS_W));
    wire vs_now  = (vcnt < 9'(VS_W));
    wire act_now = line_act && (hcnt >= 9'(HACT_START))
                            && (hcnt <  9'(HACT_START + HACT));

    // next-dot read address (next dot of the SAME line: dot 0 of any
    // line is never active, so the line-wrap case needs no fetch)
    wire [8:0] nx     = hcnt + 9'd1;
    wire [8:0] px_nxt = nx - 9'(HACT_START);
    wire [7:0] sy_nxt = cw_q ? (8'd239 - px_nxt[7:0]) : px_nxt[7:0];
    wire [2:0] l3     = cw_q ? act_l[2:0] : ~act_l[2:0];  // word+lane select

    reg  [1:0] lane_d;

    always_ff @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) begin
            o_ce <= 1'b0;
            o_hs <= 1'b0;  o_vs <= 1'b0;  o_de <= 1'b0;
            sr_addr <= 11'd0;
            lane_d  <= 2'd0;
        end
        else begin
            o_ce <= dot_ce;
            if (dot_ce) begin
                o_hs <= hs_now;
                o_vs <= vs_now;
                o_de <= act_now && o_en;
                sr_addr <= {act_l[4:3], sy_nxt, l3[2]};
                lane_d  <= l3[1:0];
            end
        end
    end

    // ARGB1555 lane -> the top level's own DAC law (blit_dac8 verbatim:
    // dac8 = ((pix5*con5)>>2)+bri4 per channel; alpha not scanned out)
    wire [15:0] px16 = (lane_d == 2'd0) ? sr_q[15:0]
                     : (lane_d == 2'd1) ? sr_q[31:16]
                     : (lane_d == 2'd2) ? sr_q[47:32]
                                        : sr_q[63:48];

    function automatic [7:0] dac8(input [4:0] pix, input [4:0] con,
                                  input [3:0] bri);
        reg [9:0] p;
    begin
        p    = {5'd0, pix} * {5'd0, con};
        dac8 = 8'((p >> 2) + bri);
    end
    endfunction

    always_ff @(posedge i_CLK or negedge i_RST_PX_n) begin
        if (!i_RST_PX_n) begin
            o_r <= 8'd0;  o_g <= 8'd0;  o_b <= 8'd0;
        end
        else if (dot_ce) begin
            o_r <= (act_now && o_en) ? dac8(px16[14:10], con_q, bri_q) : 8'd0;
            o_g <= (act_now && o_en) ? dac8(px16[9:5],   con_q, bri_q) : 8'd0;
            o_b <= (act_now && o_en) ? dac8(px16[4:0],   con_q, bri_q) : 8'd0;
        end
    end

    wire _unused = &{1'b0, px_nxt[8], px16[15],
                     i_scroll_x[15:13], i_scroll_x[1:0], i_scroll_y[15:12]};

`ifndef SYNTHESIS
    // return words may land only on an open strip
    always @(posedge i_CLK_VRAM) if (i_RST_VRAM_n) begin
        if (i_rd_dvld && !fbusy)
            $fatal(2, "[CV1k_rotscan] stray read return t=%0t", $time);
        if (fm_ev && fbusy)
            $display("[CV1k_rotscan] note: marker with a strip in flight (starved frame) t=%0t", $time);
    end
    // phase lock: from the second fsync on, the snap must be a no-op
    reg lock_seen;
    always @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) lock_seen <= 1'b0;
        else if (i_fsync) begin
            if (lock_seen && !(div16 == 4'd15 && hcnt == 9'(HTOTAL_DOT-1)
                               && vcnt == 9'(VTOTAL-1)))
                $display("[CV1k_rotscan] WARNING: fsync out of lock (h=%0d v=%0d d=%0d) t=%0t",
                         hcnt, vcnt, div16, $time);
            lock_seen <= 1'b1;
        end
    end
`endif

endmodule
`default_nettype none
