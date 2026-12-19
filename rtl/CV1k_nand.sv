`default_nettype none
//============================================================================
// CV1k_nand.sv - MiSTer NAND read-path frontend (U2 graphics/asset flash)
//
// On the CV1000-B the SH-3 bit-bangs the U2 NAND (Samsung K9F1G08U0M) through
// the U13 CPLD: CLE=A0, ALE=A1, CE#/RE#/WE# from the CPLD, DQ on D[7:0],
// R/B# -> Port E bit 5.  There is no NAND controller - the CPU issues the raw
// 00h -> col,col,row,row -> 30h read sequence and clocks bytes out on RE#.
//
// On the MiSTer target there is no physical NAND chip; the 128 MB U2 image is
// staged into DDR3 by the HPS loader.  This module sits in the socket the
// vendor nand_model occupied - it presents the identical pin roles to the
// CPU/CPLD side, but instead of a $fread-backed array it decodes the command
// stream and serves page data from DDR3 through the CV1k_ddr3_harness NAND
// client (i_nd_* / o_nd_*), the lowest-priority train (FINDINGS.md 5.1).  This
// is deliberately NOT embedded in the harness: the harness only moves trains;
// the NAND protocol (command decode, page register, RE# streaming, R/B#) lives
// here so the harness stays a pure platform-agnostic arbiter.
//
// Command set = the one the CV1000 titles actually issue (measured):  FFh
// reset, 90h read-ID, 00h/30h page read, 70h status, 60h/D0h block erase
// and 80h/10h page program.  Programs are always a full page from column 0
// onto a freshly erased page, so the commit posts the input register
// straight to DDR3 - no page fetch and no AND-with-existing-page (a second
// program of the same page without an erase therefore overwrites rather
// than clearing bits, the one deliberate divergence from the chip).  The
// chip has ONE data register and so does this: page_buf is the read page
// register AND the program input register - 80h sweeps it to all-ones, the
// CPU's bytes merge into it, 10h streams it out.  Busy
// time is the DDR3 train only: no tPROG/tBERS emulation, R/B# falls on the
// confirm command and rises when the last word is acked.  WP# only colours
// the status byte.  o_DIRTY pulses after a program/erase inside BLOCK 1
// (rows 64..127 = the .nvm save window, 2026-09-06 user decision); writes
// outside it reach DDR3 but are not saved.
//
// Chip geometry (K9F1G08U0M / MT29F1G08 x8): page = 2048 main + 64 spare =
// 2112 B = 264 x 64-bit DDR3 words; 4 address cycles (2 col + 2 row); column 0
// is the low byte.  The staged image is linear page order, page N main+spare
// at byte NAND_BASE + N*2112 (= word NAND_BASE_W + N*264), byte c in word
// c>>3 lane c[2:0] (little-endian) - identical to the vendor on-demand loader
// (nand_die_model.v: off = row*NUM_COL, column 0 = LSB) so a page served here
// is byte-for-byte the page the physical chip would return.
//
// Frontend domain = i_CLK (c102, 2xCKIO): CE#/RE#/WE# are combinational CPLD
// outputs of i_CLK-synchronous CPU strobes, so they are edge-detected on
// i_CLK - no gated or derived clocks (the board-wide rule).
//
// c102 <-> c153 bridge (controller-#1 redesign; absorbed from the former
// CV1k_nand_cdc.sv 2026-07-27): the harness client port lives in the c153
// DDRAM-face domain, the frontend in c102, and the two are decoupled
// (gray-pointer / 2-FF discipline only).  The in-module bridge carries the
// one page-fill transaction:
//   request : {addr, len} held stable on the c102 side, toggle handshake
//             into c153 (2-FF), harness client req held until i_nd_rdy;
//             the frontend FSM is acked immediately on capture (it only
//             needs the request-consumed edge).
//   return  : harness dvld/data pushed into a 128 x 64 dual-clock FIFO
//             (gray pointers, 2-FF synced both ways; M10K, sync read).
//             128 covers the worst-case rate mismatch: a gapless 264-word
//             page at 153.6 MHz drains at 102.4 MHz concurrently, peak
//             occupancy ~93 words.  Overflow is a sim fatal.
//   write   : the same request record carries rq_wr / rq_ff and a 15-bit
//             length; a c153 sequencer posts one word per o_nd_wack from
//             either a 16 x 64 c102->c153 gray FIFO (program) or a constant
//             all-ones (erase), then toggles completion back to c102.  The
//             commit sweep pushes into the 16-deep FIFO under its occupancy
//             back-pressure, so no page-deep buffer exists on the c153 side.
// One transaction outstanding by construction (the frontend issues one page
// fetch or one write train at a time and waits for it to finish).
//============================================================================
module CV1k_nand #(
    // DDR3 word base of the staged U2 image (byte 0x0400_0000 >> 3).  The HPS
    // loader stages the 128 MB dump here; overridable per integration.
    parameter [28:0] NAND_BASE_W = 29'h0080_0000
)(
    input  wire        i_CLK,
    input  wire        i_RST_n,

    //------------------------------------------------------------------
    // NAND chip face - pin roles match models/MT29F1G08ABAFA/nand_model.v.
    // DQ is split (write view / drive / OE) exactly as the CPLD and vendor
    // memory models do for Verilator; the board top resolves the tristate:
    //   assign D[7:0] = o_Dq_oe ? o_Dq : 8'hzz;
    //------------------------------------------------------------------
    input  wire [7:0]  i_Dq,      // DQ write-data view (CPU drives cmd/addr in)
    output wire [7:0]  o_Dq,      // DQ drive value (read data out)
    output wire        o_Dq_oe,   // DQ drive enable
    input  wire        i_Cle,     // CLE (= CPU A0)
    input  wire        i_Ale,     // ALE (= CPU A1)
    input  wire        i_Ce_n,    // CE#  (from U13, 0x10C00003 d0)  - the chip gate
    input  wire        i_We_n,    // WE#  - latch cmd/addr on rising edge
    input  wire        i_Re_n,    // RE#  - advance the data pointer on rising edge
    input  wire        i_Wp_n,    // WP#  - read-only frontend: status colour only
    output wire        o_Rb_n,    // R/B# - low while a page/reset is in flight

    //------------------------------------------------------------------
    // CV1k_ddr3_harness NAND client (lowest-priority, single train/page)
    // - c153 DDRAM-face domain; bridged to the c102 frontend in-module
    //------------------------------------------------------------------
    input  wire        i_CLK_DDR,  // 153.6 MHz
    input  wire        i_RST_DDR_n,
    output reg         o_nd_req,
    output reg  [28:0] o_nd_addr, // pre-mapped DDRAM word address (page base)
    output reg  [10:0] o_nd_len,
    input  wire        i_nd_rdy,  // harness latched the request this cycle
    input  wire        i_nd_dvld, // one returned word
    input  wire [63:0] i_nd_data,
    output reg         o_nd_we,   // posted-write level (program / erase train)
    output reg  [63:0] o_nd_wdata,
    input  wire        i_nd_wack, // one word accepted

    // save bridge (c102): a program/erase inside blocks 0-1 completed
    output reg         o_DIRTY,

    //------------------------------------------------------------------
    // save-state snapshot port (CV1k_stateagent's peripheral leg,
    // docs/stateagent_peripheral_state.md).  i_ss_addr is the PERIPHERAL
    // IMAGE word index - this module decodes its own two ranges out of it
    // and returns 0 elsewhere, so the agent needs no per-device address.
    // The page-register read rides the module's own registered array read
    // (cur_word_q), so o_ss_rdata is valid TWO cycles after the address
    // (the agent's 3-phase read walk); register words are combinational.
    // o_ss_safe is the arming condition: no DDR3 train of any kind is in
    // flight, which is also what proves the bridge FIFOs are empty.
    //------------------------------------------------------------------
    input  wire [9:0]  i_ss_addr,
    output wire [31:0] o_ss_rdata,
    input  wire        i_ss_we,
    input  wire [31:0] i_ss_wdata,
    output wire        o_ss_safe
);

    //------------------------------------------------------------------
    // frontend-side page-fill handshake (c102) - fed by the bridge below
    //------------------------------------------------------------------
    reg         fe_req;
    reg  [28:0] fe_addr;
    reg  [10:0] fe_len;
    wire        fe_rdy;
    wire        fe_dvld;
    wire [63:0] fe_data;

    // write (program / erase) request + data push, same bridge
    reg         fe_wreq;
    reg  [28:0] fe_waddr;
    reg  [14:0] fe_wlen;              // erase = 16896 words
    reg         fe_wff;               // 1 = source all-ones (erase), no FIFO
    wire        fe_wdone;             // c153 train finished (1-cycle, c102)
    wire        d_full;               // data FIFO occupancy == depth

    //------------------------------------------------------------------
    // geometry
    //------------------------------------------------------------------
    localparam integer PAGE_WORDS = 264;          // 2112 B / 8
    localparam [10:0]  PAGE_LEN   = 11'd264;
    localparam [11:0]  PAGE_BYTES = 12'd2112;
    localparam [8:0]   RST_BUSY   = 9'd280;        // R/B# low over the FFh clear sweep
    localparam [14:0]  PROG_WLEN  = 15'd264;       // one page
    localparam [14:0]  ERASE_WLEN = 15'd16896;     // 64 pages = one block
    localparam [8:0]   SW_LAST    = 9'd264;        // commit-walk flush cycle
    localparam [63:0]  ALL_ONES   = 64'hFFFF_FFFF_FFFF_FFFF;

    // chip identity (K9F1G08U0M): EC F1 00 95 40 - constants, not image data
    function automatic [7:0] id_byte(input [2:0] i);
        case (i)
            3'd0:    id_byte = 8'hEC;   // manufacturer (Samsung; ID-patched)
            3'd1:    id_byte = 8'hF1;   // device (1 Gbit, 3.3 V)
            3'd2:    id_byte = 8'h00;
            3'd3:    id_byte = 8'h95;
            default: id_byte = 8'h40;
        endcase
    endfunction

    //------------------------------------------------------------------
    // strobe edge detection (single i_CLK domain)
    //------------------------------------------------------------------
    reg we_d, re_d;
    wire we_rise = ~we_d &  i_We_n;   // WE# 0->1 : latch command / address
    wire re_fall =  re_d & ~i_Re_n;   // RE# 1->0 : clock the next byte onto DQ
    wire re_rise = ~re_d &  i_Re_n;   // RE# 0->1 : end of strobe (reader samples here)

    //------------------------------------------------------------------
    // decode / streaming state
    //------------------------------------------------------------------
    localparam [3:0] M_IDLE=4'd0, M_ADDR=4'd1, M_BUSY=4'd2, M_STREAM=4'd3,
                     M_ID=4'd4, M_STATUS=4'd5, M_RDCOL=4'd6,
                     M_PROG=4'd7,        // 80h: address then data input
                     M_ERSADDR=4'd8,     // 60h: two row-address cycles
                     M_WBUSY=4'd9;       // 10h/D0h: DDR3 write train running
    reg [3:0]  mode   /*verilator public_flat_rd*/;

    reg [11:0] col_addr, col_ctr;
    reg [15:0] row_addr;
    reg [1:0]  addr_cnt;              // 0..3 address cycles
    reg [2:0]  id_ptr;               // 0..4 read-ID pointer
    reg [8:0]  rst_cnt;

    // page register (fetched whole; streamed from col_addr)
    localparam [1:0] F_REQ=2'd0, F_RECV=2'd1;
    reg [1:0]  fstate;
    reg [8:0]  recv_cnt /*verilator public_flat_rd*/;   // 0..264
    reg [63:0] page_buf [0:PAGE_WORDS-1];
`ifdef CV1K_RDW_HOSTILE
`ifndef SYNTHESIS
    longint unsigned rdwh_cnt;            // page_buf fill/read collisions
    final $display("[rdwc] %m page_buf collisions=%0d", rdwh_cnt);
`endif
`endif

    // page_buf doubles as the program input register: 80h (and FFh /
    // power-on) sweeps it to all-ones one word per cycle, so a page that is
    // only partly loaded programs FFs everywhere else, like the chip.
    reg [8:0]  sw_cnt;                // 0..263 clear-sweep pointer
    reg        sw_act;
    // TIMING (2026-09-06): the 80h/FFh sweep RESTART is decoded into a
    // register and applied one i_CLK later.  The command byte reaches this
    // module late (HS3 bsc ord_done -> o_D_O -> the command decode here) and
    // loading a 9-bit pointer behind that decode was the deepest cone in the
    // whole module.  A one-cycle-later start is free: the CPU still owes >= 4
    // address cycles (>= 12 i_CLK, CKIO-grid strobes) before the first
    // program byte, and the sweep clears all 264 words in ~275 cycles - the
    // "sweep ahead of the data pointer" oracle below still holds, and no
    // page_buf content or DQ output moves.
    reg        sw_start_q;
    // 10h commit: walk the register out into the c153 data FIFO (read only -
    // the next 80h does the clearing)
    reg [8:0]  ws_cnt;                // 0..264 (264 = the flush cycle)
    reg        ws_act;
    // the write train's own busy flag, independent of mode: a 70h status
    // poll during a program is legal and must not lose the train
    reg        wbusy;

    // base word for the addressed unit: NAND_BASE_W + r*264 (264 = 256+8 ->
    // shift-add, no DSP).  r = row_addr for a page and the block's first row
    // ({row_addr[15:6],6'd0}) for an erase, since block*16896 = (row & ~63)*264
    // - one adder, the operand picked by the mode register (M_ERSADDR is the
    // only state whose consumer wants the block form).
    wire [15:0] base_row = (mode == M_ERSADDR) ? {row_addr[15:6], 6'd0} : row_addr;
    wire [28:0] base_w   = NAND_BASE_W + {base_row, 8'd0} + {base_row, 3'd0};

    wire busy = (mode == M_BUSY) || wbusy || (rst_cnt != 9'd0);
    assign o_Rb_n = ~busy;

    //------------------------------------------------------------------
    // save-state snapshot decode.  The peripheral image gives this module
    // two ranges (docs/stateagent_peripheral_state.md):
    //   0x004..0x213  the 2112-byte page register, two 32-bit halves per
    //                 64-bit word, LOW half first
    //   0x214..0x217  the frontend's command / pointer registers
    // The page comes FIRST so that a restore has the register word - which
    // can re-arm the 80h clear sweep - land after the data it would sweep.
    //------------------------------------------------------------------
    localparam [9:0] SS_PG_BASE  = 10'h004;
    localparam [9:0] SS_REG_BASE = 10'h214;
    wire        ss_pg    = (i_ss_addr >= SS_PG_BASE) && (i_ss_addr < SS_REG_BASE);
    wire [9:0]  ss_pg_i  = i_ss_addr - SS_PG_BASE;      // 0..527
    wire [8:0]  ss_pg_w  = ss_pg_i[9:1];                // page word 0..263
    wire        ss_reg   = (i_ss_addr >= SS_REG_BASE) && (i_ss_addr < SS_REG_BASE + 10'd4);
    wire        ss_reg_we = i_ss_we && ss_reg;

    // commit walk: ws_cnt leads by one, the word read at ws_cnt-1 is pushed
    // on the next cycle; a full FIFO stalls the walk AND holds the read.
    wire        ws_step   = ws_act && !d_full;
    wire [8:0]  ws_rd     = (ws_cnt == SW_LAST) ? 9'd0 : ws_cnt;
    wire        d_push    = ws_step && (ws_cnt != 9'd0);

    wire        prog_byte = we_rise && !i_Ce_n && !i_Cle && !i_Ale
                            && (mode == M_PROG) && (col_ctr < PAGE_BYTES);
    wire        fill_we   = (mode == M_BUSY) && (fstate == F_RECV) && fe_dvld;

    //------------------------------------------------------------------
    // output register: the chip clocks a byte onto DQ on each RE# fall and
    // drives it through RE# low PLUS a short hold past the rising edge (the
    // tRHOH output hold) - so a reader sampling at RE# rise (the board /
    // DMA_MON probe) sees valid data - then RELEASES.  The hold DECAYS, so
    // between accesses DQ floats and never fights the CPU on the shared bus
    // (CLE=A0/ALE=A1 mean the chip stays selected across non-NAND cycles).
    //------------------------------------------------------------------
    // H7b.8e: the page-register word is READ THROUGH A REGISTER refreshed
    // every cycle -- col_ctr only changes on RE#-fall / E0h-command edges,
    // which are CKIO-grid strobes >= 3 i_CLK apart, so cur_word_q always
    // equals the live read at every consuming re_fall (asserted below);
    // the 33x64 array + byte mux leave the single-cycle dout cone.
    // ONE data register (the chip has one): the DDR3 page fill, the CPU's
    // program bytes and the 80h clear sweep are the three - time-disjoint -
    // sources of its single write port, and cur_word_q, the every-cycle
    // registered read that already served RE# streaming, is BOTH the byte
    // mux source and the read-modify-write source for a program byte and
    // the commit walk's FIFO source.
    reg  [63:0] cur_word_q;
    // the agent's page read borrows the array's one read port; o_PER_ADDR
    // is parked at 0 whenever its leg is idle, so ss_pg is the select
    wire [8:0]  pb_raddr = ss_pg ? ss_pg_w : (ws_act ? ws_rd : col_ctr[11:3]);
    reg  [63:0] cur_merge;
    always_comb begin
        cur_merge = cur_word_q;
        cur_merge[{col_ctr[2:0], 3'b000} +: 8] = i_Dq;
    end
    wire [63:0] d_pdata = cur_word_q;

    // the restore's low half waits here for its high half (one page word
    // = two image words); ss_pb_we commits the pair
    reg  [31:0] ss_wlo;
    wire        ss_pb_we = i_ss_we && ss_pg && ss_pg_i[0];
    always_ff @(posedge i_CLK) if (i_ss_we && ss_pg && !ss_pg_i[0]) ss_wlo <= i_ss_wdata;

    always_ff @(posedge i_CLK) begin
        if (ss_pb_we)       page_buf[ss_pg_w]       <= {i_ss_wdata, ss_wlo};
        else if (fill_we)   page_buf[recv_cnt]      <= fe_data;
        else if (prog_byte) page_buf[col_ctr[11:3]] <= cur_merge;
        else if (sw_act)    page_buf[sw_cnt]        <= ALL_ONES;
    end
`ifndef SYNTHESIS
    // The 80h clear sweep clears one word per i_CLK from word 0, yielding
    // the single write port to a CPU byte (and to a page-fill word) on the
    // cycles those land.  The CPU still owes >= 4 address cycles when the
    // sweep starts and then needs >= 24 i_CLK per word (8 CKIO-grid byte
    // strobes, >= 3 i_CLK apart), while the sweep advances on 23 of every
    // 24 cycles - so from the measured start column 0 the sweep pointer is
    // always past the data pointer, and the whole 264-word clear is done
    // ~275 cycles in, around data word 11.  Oracle:
    always @(posedge i_CLK)
        if (i_RST_n && prog_byte && sw_act && sw_cnt <= col_ctr[11:3])
            $fatal(2, "[CV1k_nand] clear sweep behind the data pointer t=%0t", $time);
    // and the registered read must be the live word at every consuming edge
    always @(posedge i_CLK)
        if (i_RST_n && prog_byte && cur_word_q !== page_buf[col_ctr[11:3]])
            $fatal(2, "[CV1k_nand] stale cur_word_q at data-in t=%0t", $time);
`endif

    //------------------------------------------------------------------
    // snapshot read: page halves off the registered array read, register
    // words combinational.  Word 0x214 packs the command state, 0x215 the
    // latched address, 0x216 the live pointers; 0x217 is reserved.  Not in
    // the image, and why: wbusy / ws_act / rst_cnt / recv_cnt / fstate are
    // all provably at their idle value under o_ss_safe, and we_d / re_d are
    // the WE#/RE# edge history of strobes the parked CPU cannot drive.
    //------------------------------------------------------------------
    reg [31:0] ss_reg_rd;
    always_comb begin
        case (i_ss_addr[1:0])
            2'd0:    ss_reg_rd = {9'd0, dout_reg, oe_hold, re_d, we_d,
                                  sw_start_q, sw_act, addr_cnt, id_ptr, mode};
            2'd1:    ss_reg_rd = {row_addr, 4'd0, col_addr};
            2'd2:    ss_reg_rd = {11'd0, sw_cnt, col_ctr};
            default: ss_reg_rd = 32'd0;
        endcase
    end
    assign o_ss_rdata = ss_pg  ? (ss_pg_i[0] ? cur_word_q[63:32] : cur_word_q[31:0])
                      : ss_reg ? ss_reg_rd : 32'd0;

    wire [7:0]  page_byte = cur_word_q[{col_ctr[2:0], 3'b000} +: 8];
    wire [7:0]  status_byte = busy ? 8'h00 : {i_Wp_n, 2'b11, 5'b0_0000};
    wire        out_mode  = (mode == M_STREAM || mode == M_ID || mode == M_STATUS);

    reg [7:0] dout_reg;
    reg [1:0] oe_hold;                // cycles of tRHOH hold left past RE# rise
    assign o_Dq    = dout_reg;
    assign o_Dq_oe = ~i_Ce_n & i_We_n & out_mode
                     & (~i_Re_n | re_rise | (oe_hold != 2'd0));

    //------------------------------------------------------------------
    // sequential control
    //------------------------------------------------------------------
    always_ff @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) begin
            mode <= M_IDLE; addr_cnt <= 2'd0; id_ptr <= 3'd0;
            col_addr <= 12'd0; row_addr <= 16'd0; col_ctr <= 12'd0;
            rst_cnt <= 9'd0; fstate <= F_REQ; recv_cnt <= 9'd0;
            fe_req <= 1'b0; fe_addr <= 29'd0; fe_len <= 11'd0;
            fe_wreq <= 1'b0; fe_waddr <= 29'd0; fe_wlen <= 15'd0; fe_wff <= 1'b0;
            sw_act <= 1'b1; sw_cnt <= 9'd0;              // power-on clear
            sw_start_q <= 1'b0;
            ws_act <= 1'b0; ws_cnt <= 9'd0;
            wbusy  <= 1'b0; rst_cnt <= RST_BUSY;
            o_DIRTY <= 1'b0;
            we_d <= 1'b1; re_d <= 1'b1;
            dout_reg <= 8'h00; oe_hold <= 2'd0;
        end
        else begin
            o_DIRTY <= 1'b0;
            if (fe_wreq && fe_rdy) fe_wreq <= 1'b0;
            if (sw_act && !prog_byte && !fill_we) begin   // yields the port
                if (sw_cnt == 9'd263) sw_act <= 1'b0;
                else                  sw_cnt <= sw_cnt + 9'd1;
            end
            // registered sweep restart (see sw_start_q above); it wins over
            // the increment exactly like the in-case load it replaces
            sw_start_q <= we_rise && !i_Ce_n && i_Cle
                          && (((i_Dq == 8'hFF) && !wbusy) || (i_Dq == 8'h80));
            if (sw_start_q) begin sw_act <= 1'b1; sw_cnt <= 9'd0; end
            if (ws_step) begin
                if (ws_cnt == SW_LAST) ws_act <= 1'b0;
                else                   ws_cnt <= ws_cnt + 9'd1;
            end
            we_d <= i_We_n;
            re_d <= i_Re_n;
            if (rst_cnt != 9'd0) rst_cnt <= rst_cnt - 9'd1;

            // ---- command / address latch on WE# rising (chip enabled) ----
            if (we_rise && !i_Ce_n) begin
                if (i_Cle) begin
                    case (i_Dq)
                        8'hFF: if (!wbusy) begin
                                   mode <= M_IDLE; rst_cnt <= RST_BUSY; addr_cnt <= 2'd0;
                               end
                        8'h90: begin mode <= M_ID;   id_ptr <= 3'd0; addr_cnt <= 2'd0; end
                        8'h70: begin mode <= M_STATUS; end
                        8'h00: begin mode <= M_ADDR; addr_cnt <= 2'd0; end
                        8'h30: begin mode <= M_BUSY; fstate <= F_REQ; recv_cnt <= 9'd0; end
                        8'h05: begin mode <= M_RDCOL; addr_cnt <= 2'd0; end
                        8'hE0: begin mode <= M_STREAM; col_ctr <= col_addr; end
                        8'h80: begin mode <= M_PROG; addr_cnt <= 2'd0; end
                        8'h10: if (mode == M_PROG) begin       // program confirm
                                   mode     <= M_WBUSY;
                                   wbusy    <= 1'b1;
                                   fe_wreq  <= 1'b1;
                                   fe_waddr <= base_w;
                                   fe_wlen  <= PROG_WLEN;
                                   fe_wff   <= 1'b0;
                                   ws_act   <= 1'b1; ws_cnt <= 9'd0;
                               end
                        8'h60: begin mode <= M_ERSADDR; addr_cnt <= 2'd0; end
                        8'hD0: if (mode == M_ERSADDR) begin    // erase confirm
                                   mode     <= M_WBUSY;
                                   wbusy    <= 1'b1;
                                   fe_wreq  <= 1'b1;
                                   fe_waddr <= base_w;
                                   fe_wlen  <= ERASE_WLEN;
                                   fe_wff   <= 1'b1;
                               end
                        default: ; // 85h/15h/05h-during-write & friends: ignore
                    endcase
                end
                else if (i_Ale) begin
                    if (mode == M_RDCOL) begin
                        if (addr_cnt == 2'd0) col_addr[7:0]  <= i_Dq;
                        else                  col_addr[11:8] <= i_Dq[3:0];
                        addr_cnt <= addr_cnt + 2'd1;
                    end
                    else if (mode == M_ADDR || mode == M_PROG) begin
                        case (addr_cnt)
                            2'd0: col_addr[7:0]   <= i_Dq;
                            2'd1: col_addr[11:8]  <= i_Dq[3:0];
                            2'd2: row_addr[7:0]   <= i_Dq;
                            2'd3: row_addr[15:8]  <= i_Dq;
                        endcase
                        addr_cnt <= addr_cnt + 2'd1;
                        // 80h: data input starts at the latched column
                        if (mode == M_PROG && addr_cnt == 2'd3) col_ctr <= col_addr;
                    end
                    else if (mode == M_ERSADDR) begin
                        if (addr_cnt == 2'd0) row_addr[7:0]  <= i_Dq;
                        else                  row_addr[15:8] <= i_Dq;
                        addr_cnt <= addr_cnt + 2'd1;
                    end
                    // M_ID: single 00h address cycle, ignored (ID starts at 0)
                end
                else if (mode == M_PROG) begin
                    // data input: the merged word lands through page_buf's
                    // single write port above; here only the pointer moves
                    col_ctr <= col_ctr + 12'd1;
                end
            end

            // ---- clock a byte onto DQ on RE# fall; short hold past RE# rise ----
`ifdef CV1K_RDW_HOSTILE
            //tb-only ADVERSARIAL silicon model (never synthesized): this
            //unconditional reload collides same-edge with the page-fill
            //write whenever recv_cnt == col_ctr[11:3] - M10K mixed-port
            //RDW = DONT_CARE there.  Load inverted data on exactly those
            //edges; the R/B# protocol (no RE# until ready) plus the
            //per-cycle reload must keep it from ever being consumed - the
            //stale-word $fatal below is the consumption oracle.
            if (fill_we && recv_cnt == pb_raddr) begin
                cur_word_q <= ~page_buf[pb_raddr];
`ifndef SYNTHESIS
                rdwh_cnt   <= rdwh_cnt + 1;
`endif
            end
            else if (!ws_act || ws_step)
                cur_word_q <= page_buf[pb_raddr];
`else
            if (!ws_act || ws_step) cur_word_q <= page_buf[pb_raddr];
`endif
            if (re_fall && !i_Ce_n && out_mode) begin
`ifndef SYNTHESIS
                if (mode == M_STREAM && cur_word_q != page_buf[col_ctr[11:3]])
                    $fatal(2, "[CV1k_nand] stale cur_word_q at RE# fall t=%0t", $time);
`endif
                case (mode)
                    M_STREAM: begin dout_reg <= page_byte; col_ctr <= col_ctr + 12'd1; end
                    M_ID:     begin dout_reg <= id_byte(id_ptr);
                                    if (id_ptr != 3'd4) id_ptr <= id_ptr + 3'd1; end
                    default:  dout_reg <= status_byte;         // M_STATUS (no advance)
                endcase
            end
            if (re_rise)              oe_hold <= 2'd2;          // arm tRHOH hold
            else if (oe_hold != 2'd0) oe_hold <= oe_hold - 2'd1; // then decay -> float

            // ---- program / erase train completion ----
            if (wbusy && fe_wdone) begin
                wbusy <= 1'b0;
                if (mode == M_WBUSY) mode <= M_IDLE;   // a 70h poll may own it
                // block 1 (rows 64..127) is the save window
                if ((row_addr >= 16'd64) && (row_addr < 16'd128)) o_DIRTY <= 1'b1;
`ifndef SYNTHESIS
                else
                    $display("[CV1k_nand] NOTE: write at row %0d is outside block 1 - lands in DDR3, not persisted t=%0t",
                             row_addr, $time);
`endif
            end

            // ---- page fetch: DDR3 harness NAND client ----
            if (mode == M_BUSY) begin
                case (fstate)
                    F_REQ: begin
                        fe_req  <= 1'b1;
                        fe_addr <= base_w;
                        fe_len  <= PAGE_LEN;
                        if (fe_rdy) begin
                            fe_req <= 1'b0;
                            fstate <= F_RECV;
                            recv_cnt <= 9'd0;
                        end
                    end
                    F_RECV: begin
                        if (fe_dvld) begin      // the word lands via fill_we
                            if (recv_cnt == 9'd263) begin
                                mode    <= M_STREAM;
                                col_ctr <= col_addr;
                                fstate  <= F_REQ;
                            end
                            recv_cnt <= recv_cnt + 9'd1;
                        end
                    end
                    default: fstate <= F_REQ;
                endcase
            end
            else begin
                fe_req <= 1'b0;
            end

            // ---- save-state restore: last assignment wins over every
            //      decode above.  The agent only strobes this while the
            //      SH-3 is parked and the device is idle, and it walks the
            //      page register BEFORE these words, so a restored clear
            //      sweep re-starts on top of restored data.
            if (ss_reg_we) begin
                case (i_ss_addr[1:0])
                    2'd0: begin
                        mode       <= i_ss_wdata[3:0];
                        id_ptr     <= i_ss_wdata[6:4];
                        addr_cnt   <= i_ss_wdata[8:7];
                        sw_act     <= i_ss_wdata[9];
                        sw_start_q <= i_ss_wdata[10];
                        we_d       <= i_ss_wdata[11];
                        re_d       <= i_ss_wdata[12];
                        oe_hold    <= i_ss_wdata[14:13];
                        dout_reg   <= i_ss_wdata[22:15];
                    end
                    2'd1: begin
                        col_addr <= i_ss_wdata[11:0];
                        row_addr <= i_ss_wdata[31:16];
                    end
                    2'd2: begin
                        col_ctr <= i_ss_wdata[11:0];
                        sw_cnt  <= i_ss_wdata[20:12];
                    end
                    default: ;
                endcase
            end
        end
    end

    //------------------------------------------------------------------
    // c102 <-> c153 bridge (ex-CV1k_nand_cdc)
    //------------------------------------------------------------------

    // request crossing (c102 -> c153): payload registers hold while the
    // toggle's 2-FF sync delivers the edge - standard stable-payload rule
    reg        rq_t;                      // c102 request toggle
    reg [28:0] rq_addr;
    reg [14:0] rq_len;                    // reads <=264, erase 16896
    reg        rq_wr;                     // 1 = posted-write train
    reg        rq_ff;                     // 1 = erase (source all-ones)
    reg        rq_busy;                   // one outstanding transaction
    reg [10:0] rq_left;                   // return words still expected
    reg        fe_rdy_q;

    // the whole transaction machinery quiet: no page fill, no program /
    // erase train, no reset sweep - which is also the proof that the c102
    // <-> c153 bridge FIFOs hold nothing (rq_busy covers both directions)
    assign o_ss_safe = !((mode == M_BUSY) || wbusy || ws_act || rq_busy
                         || (rst_cnt != 9'd0));

    // completion toggle back from c153 (write trains)
    reg        wr_done_t;                 // launched in c153 (below)
    reg [2:0]  wd_s;
    wire       wr_done = wd_s[2] ^ wd_s[1];
    assign fe_wdone = wr_done;

    always @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) begin
            rq_t <= 1'b0; rq_addr <= 29'd0; rq_len <= 15'd0;
            rq_wr <= 1'b0; rq_ff <= 1'b0;
            rq_busy <= 1'b0; rq_left <= 11'd0;
            fe_rdy_q <= 1'b0; wd_s <= 3'b000;
        end
        else begin
            wd_s     <= {wd_s[1:0], wr_done_t};
            fe_rdy_q <= 1'b0;
            if ((fe_req || fe_wreq) && !rq_busy) begin
                rq_addr  <= fe_req ? fe_addr : fe_waddr;
                rq_len   <= fe_req ? {4'd0, fe_len} : fe_wlen;
                rq_left  <= fe_len;
                rq_wr    <= ~fe_req;
                rq_ff    <= fe_wff;
                rq_t     <= ~rq_t;
                rq_busy  <= 1'b1;
                fe_rdy_q <= 1'b1;         // request consumed (F_REQ -> F_RECV)
            end
            if (rq_busy && !rq_wr && fe_dvld) begin
                rq_left <= rq_left - 11'd1;
                if (rq_left == 11'd1) rq_busy <= 1'b0;
            end
            if (rq_busy && rq_wr && wr_done) rq_busy <= 1'b0;
        end
    end
    assign fe_rdy = fe_rdy_q;

    function automatic [4:0] gray2bin5(input [4:0] g);   // unrolled: no loop var
        begin
            gray2bin5[4] =  g[4];
            gray2bin5[3] =  g[4] ^ g[3];
            gray2bin5[2] =  g[4] ^ g[3] ^ g[2];
            gray2bin5[1] =  g[4] ^ g[3] ^ g[2] ^ g[1];
            gray2bin5[0] =  g[4] ^ g[3] ^ g[2] ^ g[1] ^ g[0];
        end
    endfunction

    // data crossing (c102 -> c153): 16 x 64 dual-clock FIFO, gray pointers,
    // built exactly like CV1k_ioctl's pf_mem so it lands in an MLAB: the
    // array's ONE write statement sits in its own reset-free process (a
    // process carrying an aclr makes Quartus 17 build flops instead of a
    // RAM), the read is a plain registered-address read of the array, and
    // the erase all-ones mux is downstream in the sequencer - never inside
    // the read statement.  no_rw_check: the gray pointers make a word
    // readable only after its write crossed two sync stages, so a mixed-port
    // collision can never be consumed - without it Quartus 17 rejects the
    // inference outright (Info 276009, unsupported read-during-write).
    (* ramstyle = "MLAB, no_rw_check" *) reg [63:0] dmem [0:15];
    reg [4:0]  d_wp, d_rp;
    reg [4:0]  d_wg, d_rg;
    reg [4:0]  dwg_s1, dwg_s2;            // write gray -> c153
    reg [4:0]  drg_s1, drg_s2;            // read gray  -> c102
    wire [63:0] d_head = dmem[d_rp[3:0]];
    assign d_avail = (gray2bin5(dwg_s2) != d_rp);

    always @(posedge i_CLK)
        if (d_push) dmem[d_wp[3:0]] <= d_pdata;

    reg [1:0]  rq_s;                      // toggle into c153
    reg        rq_ack;
    reg        w_act;                     // write train running
    reg [28:0] w_addr;
    reg [14:0] w_left;
    reg        w_ff;
    wire       d_avail;                   // FIFO has a word (c153)

    always @(posedge i_CLK_DDR or negedge i_RST_DDR_n) begin
        if (!i_RST_DDR_n) begin
            rq_s <= 2'b00; rq_ack <= 1'b0;
            o_nd_req <= 1'b0; o_nd_addr <= 29'd0; o_nd_len <= 11'd0;
            o_nd_we <= 1'b0; o_nd_wdata <= 64'd0;
            wr_done_t <= 1'b0;
            w_act <= 1'b0; w_addr <= 29'd0; w_left <= 15'd0; w_ff <= 1'b0;
            d_rp <= 5'd0; d_rg <= 5'd0; dwg_s1 <= 5'd0; dwg_s2 <= 5'd0;
        end
        else begin
            rq_s <= {rq_s[0], rq_t};
            dwg_s1 <= d_wg;
            dwg_s2 <= dwg_s1;
            if (!o_nd_req && !w_act && (rq_s[1] != rq_ack)) begin
                if (rq_wr) begin          // payload stable under rq_busy
                    w_act  <= 1'b1;
                    w_addr <= rq_addr;
                    w_left <= rq_len;
                    w_ff   <= rq_ff;
                    rq_ack <= rq_s[1];
                end
                else begin
                    o_nd_req  <= 1'b1;
                    o_nd_addr <= rq_addr;
                    o_nd_len  <= rq_len[10:0];
                end
            end
            else if (o_nd_req && i_nd_rdy) begin
                o_nd_req <= 1'b0;
                rq_ack   <= rq_s[1];
            end

            // posted-write sequencer: present a word, drop the level on the
            // ack, advance, and toggle completion after the last one
            if (w_act) begin
                if (o_nd_we) begin
                    if (i_nd_wack) begin
                        o_nd_we <= 1'b0;
                        w_addr  <= w_addr + 29'd1;
                        w_left  <= w_left - 15'd1;
                        if (w_left == 15'd1) begin
                            w_act     <= 1'b0;
                            wr_done_t <= ~wr_done_t;
                        end
                    end
                end
                else if (w_left != 15'd0) begin
                    // ONE register between the FIFO RAM and the pins, and
                    // this if/else IS the all-ones mux - downstream of the
                    // array read, so the RAM stays inferable
                    if (w_ff) begin
                        o_nd_we    <= 1'b1;
                        o_nd_addr  <= w_addr;
                        o_nd_wdata <= ALL_ONES;
                    end
                    else if (d_avail) begin
                        o_nd_we    <= 1'b1;
                        o_nd_addr  <= w_addr;
                        o_nd_wdata <= d_head;
                        d_rp <= d_rp + 5'd1;
                        d_rg <= (d_rp + 5'd1) ^ ((d_rp + 5'd1) >> 1);
                    end
                end
            end
        end
    end

    // push-side pointers (c102), reset-bearing and separate from the array
    // write above; the commit walk stalls on d_full, so 16 words is enough
    assign d_full = ((d_wp - gray2bin5(drg_s2)) >= 5'd16);
    always @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) begin
            d_wp <= 5'd0; d_wg <= 5'd0; drg_s1 <= 5'd0; drg_s2 <= 5'd0;
        end
        else begin
            drg_s1 <= d_rg;
            drg_s2 <= drg_s1;
            if (d_push) begin
                d_wp <= d_wp + 5'd1;
                d_wg <= (d_wp + 5'd1) ^ ((d_wp + 5'd1) >> 1);
            end
        end
    end

    // return crossing (c153 -> c102): 128 x 64 dual-clock FIFO, gray pointers
    reg [63:0] fmem [0:127];
    reg [7:0]  f_wp, f_rp;                // binary, own domains
    reg [7:0]  f_wg, f_rg;                // gray launch registers
    reg [7:0]  wg_s1, wg_s2;              // write gray -> c102
    reg [7:0]  rg_s1, rg_s2;              // read gray  -> c153

    function automatic [7:0] gray2bin8(input [7:0] g);
        integer i;
        begin
            gray2bin8[7] = g[7];
            for (i = 6; i >= 0; i = i - 1)
                gray2bin8[i] = gray2bin8[i+1] ^ g[i];
        end
    endfunction

    // write side (c153)
    always @(posedge i_CLK_DDR or negedge i_RST_DDR_n) begin
        if (!i_RST_DDR_n) begin
            f_wp <= 8'd0; f_wg <= 8'd0; rg_s1 <= 8'd0; rg_s2 <= 8'd0;
        end
        else begin
            rg_s1 <= f_rg;
            rg_s2 <= rg_s1;
            if (i_nd_dvld) begin
                fmem[f_wp[6:0]] <= i_nd_data;
                f_wp <= f_wp + 8'd1;
                f_wg <= (f_wp + 8'd1) ^ ((f_wp + 8'd1) >> 1);
            end
`ifndef SYNTHESIS
            if (i_nd_dvld && ((f_wp - gray2bin8(rg_s2)) >= 8'd128))
                $fatal(2, "[CV1k_nand] return FIFO overflow t=%0t", $time);
`endif
        end
    end

    // read side (c102): streaming sync read - one word per cycle while the
    // synced occupancy is nonzero.  A word is read >= 3 c102 cycles after
    // its write edge (2-FF sync + the read register), so the RAM access
    // never races the write port.
    reg        fe_dvld_q;
    reg [63:0] fe_data_q;
    always @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) begin
            f_rp <= 8'd0; f_rg <= 8'd0; wg_s1 <= 8'd0; wg_s2 <= 8'd0;
            fe_dvld_q <= 1'b0; fe_data_q <= 64'd0;
        end
        else begin
            wg_s1 <= f_wg;
            wg_s2 <= wg_s1;
            fe_dvld_q <= 1'b0;
            if (gray2bin8(wg_s2) != f_rp) begin
                fe_data_q <= fmem[f_rp[6:0]];
                fe_dvld_q <= 1'b1;
                f_rp <= f_rp + 8'd1;
                f_rg <= (f_rp + 8'd1) ^ ((f_rp + 8'd1) >> 1);
            end
        end
    end
    assign fe_dvld = fe_dvld_q;
    assign fe_data = fe_data_q;

`ifndef SYNTHESIS
    // read past the page register (2112 B) is undefined on the real chip
    always @(posedge i_CLK)
        if (i_RST_n && mode == M_STREAM && re_fall && !i_Ce_n
            && col_ctr >= PAGE_BYTES)
            $display("[CV1k_nand] WARNING: read past page register col=%0d t=%0t",
                     col_ctr, $time);

    // bring-up trace (+ndtrace): command stream + page-fetch lifecycle
    reg ndtrace = 1'b0;
    reg [3:0] mode_dbg;
    initial ndtrace = $test$plusargs("ndtrace");
    always @(posedge i_CLK) if (i_RST_n && ndtrace) begin
        mode_dbg <= mode;
        if (we_rise && !i_Ce_n && i_Cle)
            $display("[nd] cmd %02x (row=%0d col=%0d) t=%0t", i_Dq, row_addr, col_addr, $time);
        if (mode == M_BUSY && mode_dbg != M_BUSY)
            $display("[nd] page fetch start row=%0d base=%07x t=%0t", row_addr, base_w, $time);
        if (fe_req && fe_rdy)
            $display("[nd] fetch GRANTED len=%0d t=%0t", fe_len, $time);
        if (mode == M_STREAM && mode_dbg == M_BUSY)
            $display("[nd] fetch DONE -> streaming row=%0d rb_n=%0b t=%0t", row_addr, o_Rb_n, $time);
        if (mode == M_WBUSY && mode_dbg != M_WBUSY)
            $display("[nd] write train start %s row=%0d base=%07x len=%0d t=%0t",
                     fe_wff ? "ERASE" : "PROG", row_addr, fe_waddr, fe_wlen, $time);
        if (mode != M_WBUSY && mode_dbg == M_WBUSY)
            $display("[nd] write train DONE row=%0d t=%0t", row_addr, $time);
    end
`endif

endmodule
`default_nettype none
