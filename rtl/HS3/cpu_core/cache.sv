`default_nettype wire

/*
    SH7709S unified cache - simple-dual-port (1R1W) banks, parallel-way, SINGLE CLOCK.

    Geometry: 16 kB, 4-way, 16-byte lines, 256 sets (see SH7709S.PDF pp.103-104).

    Two-beat lookup pipeline (one architectural cycle per beat, both overlapped so
    hits are back-to-back, IPC 1):

      beat 0 (request cycle): the pipe presents the live AGU address; the ACCEPT
        (req_ready) is decided from registered state + the PREVIOUS access's live
        resolve (z_ok below). At the edge the RAMs capture the read index and
        bram_* captures the request descriptor (acc_*_q capture the accept).
      beat 1 (resolve cycle): tag/data q are compared against bram_*; a HIT is
        answered COMBINATIONALLY (rsp_valid off the resolve) and consumed by the
        pipe at the closing edge - the same edge the NEXT access is captured.
        A MISS dispatches into the serialising FSM at that closing edge.

    The dclk half-clock speculative registers (do_*, resq stale-pair machinery,
    the 4-rail late-select) are DELETED: with one edge there is no held response
    slot - the resolve IS the response. Loss-free holding: a live hit response
    that the pipe cannot consume this cycle RETIRES into the registered rsp_*
    flags (held until consumed), so no response is ever overwritten.

    ACCEPT vs DISPATCH: an access Z accepted at edge E dispatches (on a miss) at
    edge E+1 - the same edge a new access A wants acceptance. z_ok blocks A
    whenever Z's resolve occupies the cache (any state-leaving transition, a
    registered-response post, or a CCR flush request). This is the single
    global-stall term; it carries the tag compare into req_ready by design.

    Back-to-back stores: a write-back store hit commits its strobed bytes at the
    resolve edge; the NEXT access's read captures at that same edge, so the
    write-through bypass registers inside cache_mem supply the just-written
    bytes (write-before-read order restored; see cache_mem.sv).

    Miss / external bus FSM: unchanged from the dclk design - each state lasts a
    full cycle and its RAM read lands one state later (the read-address capture
    at a state's closing edge presents that state's address). The only addition:
    a memory-mapped dispatch (S_MMTAG/S_MMDATA) redirects the read-address
    capture at the dispatch edge so the state's first cycle reads cur_*, keeping
    the dclk cycle counts.

    Replacement: 6-bit pseudo-LRU, Table 5.2 (cache_pkg). Write policy
    (pp.105,110-111): per-region mode (P1->CCR.CB, P0/U0/P3->~CCR.WT, wb_mode);
    U (dirty) bit beside V in the VU RAM; write hit WB=cache+U / WT=cache+memory;
    write miss WB=write-allocate / WT=memory only; read/inst miss fills.
    Write-back buffer (1 line, p.111-112, Fig 5.5). Memory-mapped cache windows
    (p.112-114): tag 0xF0xx_xxxx, data 0xF1xx_xxxx.

    WRITE-BACK DRAIN ENGINE (pp.110-112, Fig 5.5): the buffered victim drains from
    its OWN small FSM (d_req/d_wait), not the miss FSM - the fill runs first, then
    the drain owns I_BUS while the miss FSM stays in S_IDLE serving hits ("during
    the write back cycles, the cache can be accessed"). A main request waits in its
    REQ state while a drain burst runs (a burst runs to completion once started).
    The dirty victim is copied into the buffer DURING its fill (read port, wrap order
    from the missed word - a victim word is always read before its fill beat lands).

    CCR.CF flush = SHADOW-BANK SWAP (p.106 discard-only; real SH3 flushes in
    1-2 cycles, not 256): V/U and LRU sit in double-depth RAMs, vu_bank picks
    the active half. The flush toggles vu_bank to the pre-cleared shadow in one
    S_IDLE cycle; the retired half is scrubbed to zero in the background on
    write-port-free cycles. Only a second CCR.CF before scrub-done ever waits.
    Tag/data arrays are untouched: V=0 makes their stale contents unreachable,
    and a fill rewrites all four words before re-validating a way.
*/

import cache_pkg::*;

module cache #(
    parameter        BIG_ENDIAN = 1'b1
) (
    /* CLOCK AND RESET */
    input   wire            i_RST_n,
    input   wire            i_CLK,
    input   wire            i_CEN,

    /* PIPELINE UNIFIED L BUS (SH7709S L bus): the time-shared AGU drives one address
       per cycle - an IF fetch OR an MA data access - selected by req_fetch. DATA keeps
       priority: req_fetch is asserted only when no data access is presented this cycle. */
    LBus.slave              PIPE_L_BUS,
    input   wire            i_I_SQUASH,     //sideband: outstanding fetch is wrong-path; abort its fill
    input   wire            i_PIPE_D_PREF,  //sideband: the data request is a PREF line allocate

    /* UNIFIED EXTERNAL MEMORY BUS - one master. The single-state FSM serialises
       every external transaction (I-fill, D-fill, store, write-back drain, and
       non-cacheable bypass), so a 32-bit DBus master suffices; see pp.110-112. */
    IBus_1.master           I_BUS,
    /* transaction-port registered package (chip-level EREQ launch; see the
       package section): request tracker riding the FSM arm writes */
    output  wire            o_MON_VLD,      //a REQ-state request is (or stays) up
    output  wire            o_MON_CGEN,     //head class: generic/ordinary unit
    output  wire            o_MON_CSDR,     //head class: SDRAM unit
    output  wire            o_MON_WR,       //head direction
    output  wire            o_MON_BST,      //head is a 4-beat line burst
    input   wire            i_MON_A2SDR,    //BSC DRAMTP decode: area 2 is SDRAM
    input   wire            i_MON_A3SDR,    //BSC DRAMTP decode: area 3 is SDRAM

    /* EXTERNAL CLEAN-LINE INVALIDATE (not silicon) - an outside agent drops one
       resident CLEAN line so a stale fill can be undone without a whole-cache
       flush. It borrows the memory-mapped associative tag path (p.113): the
       request is loaded into cur_* like an mm write with addr[3]=1 (associative)
       and a {V,U}=0 data word, so the existing S_MMTAG_WR arm does the work and
       the tag + LRU are left untouched. A DIRTY match is refused, not written
       back - the agent owns that policy. */
    input   wire            i_INV_REQ,      //1-cycle pulse; honoured only when o_INV_RDY
    input   wire    [28:0]  i_INV_ADDR,     //physical address: tag = [28:10], set = [11:4]
    output  wire            o_INV_RDY,      //the hook may be armed at this edge
    output  logic           o_INV_DONE,     //1-cycle completion pulse
    output  logic           o_INV_HIT,      //a way matched and V was cleared (with DONE)
    output  logic           o_INV_DIRTY,    //the matching way had U=1: nothing was done (with DONE)

    /* L-BUS LOCAL EXCEPTION-REGISTER READ LINE (exc_handler group; that module owns the
       registers AND the decode) - a port on the live D response mux. */
    input   wire            i_LMMIO_EXC_HIT,    //the running access targets an exc_handler register
    input   wire            i_LMMIO_EXC_HIT_LIVE, //same decode off the LIVE address (accept-edge
                                                  //dispatch classification; write forward)
    input   wire    [31:0]  i_LMMIO_EXC_RDATA,  //that register's read value (stable for the resolve cycle)
    //Fire-and-forget exc-register WRITE forward: the cache accepts the access (local-register
    //class) and pulses this; exc_handler keys its commit on the live L-bus addr/wdata it snoops.
    output  wire            o_LMMIO_EXC_WE
);

///////////////////////////////////////////////////////////
//////  Cache-Control Registers (CCR/CCR2 MMIO)
////

localparam logic [31:0] ADDR_CCR       = 32'hFFFF_FFEC;
localparam logic [31:0] ADDR_CCR2_P4   = 32'hA400_00B0;

logic           ccr_ce;     //cache enable bit; see p.106
logic           ccr_wt;     //write-through bit for P0/U0/P3 (1=WT, 0=write-back)
logic           ccr_cb;     //write-back/through switch for P1 (1=write-back)
logic   [31:0]  ccr2;       //way-lock controls; stored only (DSP-gated, unused)
logic           flush_req;  //CCR.CF requested a flush; bank-swapped from S_IDLE

(* direct_enable *) wire cen = i_CEN; //architectural edge enable; binds to DFF CE

//L-bus (P4) local registers, served on the MAIN live D response path. CCR/CCR2 live here;
//the exc_handler group arrives pre-selected on i_LMMIO_EXC_* (a port on the response mux).
//The decodes are edge latches off the live AGU address (like i_LMMIO_EXC_HIT in cpu_core),
//captured with bram_*: the 32-bit compares spend the request cycle in parallel with the
//RAM address capture, not the resolve cycle. NO handshake: a read is a live D response
//(res_d below), a write commits at the dispatch edge (fire-and-forget).
logic           bram_is_ccr;    //edge latch: running access == ADDR_CCR
logic           bram_is_ccr2;   //edge latch; no TLB: the phys 0x0400_ variant is unused
wire            bram_is_lmmio = bram_is_ccr || bram_is_ccr2 || i_LMMIO_EXC_HIT;
wire    [31:0]  lmmio_rdata   = bram_is_ccr  ? {29'd0, ccr_cb, ccr_wt, ccr_ce} :
                                bram_is_ccr2 ? ccr2 :
                                               i_LMMIO_EXC_RDATA;


///////////////////////////////////////////////////////////
//////  Controller State
////

typedef enum logic [4:0] {
    S_IDLE,         //RUNNING: accept live, resolve bram_* one cycle later
    S_STORE_WR,     //store hit (write-through): write the merged word back to the data bank
    S_ALLOC_WR,     //write-allocate: merge the store into the filled line (U=1)
    S_WBUF_RD,      //write-back buffer: present a victim-word read
    S_WBUF_CAP,     //write-back buffer: capture the victim word
    S_WBUF_WAIT,    //write-back buffer busy: wait for the drain engine to free it
    S_IFILL_REQ,    //instruction line fill: request a 16-bit halfword
    S_IFILL_WAIT,
    S_DFILL_REQ,    //data line fill: request a 32-bit longword
    S_DFILL_WAIT,
    S_STORE_REQ,    //write-through of a store
    S_STORE_WAIT,
    S_IBYP_REQ,     //non-cacheable instruction access
    S_IBYP_WAIT,
    S_DBYP_REQ,     //non-cacheable / write-through store-miss data access
    S_DBYP_WAIT,
    S_MMTAG,        //memory-mapped tag array: read / decide
    S_MMTAG_WR,     //memory-mapped tag array: write
    S_MMDATA,       //memory-mapped data array: read / write
    S_INV_RD,       //external invalidate: dead cycle so the RAMs capture cur_addr's set
    S_INV,          //external invalidate: decide off the associative compare
    S_CPY_FIN       //fill faulted mid victim copy: finish the copy, then idle
} state_t;

state_t         state;

//Post-write-back-buffer-load destination.
localparam logic [1:0] AW_IFILL = 2'd0;
localparam logic [1:0] AW_DFILL = 2'd1;
localparam logic [1:0] AW_MMTAG = 2'd2;
logic   [1:0]   after_wb;

//Access context for whichever request the MISS FSM is currently servicing.
logic           cur_is_data;    //1 = data (MA) access, 0 = instruction (IF) access; cpu_core_tb I/D probe
logic   [31:0]  cur_addr;
logic           cur_write;
logic           cur_pref;       //current access is a PREF line allocate (read-like, no data out)
logic   [1:0]   cur_size;
logic   [31:0]  cur_wdata;
logic   [3:0]   cur_wstrb;
logic           cur_lock;
logic   [1:0]   cur_way;        //resolved hit/victim/addressed way
logic           mm_assoc_wr;    //memory-mapped tag write is associative (keep tag/LRU)
logic           inv_ext;        //the mm tag write in flight is the EXTERNAL invalidate, not software
logic   [1:0]   fill_word;      //line fill: 4 longwords per line, WRAPPING from the missed word
logic   [31:0]  fill_base;
logic   [18:0]  victim_tag;     //evicted way's tag, for the write-back address

//Write-back buffer (one cache line + its physical address). See Fig 5.5.
logic           wb_valid;
logic   [31:4]  wb_pa;          //PA[31:4] of the buffered line
logic   [31:0]  wb_data [0:3];
logic   [1:0]   wb_load_word;   //victim copy-in progress
logic   [1:0]   wb_drain_word;  //drain-out progress
logic           wait_to_wbuf;   //the fill's victim is dirty: copy it to the buffer during the fill

//Overlapped victim copy (fill states). cpy_ptr wraps from the missed word like fill_word;
//cpy_cnt counts issued reads (4 = done); cpy_q_* = the read issued last cycle, whose RAM q
//is captured into wb_data this cycle (one-cycle registered read).
logic   [1:0]   cpy_ptr;
logic   [2:0]   cpy_cnt;
logic           cpy_q_vld, cpy_q_last;
logic   [1:0]   cpy_q_ptr;

//Drain engine (see header). One-hot: d_req = beat call up, d_wait = beat outstanding.
//drn_bus = d_req|d_wait kept as its OWN flops (sim-asserted) so no consumer decodes:
//drn_bus feeds the I_BUS field muxes, drn_bus_c the control legs (fanout split).
logic           d_req, d_wait;
(* preserve *) logic         drn_bus, drn_bus_c;
(* preserve *) logic         drn_vld_q;     //drain package head valid (= d_req, EREQ export)
logic   [1:0]   drn_cls_q;      //drain package class, frozen with wb_pa at the launch edge
//Locked (TAS) pair open: a locked read was accepted, its write not yet - a drain write
//in between would clear the BSC/arb lock holds (bsc e_lock_hold, ibus_arb cpu_lock_hold).
logic           lock_open_q;

logic           mem_pending;

//Per-side REGISTERED responses (miss/bypass/MMIO completions, and any live hit
//response the pipe could not consume in its resolve cycle - the retirement path).
//Held until the owning master retires them.
logic           rsp_valid_i;
logic   [15:0]  rsp_inst;
logic           rsp_fault_i;
logic   [15:0]  rsp_sib;        //fetch-pair sibling opcode held with rsp_inst (see LBus)
logic           rsp_pair_q;     //pair qualifier captured with it (even fetch, fault-free)
logic           rsp_valid_d;
logic   [31:0]  rsp_rdata;
logic           rsp_fault_d;

//Bypass-fetch reuse buffer: a non-cacheable fetch reads a full longword but the pipe
//consumes 16 bits; keep the word so the sibling halfword needs no second bus run
//(the real chip also fetches 32 bits per external access). Mirrors MEMORY: loaded
//only from a fault-free bus read, dropped on any external write accept.
logic           ibyp_buf_valid;
logic   [31:2]  ibyp_buf_addr;  //longword address of the buffered word
logic   [31:0]  ibyp_buf_data;

///////////////////////////////////////////////////////////
//////  Lookup pipeline registers (request-edge captures)
////

//bram_* : the access captured at the last edge, phase-aligned with the RAM q.
//This IS the access being resolved this cycle. Latched UNCONDITIONALLY off the
//live grant every edge (read-ahead; a HIT costs 0 bubbles); cur_* backs it up
//on a dispatch.
logic           bram_is_data;   //1 = data (MA), 0 = instruction (IF)
logic   [31:0]  bram_addr;
logic           bram_write;
logic   [1:0]   bram_size;
logic   [3:0]   bram_wstrb;     //COMBINATIONAL - derived from bram_size/bram_addr below
logic           bram_pref;
logic           bram_lock;
//Store data captured WITH the descriptor: the commit happens at the resolve edge,
//one full cycle after capture, and by then the live pipe wdata belongs to the NEXT
//access (the dclk lock-step argument no longer holds across a whole cycle).
logic   [31:0]  bram_wdata_q;

//resq_q: the (bram_*, RAM q) pair captured at the last edge is a FRESH S_IDLE
//lookup (the read-address mux ran in S_IDLE). On the first cycle after an FSM
//excursion the pair is stale-mismatched (bram_* = the live/parked access, q =
//the FSM's cur-index read) - resq_q masks every resolve consumer then.
logic           resq_q;

//Accept captures: the request accepted at the last edge (its dispatch happens
//at the coming edge, off this cycle's resolve). At most one is set.
logic           acc_d_q;
logic           acc_i_q;

//Store byte-strobe DERIVED from the latched size + address low bits (no wstrb
//latch needed). Size encoding matches int_pipe mem_size_t (0=byte, 1=word, else long).
always_comb begin
    case(bram_size)
        2'd0:    bram_wstrb = BIG_ENDIAN ? (4'b1000 >> bram_addr[1:0]) : (4'b0001 << bram_addr[1:0]);  //byte
        2'd1:    bram_wstrb = BIG_ENDIAN ? (bram_addr[1] ? 4'b0011 : 4'b1100)                            //word
                                         : (bram_addr[1] ? 4'b1100 : 4'b0011);
        default: bram_wstrb = 4'b1111;                                                                   //long
    endcase
end

//Running-access address classification - edge latches off the live AGU address,
//captured with bram_*. The region decodes (2 LUT over the adder MSBs) spend the
//request cycle in PARALLEL with the bram_addr capture, off the resolve cone.
logic           bram_wb_mode_p1;    //edge latch: addr in P1 (write-back mode from CCR.CB; p.105)
logic           bram_region_c;      //edge latch: cacheable region (not P2/P4; pkg cacheable())
logic           bram_is_tagarr;     //edge latch: P4 tag-array window 0xF0 (p.112)
logic           bram_is_dataarr;    //edge latch: P4 data-array window 0xF1 (p.112)

wire            bram_wb_mode = bram_wb_mode_p1 ? ccr_cb : ~ccr_wt;

//Cacheability of the running access (D needs !lock; both need CCR.CE).
wire            bram_cacheable_d = ccr_ce && bram_region_c && !bram_lock;
wire            bram_cacheable_i = ccr_ce && bram_region_c;


///////////////////////////////////////////////////////////
//////  Tag / LRU / Data RAM Instances and Controls
////

//SINGLE address source (DATA priority over INSTRUCTION, h12p0.pdf 7.4.1). PIPE_L_BUS.req_addr
//IS the time-shared AGU output - data EA on an MA cycle, fetch PC on an IF cycle - so the RAM
//read index and the bram_* capture take it DIRECTLY. grant_d is the SHALLOW role bit
//(data-present = !req_fetch); the pipeline asserts req_fetch only when no D access is
//presented, so D priority is preserved.
logic   [7:0]   grant_idx;
logic   [1:0]   grant_word;
wire            grant_d     = !PIPE_L_BUS.req_fetch;                          //data cycle (shallow)
wire            d_req_valid = PIPE_L_BUS.req_valid && !PIPE_L_BUS.req_fetch;
wire            i_req_valid = PIPE_L_BUS.req_valid &&  PIPE_L_BUS.req_fetch;
//RAM read index rides the pipe's 12-bit index-slice TWIN (== req_addr[11:2] every
//cycle, sim-asserted in int_pipe): its whole mux+adder cone is private to this
//consumer, so the fitter can place it AT the RAM block. All other req_addr
//consumers (compare/decode/captures) keep the shared AGU output.
assign  grant_idx  = PIPE_L_BUS.req_addr_idx[11:4];
assign  grant_word = PIPE_L_BUS.req_addr_idx[3:2];

//Simple-dual-port (1R1W): read port presents the live-grant lookup, the miss-FSM
//victim/array read, or the mm-dispatch redirect; write port carries the commits.
logic   [7:0]   tag_raddr;          //read-port index
logic   [7:0]   tag_waddr;          //write-port index
logic   [3:0]   tag_we;
logic   [18:0]  tag_wdata;
logic   [18:0]  tag_rdata [0:3];    //tag[18:0] only (write-through bypassed)

//VU = {V (valid), U (dirty)} per way, split out of the tag word into the
//DOUBLE-depth shadow-swapped RAM (see the flush note in the header).
logic   [8:0]   vu_raddr;           //{active bank, set}
logic   [8:0]   vu_waddr;           //{bank, set}: active commit or shadow scrub
logic   [3:0]   vu_we;
logic   [1:0]   vu_wdata;           //{V, U}
logic   [1:0]   vu_rdata [0:3];     //(write-through bypassed)

logic   [8:0]   lru_raddr;          //{active bank, set}
logic   [8:0]   lru_waddr;
logic           lru_we;
logic   [5:0]   lru_wdata;
logic   [5:0]   lru_rdata;          //6-bit pseudo-LRU for the set; see p.104

//Shadow-bank flush state. NO reset term on either: they must survive a manual
//reset exactly like the RAM contents (p.104: reset keeps V/U/LRU; a mid-scrub
//reset must not re-mark a half-dirty shadow as clean). Power-up: both banks
//are zero, so the scrub starts DONE.
logic           vu_bank   = 1'b0;   //active V/U/LRU bank half
logic   [8:0]   scrub_idx = 9'h100; //shadow clear-walk position; [8] = done

logic   [9:0]   data_raddr;         //read-port {index, word}
logic   [9:0]   data_waddr;         //write-port {index, word}
logic   [9:0]   data_caddr;         //per-miss-state {index, word}
logic   [3:0]   data_we;            //per-way write enable
logic   [3:0]   data_bwe;           //per-BYTE lane enable (sub-word store; 1111 on fills)
logic   [31:0]  data_wdata;
logic   [31:0]  data_rdata [0:3];   //one word per way, read in parallel (bypassed)

//Hit / victim resolve from the registered reads (valid this cycle off bram_*).
logic   [3:0]   hit_w;
logic           hit;
logic   [1:0]   hit_way;
logic   [1:0]   victim;
logic   [3:0]   victim_oh;          //one-hot victim (parallel form; rows disjoint, see pkg)
logic   [3:0]   dirty_w;            //per-way V && U off the tag q - one LUT each
logic           victim_dirty;       //victim way holds a dirty line: 2 PARALLEL levels off
                                    //the RAM q, replacing lru->encode->tag_rdata[victim]
logic   [18:0]  victim_tag_w;       //tag of the victim way, one-hot AND-OR (no index chain)
logic   [31:0]  hit_word;           //the addressed longword of the hit way
logic   [3:0]   hit_pri;            //priority one-hot of hit_w (way0 wins ... way3 default)
logic   [5:0]   lru_wdata_hit;      //flat lru_update(hit_way, lru_rdata)

//Memory-mapped tag-array way selection (the MISS-FSM mm access in cur_*).
logic   [1:0]   mm_way;             //addr-field way
logic   [3:0]   mm_match_w;         //associative tag match per way
logic           mm_match;
logic   [1:0]   mm_match_way;
logic   [1:0]   mm_sel_way;         //assoc -> matched way, else addr-field way

// synthesis translate_off
//Exhaustive check (64 LRU codes): the one-hot victim must be one-hot and encode the same
//way as the priority casez form for every code, including the all-zero reset default.
initial begin
    for(int i = 0; i < 64; i++) begin
        logic [3:0] oh;
        logic [1:0] enc;
        oh  = lru_victim_oh(i[5:0]);
        enc = lru_victim(i[5:0]);
        if($countones(oh) != 1 || !oh[enc])
            $fatal(1, "lru_victim_oh mismatch: lru=%06b oh=%04b enc=%0d", i[5:0], oh, enc);
    end
end
// synthesis translate_on

//EARLY store-commit qualifier: every run_d_store_wb factor EXCEPT the tag compare -
//edge-latched classify bits plus the pair-freshness gate, one LUT plane.
//!flush_req: a flush-wait resolve reads the dying bank - its commit is dead
//anyway (the swap invalidates the line), and suppressing it frees the VU/LRU
//write ports so the scrub can run at full speed while accepts are blocked.
//acc_d_q: only an ACCEPTED store commits. The descriptor is captured every edge, valid
//or not, and the pipe drives write-shaped fields on cycles that are no store at all
//(TST.B evaluate slot, a stalled or killed EX store) - those must leave the array alone.
wire    store_wb_qual = resq_q && acc_d_q && !flush_req && bram_is_data && bram_write &&
                        !bram_pref && bram_cacheable_d && bram_wb_mode;

always_comb begin
    //Hit resolve of the running access (bram_*). tag/vu/data q were read at
    //bram's capture edge at its index, so they match bram_* this cycle.
    hit_w[0] = vu_rdata[0][1] && (tag_rdata[0] == tag_of(bram_addr));
    hit_w[1] = vu_rdata[1][1] && (tag_rdata[1] == tag_of(bram_addr));
    hit_w[2] = vu_rdata[2][1] && (tag_rdata[2] == tag_of(bram_addr));
    hit_w[3] = vu_rdata[3][1] && (tag_rdata[3] == tag_of(bram_addr));
    //Priority one-hot mirroring hit_way (= w0?0:w1?1:w2?2:3, so way 3 is the default row;
    //rows only matter when lru_we is set, i.e. on a real hit).
    hit_pri[0] =  hit_w[0];
    hit_pri[1] = !hit_w[0] &&  hit_w[1];
    hit_pri[2] = !hit_w[0] && !hit_w[1] && hit_w[2];
    hit_pri[3] = !hit_w[0] && !hit_w[1] && !hit_w[2];
    //Flat lru_update(hit_way, lru_rdata): AND-OR of the four per-way candidates (see
    //cache_pkg lru_update - each row is constants + lru_rdata bit moves, zero logic).
    lru_wdata_hit = ({6{hit_pri[0]}} & lru_update(2'd0, lru_rdata)) |
                    ({6{hit_pri[1]}} & lru_update(2'd1, lru_rdata)) |
                    ({6{hit_pri[2]}} & lru_update(2'd2, lru_rdata)) |
                    ({6{hit_pri[3]}} & lru_update(2'd3, lru_rdata));
    hit      = |hit_w;
    hit_way  = hit_w[0] ? 2'd0 : hit_w[1] ? 2'd1 : hit_w[2] ? 2'd2 : 2'd3;
    //Flatten hit data selection; non-assoc tag writes can create duplicate tags, p.112.
    hit_word = ({32{hit_w[0]}} & data_rdata[0]) |
               ({32{hit_w[1]}} & data_rdata[1]) |
               ({32{hit_w[2]}} & data_rdata[2]) |
               ({32{hit_w[3]}} & data_rdata[3]);
    victim   = lru_victim(lru_rdata);
    victim_oh    = lru_victim_oh(lru_rdata);
    dirty_w[0]   = vu_rdata[0][1] && vu_rdata[0][0];
    dirty_w[1]   = vu_rdata[1][1] && vu_rdata[1][0];
    dirty_w[2]   = vu_rdata[2][1] && vu_rdata[2][0];
    dirty_w[3]   = vu_rdata[3][1] && vu_rdata[3][0];
    victim_dirty = |(dirty_w & victim_oh);
    victim_tag_w = ({19{victim_oh[0]}} & tag_rdata[0]) |
                   ({19{victim_oh[1]}} & tag_rdata[1]) |
                   ({19{victim_oh[2]}} & tag_rdata[2]) |
                   ({19{victim_oh[3]}} & tag_rdata[3]);

    //Memory-mapped: way from addr[13:12]; associative compares tag field to all ways.
    //Off cur_* - the mm access is owned by the MISS FSM (S_MMTAG) in cur_*.
    mm_way       = cur_addr[13:12];
    mm_match_w[0] = vu_rdata[0][1] && (tag_rdata[0] == cur_wdata[28:10]);
    mm_match_w[1] = vu_rdata[1][1] && (tag_rdata[1] == cur_wdata[28:10]);
    mm_match_w[2] = vu_rdata[2][1] && (tag_rdata[2] == cur_wdata[28:10]);
    mm_match_w[3] = vu_rdata[3][1] && (tag_rdata[3] == cur_wdata[28:10]);
    mm_match     = |mm_match_w;
    mm_match_way = mm_match_w[0] ? 2'd0 : mm_match_w[1] ? 2'd1 : mm_match_w[2] ? 2'd2 : 2'd3;
    mm_sel_way   = cur_addr[3] ? mm_match_way : mm_way;     //addr[3] = associative bit
end

//Running-access classification (combinational, off bram_* + resolve). Response terms
//are gated by the accept capture (only an accepted access is answered), and so is
//the store commit (store_wb_qual): nothing unaccepted ever changes cache state.
wire    run_d_hit_load  = bram_is_data && !bram_write && !bram_pref &&
                          bram_cacheable_d && hit;
wire    run_d_hit_pref  = bram_is_data && bram_pref &&
                          bram_cacheable_d && hit;
wire    run_i_hit       = !bram_is_data && bram_cacheable_i && hit;
//Every factor of the MRU-update terms above EXCEPT the compare, for the LRU write
//enable: lru_we = lru_mru_qual && hit (one LUT after the compares).
//!flush_req frees the port for the scrub, like store_wb_qual above.
wire    lru_mru_qual =
        resq_q && !flush_req &&
                  ((bram_is_data && bram_cacheable_d &&
                    ((!bram_write && !bram_pref) || bram_pref ||
                     (bram_write && !bram_pref && bram_wb_mode))) ||
                   (!bram_is_data && bram_cacheable_i));

//Live response of the running access. A write-back store hit is a NOTIFY: it commits
//its bank word (data_we) but raises NO response - the pipe retires it on accept
//(ma_cpl_now). Local L-bus MMIO (CCR/CCR2/exc) READ resolves like a hit: lmmio_rdata
//is an added input to the res_d_rdata mux, selected off the latched classify. No RAM hit needed.
wire            run_d_lmmio_read = bram_is_data && !bram_write && bram_is_lmmio;
wire            res_d_valid = run_d_hit_load || run_d_hit_pref || run_d_lmmio_read;
wire    [31:0]  res_d_rdata = run_d_lmmio_read ? lmmio_rdata :
                              run_d_hit_load   ? hit_word    : 32'd0;   //pref returns no data
wire            res_i_valid = run_i_hit;
wire    [15:0]  res_i_inst  = pick_inst(hit_word, bram_addr[1], BIG_ENDIAN);
//Fetch-pair sibling: the hit longword's OTHER halfword (LBus rsp_inst_sib).
wire    [15:0]  res_i_sib   = pick_inst(hit_word, !bram_addr[1], BIG_ENDIAN);

//LIVE (accept-edge) classification of the request being accepted THIS edge. Dispatches
//whose target does not depend on the resolve - non-cacheable bypass, the memory-mapped
//array windows, CCR/CCR2 writes, the non-cacheable PREF ack - happen AT the accept edge
//(as the dclk design did), so those accesses keep their dclk cycle counts. Only the
//cacheable hit/miss decisions wait for the resolve (the acc_*_q arm). These decodes sit
//on the live AGU output; they feed only the state/cur_* capture at this edge.
wire            live_region_c   = cacheable(PIPE_L_BUS.req_addr);
wire            live_is_tagarr  = PIPE_L_BUS.req_addr[31:24] == 8'hF0;
wire            live_is_dataarr = PIPE_L_BUS.req_addr[31:24] == 8'hF1;
wire            live_is_ccr     = PIPE_L_BUS.req_addr == ADDR_CCR;
wire            live_is_ccr2    = PIPE_L_BUS.req_addr == ADDR_CCR2_P4;
wire            live_is_lmmio   = live_is_ccr || live_is_ccr2 || i_LMMIO_EXC_HIT_LIVE;
wire            live_pref       = grant_d && i_PIPE_D_PREF;
wire            live_cacheable_d = ccr_ce && live_region_c && !PIPE_L_BUS.req_lock;
wire            live_cacheable_i = ccr_ce && live_region_c;
//Bypass-buffer hit: the live fetch targets the buffered longword. Feeds only the
//S_IDLE registered-response arm (internal regs) - never the external request pins.
wire            ibyp_buf_hit    = ibyp_buf_valid &&
                                  (PIPE_L_BUS.req_addr[31:2] == ibyp_buf_addr);
//Live store byte-strobe (cur_wstrb capture at a live dispatch); twin of bram_wstrb.
logic   [3:0]   live_wstrb;
always_comb begin
    case(PIPE_L_BUS.req_size)
        2'd0:    live_wstrb = BIG_ENDIAN ? (4'b1000 >> PIPE_L_BUS.req_addr[1:0])
                                         : (4'b0001 << PIPE_L_BUS.req_addr[1:0]);
        2'd1:    live_wstrb = BIG_ENDIAN ? (PIPE_L_BUS.req_addr[1] ? 4'b0011 : 4'b1100)
                                         : (PIPE_L_BUS.req_addr[1] ? 4'b1100 : 4'b0011);
        default: live_wstrb = 4'b1111;
    endcase
end

///////////////////////////////////////////////////////////
//////  Shadow-Bank Flush (swap + background scrub)
////

wire    scrub_done = scrub_idx[8];
//SWAP: serviced from S_IDLE like the old walk (same serialisation point), so
//no in-flight resolve can straddle it. The pair captured AT the swap edge read
//the dying bank - resq_q marks it stale below, exactly the FSM-excursion rule.
wire    flush_swap = (state == S_IDLE) && flush_req && scrub_done;
//Write-port-busy cycles, SHALLOW terms only (state decode + bus flags). Active
//VU/LRU writes exist ONLY in: S_IDLE fresh resolves (both quals carry resq_q
//and !flush_req), fill-WAIT response beats (any beat blocks - conservative),
//and S_MMTAG_WR. Everything else is a free write slot for the scrub.
wire    scrub_busy = ((state == S_IDLE) && resq_q && !flush_req) ||
                     (state == S_MMTAG_WR) ||
                     (((state == S_IFILL_WAIT) || (state == S_DFILL_WAIT)) &&
                      I_BUS.rsp_valid && I_BUS.rsp_ready);
wire    scrub_fire = !scrub_done && !scrub_busy;    //write one shadow set this edge

//No reset (see the declaration note); flush_swap and scrub_fire are exclusive
//by construction (scrub_done true in one, false in the other).
always_ff @(posedge i_CLK) begin if(cen) begin
    if(flush_swap) begin
        vu_bank   <= ~vu_bank;
        scrub_idx <= 9'd0;          //begin scrubbing the just-retired half
    end
    else if(scrub_fire) scrub_idx <= scrub_idx + 9'd1;
end end

// synthesis translate_off
//Swap-edge oracle: the shadow half being swapped INTO must be fully scrubbed
//(all V/U and LRU zero), and no active-bank write may share the swap edge.
always @(posedge i_CLK) if(i_RST_n && cen && flush_swap) begin
    for(int k = 0; k < 256; k++) begin
        if(u_lru.ram[{~vu_bank, k[7:0]}] != 6'd0)
            $fatal(1, "flush_swap: LRU shadow set %02h not scrubbed", k);
        if(g_way[0].u_vu.ram[{~vu_bank, k[7:0]}] != 2'd0 ||
           g_way[1].u_vu.ram[{~vu_bank, k[7:0]}] != 2'd0 ||
           g_way[2].u_vu.ram[{~vu_bank, k[7:0]}] != 2'd0 ||
           g_way[3].u_vu.ram[{~vu_bank, k[7:0]}] != 2'd0)
            $fatal(1, "flush_swap: VU shadow set %02h not scrubbed", k);
    end
    if(lru_we || vu_we != 4'b0000)
        $fatal(1, "flush_swap coincides with a VU/LRU write");
end
// synthesis translate_on

// synthesis translate_off
//Drain-engine invariants: the preserved copies equal the one-hot decode, the two
//one-hot bits never overlap, and the main FSM never sits in a WAIT state under a drain.
always @(posedge i_CLK) if(i_RST_n && cen) begin
    if(drn_bus !== (d_req || d_wait) || drn_bus_c !== drn_bus || drn_vld_q !== d_req)
        $fatal(1, "drain engine: drn_bus/drn_bus_c/drn_vld_q out of step with d_req/d_wait");
    if(d_req && d_wait)
        $fatal(1, "drain engine: d_req and d_wait both set");
    if(drn_bus && mem_pending)
        $fatal(1, "drain engine: main transaction outstanding under a drain");
    if(mem_pending !== main_wait)
        $fatal(1, "mem_pending out of step with the WAIT-state decode");
    //Overlapped copy: a fault-free fill completes only after the victim copy finished
    //(copy word k is read at entry+1+k, fill word k lands at entry+2+2k at the earliest).
    if((state == S_IFILL_WAIT || state == S_DFILL_WAIT) && I_BUS.rsp_valid && I_BUS.rsp_ready &&
       !I_BUS.rsp_fault && fill_last && wait_to_wbuf && !(cpy_cnt[2] && !cpy_q_vld))
        $fatal(1, "victim copy overtaken by its fill");
    //and no fill beat ever writes a victim word the copy has not read yet
    if((state == S_IFILL_WAIT || state == S_DFILL_WAIT) && wait_to_wbuf && |data_we &&
       !cpy_cnt[2] && ((fill_word - cur_addr[3:2]) >= (cpy_ptr - cur_addr[3:2])))
        $fatal(1, "fill beat writes victim word %0d before the copy read it", fill_word);
end
// synthesis translate_on

//Tag RAM controls. Entry = tag[18:0]; V/U live in the VU RAM below. The tag is
//written ONLY on a fill validate and a non-assoc mm write - a store-hit U set
//and a fill-fault invalidate are VU-only (the stale tag is unreachable at V=0).
always_comb begin
    tag_we    = 4'b0000;
    tag_wdata = tag_of(cur_addr);
    //Read port: live grant while RUNNING (mm dispatch redirects to the serviced
    //index); the serviced index in miss states. Write port: cur index (all
    //remaining tag writes are FSM-owned).
    tag_raddr = (state == S_IDLE) ? grant_idx : cur_addr[11:4];
    tag_waddr = cur_addr[11:4];
    //Fill tag update: completion validates the line (fault handling is VU-only).
    if((state == S_IFILL_WAIT || state == S_DFILL_WAIT) &&
       I_BUS.rsp_valid && I_BUS.rsp_ready && !I_BUS.rsp_fault && fill_last)
        tag_we[cur_way] = 1'b1;
    if(state == S_MMTAG_WR) begin
        //Memory-mapped tag write. Associative keeps the tag (VU-only write);
        //non-associative writes the full tag field.
        tag_wdata = cur_wdata[28:10];
        if(!mm_assoc_wr) tag_we[cur_way] = 1'b1;
    end
end

//VU RAM controls - mirrors the old tag-block V/U arms. DATAIN is set off state
//ONLY: the deep resolve gates just the 1-bit WEs, keeping the tag-compare cone
//off the M10K datain input registers (same discipline as the tag block).
always_comb begin
    vu_we    = 4'b0000;
    vu_wdata = 2'b11;                               //S_IDLE store U-set value {V,U}
    vu_raddr = {vu_bank, tag_raddr};                //reads track the tag read, active bank
    vu_waddr = {vu_bank, (state == S_IDLE) ? bram_addr[11:4] : cur_addr[11:4]};
    if(scrub_fire) begin
        vu_waddr = {~vu_bank, scrub_idx[7:0]};      //clear one shadow set, all ways
        vu_wdata = 2'b00;
        vu_we    = 4'b1111;
    end
    else if(state == S_IDLE) begin
        //1-cycle write-back store hit: set the dirty bit on the hit way, but only
        //when it is not already dirty - so a run of stores to a now-dirty line
        //skips the write. (WT hits never set U.)
        vu_we[0] = store_wb_qual && hit_w[0] && !vu_rdata[0][0];
        vu_we[1] = store_wb_qual && hit_w[1] && !vu_rdata[1][0];
        vu_we[2] = store_wb_qual && hit_w[2] && !vu_rdata[2][0];
        vu_we[3] = store_wb_qual && hit_w[3] && !vu_rdata[3][0];
    end
    else if(state == S_IFILL_WAIT && I_BUS.rsp_valid && I_BUS.rsp_ready) begin
        //A mid-line FAULT INVALIDATES the victim way: earlier beats already
        //overwrote its data words, and the old tag would otherwise stay valid
        //over the half-filled line (victim-integrity golden).
        if(I_BUS.rsp_fault) begin
            vu_wdata        = 2'b00;
            vu_we[cur_way]  = 1'b1;
        end
        else if(fill_last) begin
            vu_wdata        = 2'b10;                //validate clean
            vu_we[cur_way]  = 1'b1;
        end
    end
    else if(state == S_DFILL_WAIT && I_BUS.rsp_valid && I_BUS.rsp_ready) begin
        if(I_BUS.rsp_fault) begin
            vu_wdata        = 2'b00;
            vu_we[cur_way]  = 1'b1;
        end
        else if(fill_last) begin
            vu_wdata        = {1'b1, cur_write};    //U=1 for write-allocate
            vu_we[cur_way]  = 1'b1;
        end
    end
    else if(state == S_MMTAG_WR) begin
        vu_wdata        = {cur_wdata[0], cur_wdata[1]};     //mm word: bit0=V, bit1=U (p.113)
        vu_we[cur_way]  = 1'b1;
    end
end

//LRU RAM controls.
always_comb begin
    lru_we    = 1'b0;
    lru_wdata = lru_wdata_hit;      //flat form (== lru_update(hit_way, lru_rdata))
    lru_raddr = {vu_bank, (state == S_IDLE) ? grant_idx : cur_addr[11:4]};
    if(scrub_fire) begin
        lru_waddr = {~vu_bank, scrub_idx[7:0]};
        lru_wdata = 6'd0;
        lru_we    = 1'b1;
    end
    else begin
        lru_waddr = {vu_bank, (state == S_IDLE) ? bram_addr[11:4] : cur_addr[11:4]};
        if(state == S_IDLE) begin
            //Mark the hit way MRU on any running hit (load / inst / write-back store).
            //FLAT WE: lru_mru_qual folds every run_* factor except the compare.
            if(lru_mru_qual && (hit_w[0] || hit_w[1] || hit_w[2] || hit_w[3])) begin
                lru_we    = 1'b1;
                lru_wdata = lru_wdata_hit;
            end
        end
        else if((state == S_IFILL_WAIT || state == S_DFILL_WAIT) &&
                I_BUS.rsp_valid && I_BUS.rsp_ready &&
                !I_BUS.rsp_fault && fill_last) begin
            lru_wdata = lru_update(cur_way, lru_rdata);
            lru_we    = 1'b1;
        end
        else if(state == S_MMTAG_WR && !mm_assoc_wr) begin
            lru_wdata = cur_wdata[9:4];                 //software sets LRU from the data field
            lru_we    = 1'b1;
        end
    end
end

//Victim-copy read states (registered decode): both fill REQ/WAIT pairs + S_CPY_FIN.
wire    cpy_rd_st = (state == S_IFILL_REQ) || (state == S_IFILL_WAIT) ||
                    (state == S_DFILL_REQ) || (state == S_DFILL_WAIT) || (state == S_CPY_FIN);
wire    cpy_go    = cpy_rd_st && wait_to_wbuf && !cpy_cnt[2];   //issue one victim read

//Data bank controls. Reads use {index, word}; writes target one way's bank. Sub-word
//stores use the M10K BYTE lanes (data_bwe): unstrobed bytes keep the array content.
//datain is the raw store/fill word - EARLY sources only (captured wdata / cur_* / MEM
//rsp) - and the deep tag-compare resolve drives only the 1-bit way enables.
always_comb begin
    data_we    = 4'b0000;
    data_bwe   = 4'b1111;
    data_wdata = 32'd0;
    data_caddr = {cur_addr[11:4], cur_addr[3:2]};
    unique case(state)
        S_IDLE: begin
            //1-cycle write-back store hit: commit the strobed bytes at this resolve edge.
            //datain and byte-lanes are UNCONDITIONAL off the running access (don't-care
            //unless a way WE fires). On (manual-discouraged, p.112) duplicate tags the
            //store commits to EVERY matching way, consistent with the OR-ed read resolve.
            data_wdata = bram_wdata_q;
            data_bwe   = bram_wstrb;
            data_we    = {4{store_wb_qual}} & hit_w;
        end
        S_STORE_WR: begin
            data_wdata = cur_wdata;
            data_bwe   = cur_wstrb;
            data_we    = 4'b0001 << cur_way;
        end
        S_ALLOC_WR: begin
            data_wdata = cur_wdata;
            data_bwe   = cur_wstrb;
            data_we    = 4'b0001 << cur_way;
        end
        S_WBUF_RD, S_WBUF_CAP:
            data_caddr = {cur_addr[11:4], wb_load_word};        //copy victim line out
        S_IFILL_WAIT, S_DFILL_WAIT: begin   //I and D fills both store one longword per beat
            data_caddr = {cur_addr[11:4], fill_word};
            data_wdata = I_BUS.rsp_rdata;
            if(I_BUS.rsp_valid && I_BUS.rsp_ready && !I_BUS.rsp_fault)
                data_we = 4'b0001 << cur_way;
        end
        S_MMDATA: begin
            data_wdata = cur_wdata;
            if(cur_write) data_we = 4'b0001 << cur_addr[13:12];
        end
        default: ;
    endcase
    //Read port: live grant while RUNNING (a live mm dispatch reads its own grant index,
    //so the mm state's first cycle sees cur_*'s q); the miss-state {index,word} otherwise.
    //The write port targets the store cell (bram) in S_IDLE, else the serviced cell (cur).
    //Fill states (and S_CPY_FIN) read the victim word for the overlapped copy; the write
    //port keeps data_caddr (the fill beat). The outer select stays the S_IDLE split.
    data_raddr = (state == S_IDLE) ? {grant_idx, grant_word} :
                 cpy_rd_st         ? {cur_addr[11:4], cpy_ptr} : data_caddr;
    data_waddr = (state == S_IDLE) ? {bram_addr[11:4], bram_addr[3:2]} : data_caddr;
end

genvar gw;
generate
    for(gw = 0; gw < 4; gw = gw + 1) begin : g_way
        cache_tag_ram_wt u_tag (
            .i_CLK    (i_CLK          ),
            .i_EN     (cen            ),
            .i_RADDR  (tag_raddr      ),
            .i_WE     (tag_we[gw]     ),
            .i_WADDR  (tag_waddr      ),
            .i_DI     (tag_wdata      ),
            .o_DO     (tag_rdata[gw]  )
        );
        cache_vu_ram_wt u_vu (
            .i_CLK    (i_CLK          ),
            .i_EN     (cen            ),
            .i_RADDR  (vu_raddr       ),
            .i_WE     (vu_we[gw]      ),
            .i_WADDR  (vu_waddr       ),
            .i_DI     (vu_wdata       ),
            .o_DO     (vu_rdata[gw]   )
        );
        cache_data_bank_wt u_data (
            .i_CLK    (i_CLK          ),
            .i_EN     (cen            ),
            .i_RADDR  (data_raddr     ),
            .i_WE     (data_we[gw]    ),
            .i_BWE    (data_bwe       ),  //byte lanes: sub-word store keeps unstrobed bytes
            .i_WADDR  (data_waddr     ),
            .i_DI     (data_wdata     ),
            .o_DO     (data_rdata[gw] )
        );
    end
endgenerate

cache_lru_ram_wt u_lru (
    .i_CLK    (i_CLK      ),
    .i_EN     (cen        ),
    .i_RADDR  (lru_raddr  ),
    .i_WE     (lru_we     ),
    .i_WADDR  (lru_waddr  ),
    .i_DI     (lru_wdata  ),
    .o_DO     (lru_rdata  )
);


///////////////////////////////////////////////////////////
//////  Bus Handshakes (DATA prioritised over INSTRUCTION)
////

//Live hit responses: only an ACCEPTED access is answered (acc_*_q implies the pair is
//fresh - an accept requires two consecutive S_IDLE cycles); state gating keeps a
//dispatched-away FSM run from re-presenting.
wire    hit_rsp_d = (state == S_IDLE) && acc_d_q && res_d_valid;
wire    hit_rsp_i = (state == S_IDLE) && acc_i_q && res_i_valid;

//Response channel arbitration. DATA has priority over INSTRUCTION: a held/registered D
//response must reach the waiting MA stage before a fetch response (which is only running
//ahead), else the fetch would shadow the D response forever and deadlock MA. rsp_fetch
//tells the pipeline which stage consumes. Live and registered responses of ONE side
//never coexist (a registered response blocks that side's accept), so each data field
//is a plain 2:1 live/registered pick.
wire    rsp_d_act = hit_rsp_d || rsp_valid_d;
wire    rsp_i_act = hit_rsp_i || rsp_valid_i;
wire    rsp_fetch_w = !rsp_d_act && rsp_i_act;              //D priority

assign  PIPE_L_BUS.rsp_valid = rsp_d_act || rsp_i_act;
assign  PIPE_L_BUS.rsp_fetch = rsp_fetch_w;
assign  PIPE_L_BUS.rsp_rdata = hit_rsp_d ? res_d_rdata : rsp_rdata;         //D-only 2:1
assign  PIPE_L_BUS.rsp_rdata_hit  = res_d_rdata;    //dual-aligner raw feeds (see LBus)
assign  PIPE_L_BUS.rsp_rdata_miss = rsp_rdata;
assign  PIPE_L_BUS.rsp_hit_d      = hit_rsp_d;      //post-alignment select
assign  PIPE_L_BUS.rsp_inst  = hit_rsp_i ? res_i_inst : rsp_inst;           //I-only 2:1
//Fetch pair: a live hit pairs on an even fetch (a hit never faults); registered
//responses carry the qualifier captured alongside them (LBus rsp_pair contract).
assign  PIPE_L_BUS.rsp_inst_sib = hit_rsp_i ? res_i_sib : rsp_sib;
assign  PIPE_L_BUS.rsp_pair     = hit_rsp_i ? !bram_addr[1] : (rsp_valid_i && rsp_pair_q);
//A hit never faults, and a registered response excludes a same-side live hit, so each
//fault line is a pure registered-flag product - no live select.
assign  PIPE_L_BUS.rsp_dfault = rsp_valid_d && rsp_fault_d;
assign  PIPE_L_BUS.rsp_ifault = rsp_valid_i && rsp_fault_i;

//Response consumes (the pipe routes rsp_ready by rsp_fetch).
wire    cons_d = rsp_d_act && !rsp_fetch_w && PIPE_L_BUS.rsp_ready;
wire    cons_i = rsp_i_act &&  rsp_fetch_w && PIPE_L_BUS.rsp_ready;

//Z-RESOLVE STALL (the single global-stall term): the access accepted last edge is
//dispatching into the FSM (or posting a squash ack) at the coming edge, so a new
//accept this edge would double-book the cache. Only the RESOLVE-dependent dispatch
//cases appear: everything classify-only dispatched LIVE at its accept edge, so its
//state/flush/rsp effects already show in the registered accept terms. The two
//"don't care" 1'b1 arms are accesses that left S_IDLE at their accept edge - the
//(state == S_IDLE) factor of the accepts kills those cycles regardless.
wire    d_clean = bram_pref       ? (!bram_cacheable_d || hit) :
                  bram_is_lmmio   ? 1'b1 :
                  bram_cacheable_d ? (hit && !(bram_write && !bram_wb_mode)) :
                  1'b1;
wire    i_clean = !bram_cacheable_i || hit;     //a squashed HIT is clean (drop-consumed);
                                                //a squashed miss posts rsp_valid_i
wire    z_ok    = !(acc_d_q || acc_i_q) || (acc_d_q ? d_clean : i_clean);

//Accept (live, resolve-free apart from z_ok): registered state/flags + the live
//request role. The accept captures (acc_*_q) at the edge are exactly valid && ready.
wire    d_req_ready = (state == S_IDLE) && !flush_req && !rsp_valid_d && z_ok;
wire    i_req_ready = (state == S_IDLE) && !flush_req && !rsp_valid_i && z_ok;

assign  PIPE_L_BUS.req_ready = PIPE_L_BUS.req_fetch ? i_req_ready : d_req_ready;

wire    acc_d_nx = d_req_valid && d_req_ready;
wire    acc_i_nx = i_req_valid && i_req_ready;

//Exc-register write forward: the access is being accepted as a local register and it is
//an exc-group write. CCR/CCR2 writes commit inside the cache instead; exc-group writes
//are owned by exc_handler, so pulse it at the accept edge (fire-and-forget, one cycle);
//exc_handler snoops the live L-bus addr/wdata itself.
assign  o_LMMIO_EXC_WE    = acc_d_nx && PIPE_L_BUS.req_write && i_LMMIO_EXC_HIT_LIVE;

//EXTERNAL INVALIDATE ARM. Every S_IDLE writer of `state` is excluded here, so the
//dispatch below owns the edge: flush_req kills the swap arm, !wb_valid keeps the hook
//off a loaded buffer (the drain engine no longer writes state; kept conservative),
//!acc_*_nx kills the LIVE dispatch site, and z_ok kills the RESOLVE site - z_ok=1
//with an accept pending means that access HIT, and every resolve-site state write
//(WT store, WT store miss, fill dispatch/vic_ld) needs a miss or a WT store.
assign  o_INV_RDY = (state == S_IDLE) && !flush_req && !wb_valid && z_ok &&
                    !acc_d_nx && !acc_i_nx;
wire    inv_start = i_INV_REQ && o_INV_RDY;

//Single external master. Address/size/data are muxed by state. Both line fills
//read 4 longwords (req_size=2); an instruction fetch (fill or bypass) is a read,
//and pick_inst extracts the addressed 16-bit opcode when the response returns.
wire    st_fill = (state == S_IFILL_REQ) || (state == S_DFILL_REQ);

//Main-FSM request (the miss FSM's own REQ states) and its accept. While the drain
//engine owns the bus (drn_bus) the main request waits in its REQ state: main_fire
//never sees a drain beat's accept.
//mem_pending is redundant with the state (set with every *_WAIT entry, cleared at
//every exit; sim-asserted below), so neither handshake net reads it: one LUT each.
wire    main_req  = st_fill || (state == S_IBYP_REQ) || (state == S_STORE_REQ) ||
                    (state == S_DBYP_REQ);
wire    main_wait = (state == S_IFILL_WAIT) || (state == S_IBYP_WAIT) ||
                    (state == S_DFILL_WAIT) || (state == S_STORE_WAIT) ||
                    (state == S_DBYP_WAIT);
wire    main_fire = !drn_bus_c && main_req && I_BUS.req_ready;
//Main FSM holds/uses the bus (registered state decode): the drain launches only off it.
wire    main_bus  = st_fill || (state == S_IFILL_WAIT) || (state == S_DFILL_WAIT) ||
                    (state == S_STORE_REQ) || (state == S_STORE_WAIT) ||
                    (state == S_IBYP_REQ)  || (state == S_IBYP_WAIT)  ||
                    (state == S_DBYP_REQ)  || (state == S_DBYP_WAIT);
//Drain launch, registered inputs only: buffer full, bus free of main traffic, no open
//locked pair - unless the miss FSM itself waits on the buffer (S_WBUF_WAIT escape: an
//I-miss inside a TAS window must not deadlock against the lock gate).
wire    drn_launch = !drn_bus_c && wb_valid && !main_bus &&
                     (!lock_open_q || (state == S_WBUF_WAIT));

assign  I_BUS.req_valid = d_req || (!drn_bus_c && main_req);
assign  I_BUS.req_write = drn_bus_c || (state == S_STORE_REQ) || (state == S_DBYP_REQ && cur_write);
assign  I_BUS.req_size  = (!drn_bus && (state == S_DBYP_REQ || state == S_STORE_REQ)) ? cur_size : 2'd2;
assign  I_BUS.req_burst = drn_bus_c || st_fill;     //line-aligned 4-beat fill/drain
//Non-cacheable fetch issues the ALIGNED longword (the real chip fetches 32 bits per
//external access, p.283 16-bit tables): the odd halfword is picked by cur_addr[1] on
//the response. Sending the odd PC itself made a 16-bit walk start one halfword late.
assign  I_BUS.req_addr  = drn_bus                ? {wb_pa, wb_drain_word, 2'b00} :
                            st_fill                ? (fill_base + {28'd0, fill_word, 2'b00}) :
                            (state == S_IBYP_REQ)  ? {cur_addr[31:2], 2'b00} : cur_addr;
assign  I_BUS.req_wdata = drn_bus ? wb_data[wb_drain_word] : cur_wdata;
assign  I_BUS.req_wstrb = drn_bus ? 4'b1111 : st_fill ? 4'b0000 : cur_wstrb;
assign  I_BUS.req_lock  = !drn_bus_c && cur_lock;   //a drain beat is never part of a locked pair
//DMAC sideband: CPU accesses never carry DACK/single-address tags
assign  I_BUS.req_dack    = 1'b0;
assign  I_BUS.req_dack_ch = 1'b0;
assign  I_BUS.req_saddr   = 1'b0;
//No drn_bus select: the main FSM never sits in a WAIT state under a drain (asserted).
assign  I_BUS.rsp_ready = d_wait || main_wait;

//Miss-dispatch victim-capture qualifier: EVERY factor of the three S_IDLE fill sites
//(PREF allocate / D fill / I fill) EXCEPT the tag compare - accepts + region/kind
//classify latches only. The dispatch CE (vic_ld) then ANDs the miss (no way hit).
wire            vic_ctl_d = bram_cacheable_d &&
                            (bram_pref || (!bram_is_tagarr && !bram_is_dataarr &&
                                           !bram_is_lmmio &&
                                           !(bram_write && !bram_wb_mode)));
wire            vic_ctl_i = bram_cacheable_i && !i_I_SQUASH;
wire            vic_pre = (acc_d_q && vic_ctl_d) || (acc_i_q && vic_ctl_i);
wire            vic_ld  = vic_pre && !hit;

//WB-BUFFER ALIAS GUARD: the missed line's own dirty copy still sits undrained in the
//write-back buffer (fill-first ordering, pp.111-112). Filling from memory now would read
//stale data AND the later drain would strand the stale line in the array (lost update).
//Force a full drain first, then fill. PA line compare: region bits [31:29] ignored
//(P0/P1 alias to one PA); wb_pa[31:29] is 000 by construction. Fills only - non-cacheable
//bypass vs a buffered line stays software-coherency territory, like bypass vs the array.
wire    wb_alias = wb_valid && (bram_addr[28:4] == wb_pa[28:4]);

//Miss-dispatch next state, one shared select tree for all three fill sites (wait for
//the drain engine when a dirty victim or an aliased line needs a busy buffer; else
//straight to the fill, copying a dirty victim on the way). Same four inputs: same LUT.
state_t         vic_state_nx;
assign  vic_state_nx = ((victim_dirty || wb_alias) && wb_valid) ? S_WBUF_WAIT
                                                               : (bram_is_data ? S_DFILL_REQ : S_IFILL_REQ);

///////////////////////////////////////////////////////////
//////  Transaction-Port Registered Package (chip-level EREQ launch)
////

/*
    The chip's o_MEM_EREQ pre-accept notice must launch from registers (the
    consumer registers it on entry - launch depth is its whole budget). The
    package {vld, cls, wr, bst} tracks I_BUS's request BY RIDING THE SAME
    FSM ARM WRITES that move `state` into/out of the six REQ states below -
    no transition condition is re-derived, so the package cannot drift from
    the machine (and HS3_tb's EREQ<->REQ whole-run oracle re-proves the
    pairing on every enabled edge of every run).
    cls = {gen, sdr} unit-class kernel of the head address: P4 and areas
    1/7 encode as 00 (never unit-class), so the BSC needs no live address.
    DRAMTP config arrives quasi-static on i_MON_A2SDR/A3SDR (BCR1 is set
    at boot, before any unit traffic).
    MAINTENANCE: any future `state <=` write entering or leaving a REQ
    state MUST write mon_pk_* alongside - test 86 fails on the first
    divergent run.
*/

//{gen, sdr} class kernel from a bus-address head's top 6 bits (addr[31:26])
function automatic logic [1:0] mon_cls(input logic [5:0] hi,
                                       input logic a2sd, input logic a3sd);
    logic p4, sdr;
    p4      = (hi[5:3] == 3'b111);
    sdr     = !p4 && ((hi[2:0] == 3'd2 && a2sd) || (hi[2:0] == 3'd3 && a3sd));
    mon_cls = {(!p4 && hi[2:0] != 3'd1 && hi[2:0] != 3'd7 && !sdr), sdr};
endfunction

//preserve: sequentially equivalent to state-register decodes, so synthesis
//would delete the FFs and re-derive combinationally - the exact serial
//chain these registers exist to remove (proven on the AGU-control dups)
(* preserve *) logic         mon_pk_vld, mon_pk_wr, mon_pk_bst;
(* preserve *) logic [1:0]   mon_pk_cls; //{gen, sdr} of the pending/next unit

//per-source payloads (feed the package FF Ds only). Drain heads ride wb_pa
//(= addr[31:4], top 3 bits 000); fills ride fill_base except the vic_ld
//dispatch edge where fill_base itself loads from bram_addr this edge.
wire    [1:0]   mon_cls_drain = mon_cls(wb_pa[31:26],               i_MON_A2SDR, i_MON_A3SDR);
wire    [1:0]   mon_cls_fill  = mon_cls(fill_base[31:26],           i_MON_A2SDR, i_MON_A3SDR);
wire    [1:0]   mon_cls_bram  = mon_cls(bram_addr[31:26],           i_MON_A2SDR, i_MON_A3SDR);
wire    [1:0]   mon_cls_cur   = mon_cls(cur_addr[31:26],            i_MON_A2SDR, i_MON_A3SDR);
wire    [1:0]   mon_cls_live  = mon_cls(PIPE_L_BUS.req_addr[31:26], i_MON_A2SDR, i_MON_A3SDR);

//Export: the drain engine's own registered package wins while it owns the bus (one
//2:1 per bit off a flop select - merges into ibus_arb's mux LUT). A main head raised
//under a drain stays up in mon_pk_* and shows the cycle drn_bus drops.
assign  o_MON_VLD  = drn_bus_c ? drn_vld_q    : mon_pk_vld;
assign  o_MON_CGEN = drn_bus_c ? drn_cls_q[1] : mon_pk_cls[1];
assign  o_MON_CSDR = drn_bus_c ? drn_cls_q[0] : mon_pk_cls[0];
assign  o_MON_WR   = drn_bus_c || mon_pk_wr;
assign  o_MON_BST  = drn_bus_c || mon_pk_bst;

//cur_way next value, FLAT: (hit ? priority-encode(hit_w) : victim) folded to one
//5-input LUT per bit (the encode truth table absorbs the fallback select).
wire    [1:0]   cur_way_nx;
assign  cur_way_nx[1] = hit ? (!hit_w[0] && !hit_w[1])                : victim[1];
assign  cur_way_nx[0] = hit ? (!hit_w[0] && (hit_w[1] || !hit_w[2])) : victim[0];


//Wrap-order fill (p.110): beats leave from the MISSED word and wrap round the
//line, so the first beat is the requested word (forwarded to the CPU "in
//parallel with being loaded to the cache") and the last is its mod-4 neighbor.
wire            fill_first = (fill_word == cur_addr[3:2]);
wire            fill_last  = (fill_word == (cur_addr[3:2] - 2'd1));


///////////////////////////////////////////////////////////
//////  Controller Sequencer
////

always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        ccr_ce               <= 1'b0;
        ccr_wt               <= 1'b0;
        ccr_cb               <= 1'b0;
        ccr2                 <= 32'd0;
        flush_req            <= 1'b0;

        //Block RAM powers up to 0 (valid=0), so no reset clear is needed; per
        //p.104 a manual reset must NOT clear V/U anyway (vu_bank/scrub_idx are
        //reset-free for the same reason - see their declaration).
        state         <= S_IDLE;
        after_wb      <= AW_DFILL;
        cur_is_data   <= 1'b0;
        cur_addr      <= 32'd0;
        cur_write     <= 1'b0;
        cur_pref      <= 1'b0;
        cur_size      <= 2'd0;
        cur_wdata     <= 32'd0;
        cur_wstrb     <= 4'd0;
        cur_lock      <= 1'b0;
        cur_way       <= 2'd0;
        mm_assoc_wr   <= 1'b0;
        inv_ext       <= 1'b0;
        o_INV_DONE    <= 1'b0;
        o_INV_HIT     <= 1'b0;
        o_INV_DIRTY   <= 1'b0;
        fill_word     <= 2'd0;
        fill_base     <= 32'd0;
        victim_tag    <= 19'd0;
        wb_valid      <= 1'b0;
        wb_pa         <= 28'd0;
        wb_data[0]    <= 32'd0;
        wb_data[1]    <= 32'd0;
        wb_data[2]    <= 32'd0;
        wb_data[3]    <= 32'd0;
        wb_load_word  <= 2'd0;
        wb_drain_word <= 2'd0;
        wait_to_wbuf  <= 1'b0;
        cpy_ptr       <= 2'd0;
        cpy_cnt       <= 3'd4;
        cpy_q_vld     <= 1'b0;
        cpy_q_ptr     <= 2'd0;
        cpy_q_last    <= 1'b0;
        d_req         <= 1'b0;
        d_wait        <= 1'b0;
        drn_bus       <= 1'b0;
        drn_bus_c     <= 1'b0;
        drn_vld_q     <= 1'b0;
        drn_cls_q     <= 2'b00;
        lock_open_q   <= 1'b0;
        mem_pending   <= 1'b0;
        mon_pk_vld    <= 1'b0;      //package: reset drops any pended head (guide R10)
        mon_pk_cls    <= 2'b00;
        mon_pk_wr     <= 1'b0;
        mon_pk_bst    <= 1'b0;
        rsp_valid_i   <= 1'b0;
        rsp_inst      <= 16'd0;
        rsp_fault_i   <= 1'b0;
        rsp_sib       <= 16'd0;
        rsp_pair_q    <= 1'b0;
        rsp_valid_d   <= 1'b0;
        rsp_rdata     <= 32'd0;
        rsp_fault_d   <= 1'b0;
        ibyp_buf_valid <= 1'b0;
        ibyp_buf_addr  <= 30'd0;
        ibyp_buf_data  <= 32'd0;
        bram_is_data  <= 1'b0;
        bram_addr     <= 32'd0;
        bram_write    <= 1'b0;
        bram_size     <= 2'd0;
        bram_pref     <= 1'b0;
        bram_lock     <= 1'b0;
        bram_wdata_q  <= 32'd0;
        bram_wb_mode_p1 <= 1'b0;
        bram_region_c <= 1'b0;
        bram_is_tagarr <= 1'b0;
        bram_is_dataarr <= 1'b0;
        bram_is_ccr   <= 1'b0;
        bram_is_ccr2  <= 1'b0;
        resq_q        <= 1'b0;
        acc_d_q       <= 1'b0;
        acc_i_q       <= 1'b0;
    end
    else begin if(cen) begin
        ////////  External-invalidate result strobes: one cycle, overwritten below.
        o_INV_DONE  <= 1'b0;
        o_INV_HIT   <= 1'b0;
        o_INV_DIRTY <= 1'b0;

        ////////  Registered-response retirement (consume clears)
        //Gated on the arbitration so each response clears only when the pipeline is
        //actually accepting THAT response type (rsp_fetch=1 -> IF, =0 -> MA).
        if(cons_i && rsp_valid_i) rsp_valid_i <= 1'b0;
        if(cons_d && rsp_valid_d) rsp_valid_d <= 1'b0;

        ////////  Live-response holding: a live hit response the pipe could not consume
        //this cycle retires into the registered flags (loss-free; delivered later
        //through the same arbitration). A pending same-side registered response is
        //impossible here (it blocks the accept), so no overwrite can occur.
        if(hit_rsp_i && !cons_i) begin
            rsp_inst    <= res_i_inst;
            rsp_sib     <= res_i_sib;
            rsp_pair_q  <= !bram_addr[1];
            rsp_fault_i <= 1'b0;
            rsp_valid_i <= 1'b1;
        end
        if(hit_rsp_d && !cons_d) begin
            rsp_rdata   <= res_d_rdata;
            rsp_fault_d <= 1'b0;
            rsp_valid_d <= 1'b1;
        end

        ////////  Bypass-buffer coherence: any external WRITE accept (WT store, bypass
        //store, WB drain) may change the buffered word - blanket drop. Cannot coincide
        //with the S_IBYP_WAIT load below (mem_pending holds req_valid low there).
        if(I_BUS.req_valid && I_BUS.req_ready && I_BUS.req_write)
            ibyp_buf_valid <= 1'b0;

        ////////  Access pipeline
        unique case(state)
            //RUNNING. TWO dispatch sites share this arm, never both writing state:
            //  (1) the RESOLVE site (acc_*_q): the access accepted LAST edge resolves
            //      now - cacheable hit/miss decisions, write-back store commit, fills.
            //  (2) the LIVE site (acc_*_nx below): the access accepted THIS edge whose
            //      target is classify-only - bypass, mm array, CCR writes, PREF no-op -
            //      dispatches immediately (the dclk accept-edge timing). z_ok blocked
            //      this edge's accept whenever site (1) writes state, so they exclude
            //      each other. flush runs when neither dispatches.
            S_IDLE: begin
                if(flush_req) begin
                    //Shadow swap the moment the scrub is done (flush_swap flips
                    //vu_bank + restarts the scrub in the side block above).
                    //Accepts stay blocked while flush_req holds; only a
                    //back-to-back CCR.CF ever waits here for the scrub.
                    if(scrub_done) flush_req <= 1'b0;
                end
                else if(acc_d_q) begin
                    //D resolve site. Classify-only cases already dispatched at their
                    //accept edge and cannot appear here in S_IDLE (state left).
                    if(bram_pref) begin
                        //PREF: allocate if cacheable & miss (vic_ld below); a hit is
                        //acked live; the non-cacheable no-op ack fired at the accept edge.
                        if(bram_cacheable_d && !hit) begin
                            //dirty victim / alias: wait_to_wbuf and wb_load_word were
                            //captured speculatively (see the S_IDLE capture block)
                        end
                    end
                    else if(bram_is_lmmio) begin
                        //Local register: READ served live this edge (res_d); writes
                        //committed at the accept edge (CCR/CCR2) or via the exc pulse.
                    end
                    else if(bram_cacheable_d) begin
                        if(hit) begin
                            //Write-THROUGH store hit: 2-step (write bank, then memory).
                            //Write-back store hits and loads are 1-cycle (data_we + live rsp).
                            if(bram_write && !bram_wb_mode) begin
                                state    <= S_STORE_WR;
                            end
                            //else: load / write-back store hit -> served, stay S_IDLE
                            //(the drain engine runs beside it).
                        end
                        else if(bram_write && !bram_wb_mode) begin
                            state <= S_DBYP_REQ;            //write-through store miss: no allocate
                            mon_pk_vld <= 1'b1;             //package: WT-store head up
                            mon_pk_cls <= mon_cls_bram;
                            mon_pk_wr  <= 1'b1;
                            mon_pk_bst <= 1'b0;
                        end
                        else begin
                            //Read / write-allocate miss: fill (write back a dirty victim first).
                            //dirty victim / alias: wait_to_wbuf and wb_load_word were
                            //captured speculatively (see the S_IDLE capture block)
                        end
                    end
                end
                else if(acc_i_q) begin
                    //I resolve site (D not competing). bram_* == this fetch.
                    if(bram_cacheable_i) begin
                        if(hit) begin
                            //inst hit -> served live, stay S_IDLE
                        end
                        else if(i_I_SQUASH) begin
                            //Wrong-path instruction miss: the pipeline is discarding this fetch,
                            //so do NOT allocate; ack with a dummy response and free at once.
                            rsp_inst    <= 16'd0;
                            rsp_pair_q  <= 1'b0;    //dummy squash ack carries no pair
                            rsp_fault_i <= 1'b0;
                            rsp_valid_i <= 1'b1;
                        end
                        else begin
                            //dirty victim / alias: wait_to_wbuf and wb_load_word were
                            //captured speculatively (see the S_IDLE capture block)
                        end
                    end
                end

                //LIVE dispatch site: classify-only targets of the access accepted THIS
                //edge, exactly the dclk accept-edge dispatch tree with the resolve
                //branches removed. Runs after (never concurrent with) the resolve site's
                //state writes - z_ok guarantees exclusivity - and beats the drain arm
                //(which tests !acc_*_nx). Priority mirrors the dclk tree:
                //pref > tagarr > dataarr > lmmio > (cacheable: resolve site) > bypass.
                if(acc_d_nx) begin
                    if(live_pref) begin
                        if(!live_cacheable_d) begin
                            //Non-cacheable / locked PREF: no-op ack (p.111, 5.3.3).
                            rsp_rdata   <= 32'd0;
                            rsp_fault_d <= 1'b0;
                            rsp_valid_d <= 1'b1;
                        end
                    end
                    else if(live_is_tagarr)  state <= S_MMTAG;
                    else if(live_is_dataarr) state <= S_MMDATA;
                    else if(live_is_lmmio) begin
                        //CCR/CCR2 write commits here (fire-and-forget, stay S_IDLE);
                        //exc-group writes pulse o_LMMIO_EXC_WE this same edge.
                        if(PIPE_L_BUS.req_write && live_is_ccr) begin
                            ccr_ce <= PIPE_L_BUS.req_wdata[0];
                            ccr_wt <= PIPE_L_BUS.req_wdata[1];
                            ccr_cb <= PIPE_L_BUS.req_wdata[2];
                            if(PIPE_L_BUS.req_wdata[3]) flush_req <= 1'b1;    //CCR.CF
                        end
                        else if(PIPE_L_BUS.req_write && live_is_ccr2)
                            ccr2 <= PIPE_L_BUS.req_wdata & 32'h0000_0303;
                    end
                    else if(!live_cacheable_d) begin
                        state <= S_DBYP_REQ;               //non-cacheable data access
                        mon_pk_vld <= 1'b1;                //package: live-dispatch head up
                        mon_pk_cls <= mon_cls_live;
                        mon_pk_wr  <= PIPE_L_BUS.req_write;
                        mon_pk_bst <= 1'b0;
                    end
                end
                else if(acc_i_nx) begin
                    if(!live_cacheable_i) begin
                        if(ibyp_buf_hit) begin
                            //Sibling halfword of the last bypass read: serve from the
                            //buffer as a registered response, no FSM run, no bus run.
                            rsp_inst    <= pick_inst(ibyp_buf_data, PIPE_L_BUS.req_addr[1], BIG_ENDIAN);
                            rsp_sib     <= pick_inst(ibyp_buf_data, !PIPE_L_BUS.req_addr[1], BIG_ENDIAN);
                            rsp_pair_q  <= !PIPE_L_BUS.req_addr[1];
                            rsp_fault_i <= 1'b0;
                            rsp_valid_i <= 1'b1;
                        end
                        else begin
                            state <= S_IBYP_REQ;    //non-cacheable fetch
                            mon_pk_vld <= 1'b1;     //package: live-dispatch head up
                            mon_pk_cls <= mon_cls_live;
                            mon_pk_wr  <= 1'b0;
                            mon_pk_bst <= 1'b0;
                        end
                    end
                end

                //EXTERNAL-INVALIDATE dispatch, LOWEST priority (o_INV_RDY already
                //excluded every arm above that writes state, so this is exclusive).
                //cur_* is forged into an associative mm tag write: addr[3]=1 selects
                //the compare, wdata[28:10] is the tag to match, wdata[1:0]={U,V}=0.
                if(inv_start) begin
                    cur_addr    <= {3'b000, i_INV_ADDR[28:4], 1'b1, 3'b000};
                    cur_wdata   <= {3'b000, i_INV_ADDR[28:10], 10'd0};
                    cur_write   <= 1'b1;
                    inv_ext     <= 1'b1;
                    state       <= S_INV_RD;
                end
            end

            //Write-THROUGH store hit only. The bank was written at the dispatch edge
            //(data_we, S_IDLE), then memory via S_STORE_REQ.
            S_STORE_WR: begin
                mem_pending <= 1'b0;
                state       <= S_STORE_REQ;
                mon_pk_vld <= 1'b1;                 //package: WT-store memory half up
                mon_pk_cls <= mon_cls_cur;
                mon_pk_wr  <= 1'b1;
                mon_pk_bst <= 1'b0;
            end

            S_ALLOC_WR: begin
                state <= S_IDLE;                //write-allocate store: notify, no pipe ack
            end

            ////////  Write-back buffer: serial victim copy (mm tag-array purge only)
            S_WBUF_RD: state <= S_WBUF_CAP;

            S_WBUF_CAP: begin
                wb_data[wb_load_word] <= data_rdata[cur_way];
                if(wb_load_word == 2'd3) begin
                    wb_valid      <= 1'b1;
                    wb_pa         <= {3'b000, victim_tag[18:2], cur_addr[11:4]};
                    wb_drain_word <= 2'd0;
                    state         <= S_MMTAG_WR;    //serial copy serves only the mm purge now
                                                    //(fill victims copy during the fill)
                end
                else begin
                    wb_load_word <= wb_load_word + 2'd1;
                    state        <= S_WBUF_RD;
                end
            end

            ////////  Write-back buffer busy: the drain engine frees it, then fill (the
            //victim copy overlaps the fill) or, for the mm purge, the serial copy
            S_WBUF_WAIT: begin
                if(!wb_valid) begin
                    if(after_wb == AW_MMTAG) begin  //mm purge: serial copy (rare path)
                        wb_load_word <= 2'd0;
                        state        <= S_WBUF_RD;
                    end
                    else begin
                        state <= (after_wb == AW_IFILL) ? S_IFILL_REQ : S_DFILL_REQ;
                        mon_pk_vld <= 1'b1;             //package: fill head after the wait
                        mon_pk_cls <= mon_cls_fill;
                        mon_pk_wr  <= 1'b0;
                        mon_pk_bst <= 1'b1;
                    end
                end
            end

            S_IFILL_REQ: begin
                if(main_fire) begin
                    mem_pending <= 1'b1;
                    state       <= S_IFILL_WAIT;
                    mon_pk_vld  <= 1'b0;            //package: head accepted
                end
            end

            //Instruction fill: 4 longwords wrapping from the missed word. The FIRST
            //beat IS the addressed longword: its opcode (and pair sibling) go to the
            //pipe at that beat, in parallel with the array write (p.110) - the fill
            //then completes in the background while the pipe runs on.
            S_IFILL_WAIT: begin
                if(I_BUS.rsp_valid && I_BUS.rsp_ready) begin
                    mem_pending <= 1'b0;
                    if(I_BUS.rsp_fault) begin
                        //First beat: the fetch itself faults. A LATER beat's fault only
                        //kills the line validation (tag control block) - the pipe
                        //already consumed correct memory data at the first beat.
                        if(fill_first) begin
                            rsp_inst    <= 16'd0;
                            rsp_pair_q  <= 1'b0;    //a faulted response never pairs
                            rsp_fault_i <= 1'b1;
                            rsp_valid_i <= 1'b1;
                        end
                        state <= wait_to_wbuf ? S_CPY_FIN : S_IDLE;     //finish the victim copy
                    end
                    else begin
                        if(fill_first) begin
                            rsp_inst    <= pick_inst(I_BUS.rsp_rdata, cur_addr[1], BIG_ENDIAN);
                            rsp_sib     <= pick_inst(I_BUS.rsp_rdata, !cur_addr[1], BIG_ENDIAN);
                            rsp_pair_q  <= !cur_addr[1];
                            rsp_fault_i <= 1'b0;
                            rsp_valid_i <= 1'b1;
                        end
                        if(fill_last) state <= S_IDLE;
                        else begin
                            fill_word <= fill_word + 2'd1;
                            state     <= S_IFILL_REQ;
                            mon_pk_vld <= 1'b1;         //package: next fill beat's call
                            mon_pk_cls <= mon_cls_fill;
                            mon_pk_wr  <= 1'b0;
                            mon_pk_bst <= 1'b1;
                        end
                    end
                end
            end

            S_DFILL_REQ: begin
                if(main_fire) begin
                    mem_pending <= 1'b1;
                    state       <= S_DFILL_WAIT;
                    mon_pk_vld  <= 1'b0;            //package: head accepted
                end
            end

            //Data fill: 4 longwords wrapping from the missed word. A read miss (and
            //a PREF allocate) answers the pipe at the FIRST beat - the requested word
            //arrives first and transfers "in parallel with being loaded" (p.110);
            //remaining beats fill in the background. A write-allocate store is
            //notify-only (S_ALLOC_WR merges after the fill, no pipe ack needed).
            S_DFILL_WAIT: begin
                if(I_BUS.rsp_valid && I_BUS.rsp_ready) begin
                    mem_pending <= 1'b0;
                    if(I_BUS.rsp_fault) begin
                        //First beat: the load itself faults (a prefetch abandons
                        //silently). A LATER beat's fault only kills the line
                        //validation - the pipe already got correct memory data.
                        //The victim way is invalidated either way (tag block).
                        if(fill_first) begin
                            rsp_rdata   <= 32'd0;
                            rsp_fault_d <= cur_pref ? 1'b0 : 1'b1;
                            rsp_valid_d <= 1'b1;
                        end
                        state <= wait_to_wbuf ? S_CPY_FIN : S_IDLE;     //finish the victim copy
                    end
                    else begin
                        if(fill_first && !cur_write) begin
                            rsp_rdata   <= I_BUS.rsp_rdata;     //the missed word itself
                            rsp_fault_d <= 1'b0;
                            rsp_valid_d <= 1'b1;
                        end
                        if(fill_last)
                            state <= cur_write ? S_ALLOC_WR : S_IDLE;
                        else begin
                            fill_word <= fill_word + 2'd1;
                            state     <= S_DFILL_REQ;
                            mon_pk_vld <= 1'b1;         //package: next fill beat's call
                            mon_pk_cls <= mon_cls_fill;
                            mon_pk_wr  <= 1'b0;
                            mon_pk_bst <= 1'b1;
                        end
                    end
                end
            end

            S_STORE_REQ: begin
                if(main_fire) begin
                    mem_pending <= 1'b1;
                    state       <= S_STORE_WAIT;
                    mon_pk_vld  <= 1'b0;            //package: head accepted
                end
            end

            S_STORE_WAIT: begin
                if(I_BUS.rsp_valid && I_BUS.rsp_ready) begin
                    mem_pending <= 1'b0;
                    rsp_valid_d <= cur_lock;     //plain WT store notify-only; locked RMW write acks
                    state       <= S_IDLE;
                end
            end

            S_IBYP_REQ: begin
                if(main_fire) begin
                    mem_pending <= 1'b1;
                    state       <= S_IBYP_WAIT;
                    mon_pk_vld  <= 1'b0;            //package: head accepted
                end
            end

            //Non-cacheable fetch: one longword read, addressed halfword picked out;
            //the whole word is kept for the sibling halfword (reuse buffer).
            S_IBYP_WAIT: begin
                if(I_BUS.rsp_valid && I_BUS.rsp_ready) begin
                    mem_pending <= 1'b0;
                    rsp_inst    <= pick_inst(I_BUS.rsp_rdata, cur_addr[1], BIG_ENDIAN);
                    rsp_sib     <= pick_inst(I_BUS.rsp_rdata, !cur_addr[1], BIG_ENDIAN);
                    rsp_pair_q  <= !I_BUS.rsp_fault && !cur_addr[1];
                    rsp_fault_i <= I_BUS.rsp_fault;
                    rsp_valid_i <= 1'b1;
                    state       <= S_IDLE;
                    ibyp_buf_valid <= !I_BUS.rsp_fault;     //a faulted word is not kept
                    ibyp_buf_addr  <= cur_addr[31:2];
                    ibyp_buf_data  <= I_BUS.rsp_rdata;
                end
            end

            S_DBYP_REQ: begin
                if(main_fire) begin
                    mem_pending <= 1'b1;
                    state       <= S_DBYP_WAIT;
                    mon_pk_vld  <= 1'b0;            //package: head accepted
                end
            end

            S_DBYP_WAIT: begin
                if(I_BUS.rsp_valid && I_BUS.rsp_ready) begin
                    mem_pending <= 1'b0;
                    rsp_rdata   <= I_BUS.rsp_rdata;
                    rsp_fault_d <= I_BUS.rsp_fault;
                    rsp_valid_d <= !cur_write || cur_lock;//load + locked RMW write ack; plain store notify-only
                    state       <= S_IDLE;
                end
            end

            ////////  Memory-mapped tag array (0xF0xx_xxxx)
            S_MMTAG: begin
                if(!cur_write) begin
                    //Read: tag, LRU, U, V of the addressed way (no associative op).
                    rsp_rdata   <= {3'b000, tag_rdata[mm_way], lru_rdata,
                                    2'b00, vu_rdata[mm_way][0], vu_rdata[mm_way][1]};
                    rsp_fault_d <= 1'b0;
                    rsp_valid_d <= 1'b1;
                    state       <= S_IDLE;
                end
                else if(cur_addr[3] && !mm_match) begin
                    state <= S_IDLE;            //assoc write hit no way: no-op, notify (no ack)
                end
                else begin
                    //Write (assoc selected way, or non-assoc addressed way).
                    cur_way     <= mm_sel_way;
                    mm_assoc_wr <= cur_addr[3];
                    after_wb    <= AW_MMTAG;
                    //Write back first if displacing/invalidating a dirty line:
                    //non-assoc needs both U and V set; assoc needs U set on the hit way.
                    if((!cur_addr[3] && vu_rdata[mm_sel_way][1] && vu_rdata[mm_sel_way][0]) ||
                       ( cur_addr[3] && vu_rdata[mm_sel_way][0])) begin
                        victim_tag <= tag_rdata[mm_sel_way];
                        if(wb_valid) begin
                            wait_to_wbuf <= 1'b1;       //displaced entry is dirty: buffer it
                            state        <= S_WBUF_WAIT;
                        end
                        else begin
                            wb_load_word <= 2'd0;
                            state        <= S_WBUF_RD;
                        end
                    end
                    else
                        state <= S_MMTAG_WR;
                end
            end

            S_MMTAG_WR: begin
                //Tag (and LRU for non-assoc) written combinationally this cycle. MM tag write is a
                //notify, like any store - it raises no ack.
                //The external invalidate rides the same arm; its V-clear commits now.
                o_INV_DONE <= inv_ext;
                o_INV_HIT  <= inv_ext;
                inv_ext    <= 1'b0;
                state      <= S_IDLE;
            end

            ////////  Memory-mapped data array (0xF1xx_xxxx)
            S_MMDATA: begin
                rsp_rdata   <= data_rdata[cur_addr[13:12]];     //read result (ignored on write)
                rsp_fault_d <= 1'b0;
                rsp_valid_d <= !cur_write;                      //read acks; write commits, notify-only
                state       <= S_IDLE;
            end

            ////////  External clean-line invalidate
            //The dispatch edge captured the LIVE grant index (state was still S_IDLE),
            //so one dead cycle is needed: the RAM read address is cur_addr[11:4] from
            //here on, and its q lands in S_INV.
            S_INV_RD: state <= S_INV;

            S_INV: begin
                o_INV_DONE <= 1'b1;                 //every path answers in this cycle
                inv_ext    <= 1'b0;                 //re-armed only on the clean-hit path below,
                                                    //so a refusal cannot mark a later SOFTWARE
                                                    //mm tag write as this hook's completion
                if(!mm_match) begin
                    state <= S_IDLE;                //not resident: nothing to do
                end
                else if(vu_rdata[mm_match_way][0]) begin
                    o_INV_DIRTY <= 1'b1;            //U=1: refuse, the agent owns write-back
                    state       <= S_IDLE;
                end
                else begin
                    //Clean hit: hand the matched way to the mm tag-write arm. Associative,
                    //so the tag and the LRU word are kept and only {V,U} is cleared.
                    o_INV_DONE  <= 1'b0;            //re-armed at the S_MMTAG_WR commit
                    inv_ext     <= 1'b1;
                    cur_way     <= mm_match_way;
                    mm_assoc_wr <= 1'b1;
                    state       <= S_MMTAG_WR;
                end
            end

            //A fill faulted while its victim copy was in flight: the remaining victim
            //words are intact (a faulted beat writes nothing), finish copying them.
            S_CPY_FIN: begin
                if(cpy_cnt[2] && !cpy_q_vld) state <= S_IDLE;
            end

            default: state <= S_IDLE;
        endcase

        ////////  Drain engine (see header). Launch, beat call, beat accept, beat
        //response; a burst runs to completion once its head beat is accepted (the BSC
        //engine owns the line until beat 3). wb_valid set (S_WBUF_CAP) and cleared
        //here never coincide: a victim copy needs an empty buffer, so no drain runs.
        if(drn_bus_c) begin
            if(d_req) begin
                if(I_BUS.req_ready) begin
                    d_req     <= 1'b0;
                    d_wait    <= 1'b1;
                    drn_vld_q <= 1'b0;          //package: head accepted
                end
            end
            else if(d_wait && I_BUS.rsp_valid) begin
                d_wait <= 1'b0;
                //a faulted beat is ignored and the drain completes (cpu_core_tb
                //GOLDEN M drain-fault law): the faulted word is simply lost
                if(wb_drain_word == 2'd3) begin
                    wb_valid      <= 1'b0;
                    wb_drain_word <= 2'd0;
                    drn_bus       <= 1'b0;
                    drn_bus_c     <= 1'b0;
                end
                else begin
                    wb_drain_word <= wb_drain_word + 2'd1;
                    d_req         <= 1'b1;
                    drn_vld_q     <= 1'b1;      //package: next drain beat's call
                end
            end
        end
        else if(drn_launch) begin
            d_req         <= 1'b1;
            drn_bus       <= 1'b1;
            drn_bus_c     <= 1'b1;
            drn_vld_q     <= 1'b1;              //package: drain head up
            drn_cls_q     <= mon_cls_drain;     //wb_pa is frozen for the whole drain
            wb_drain_word <= 2'd0;
        end

        ////////  Overlapped victim copy: issue a read per cycle in the fill states,
        //capture the q one cycle later; the 4th capture fills the buffer. The pointer
        //pipeline loads unconditionally (dead values when cpy_go is low).
        if(cpy_go) begin
            cpy_ptr <= cpy_ptr + 2'd1;
            cpy_cnt <= cpy_cnt + 3'd1;
        end
        cpy_q_vld  <= cpy_go;
        cpy_q_ptr  <= cpy_ptr;
        cpy_q_last <= (cpy_cnt == 3'd3);
        if(cpy_q_vld) begin
            wb_data[cpy_q_ptr] <= data_rdata[cur_way];
            if(cpy_q_last) begin
                wb_valid      <= 1'b1;
                wb_pa         <= {3'b000, victim_tag[18:2], cur_addr[11:4]};
                wb_drain_word <= 2'd0;
            end
        end

        ////////  Locked-pair window (mirrors ibus_arb cpu_lock_hold / bsc fe_lock_hold):
        //opens at the locked read's accept, closes at the locked write's accept or a
        //faulted locked response.
        if(main_fire && cur_lock)
            lock_open_q <= !I_BUS.req_write;
        else if(!drn_bus_c && I_BUS.rsp_valid && I_BUS.rsp_ready && cur_lock && I_BUS.rsp_fault)
            lock_open_q <= 1'b0;

        ////////  SPECULATIVE dispatch capture. These five hold miss-flow context that is
        //read ONLY outside S_IDLE, and every FSM exit passes through the dispatch edge -
        //so they load EVERY S_IDLE edge unconditionally: dead loads while running,
        //the dispatched access's exact values on the exit edge, held (CE=0) during the
        //excursion. The MM flow's own victim_tag/after_wb writes happen in non-IDLE
        //states, so never overridden. Only the state transition keeps the REAL miss
        //qualifier (vic_ld).
        if(state == S_IDLE) begin
            victim_tag  <= victim_tag_w;                    //one-hot AND-OR, no index chain
            fill_base   <= {bram_addr[31:4], 4'b0000};
            fill_word   <= bram_addr[3:2];                  //fills WRAP from the missed word (p.110)
            mem_pending <= 1'b0;
            after_wb    <= bram_is_data ? AW_DFILL : AW_IFILL;  //D flag alone selects the site
            wait_to_wbuf <= victim_dirty;                   //copy the victim during the fill
            wb_load_word <= 2'd0;                           //mm serial copy starts at word 0
            cpy_ptr      <= bram_addr[3:2];                 //overlapped copy wraps from the missed word
            cpy_cnt      <= 3'd0;
        end
        if(vic_ld) begin
            state <= vic_state_nx;                  //shared drain/wbuf/fill select
            //package mirror of the SAME select (runs after the case, like state):
            //a buffer wait raises nothing yet (the drain engine carries its own
            //package), a fill raises the fill head (fill_base loads THIS edge, so
            //the class rides bram_addr directly)
            if((victim_dirty || wb_alias) && wb_valid) begin
                mon_pk_vld <= 1'b0;
            end
            else begin
                mon_pk_vld <= 1'b1;
                mon_pk_cls <= mon_cls_bram;
                mon_pk_wr  <= 1'b0;
                mon_pk_bst <= 1'b1;
            end
        end

        ////////  Accepted-access backup - SPECULATIVE capture (cost-free recovery).
        //The descriptor tracks the LIVE request every idle edge EXCEPT when the
        //previous access's resolve is dispatching (z_ok=0 holds the dispatched
        //access's values for the FSM). An accept edge always has CE=1 (the accept
        //itself required idle && z_ok), a resolve-dispatch edge always has CE=0
        //(its d/i_clean is 0 by definition), and junk captured on request-free
        //idle edges is never consumed (no dispatch without an accept). This keeps
        //the deep accept tail (req_valid/issue cone) off this 100+ FF cluster's
        //enable - only the resolve (z_ok) gates it. The D-only fields capture
        //fetch-cycle leftovers harmlessly (consumed only after a D dispatch).
        //!inv_start: the external invalidate forges cur_* above and must not be
        //overwritten by this later (same-block) speculative load.
        if((state == S_IDLE) && z_ok && !inv_start) begin
            cur_is_data <= grant_d;
            cur_addr    <= PIPE_L_BUS.req_addr;
            cur_write   <= grant_d && PIPE_L_BUS.req_write;
            cur_pref    <= live_pref;
            cur_lock    <= grant_d && PIPE_L_BUS.req_lock;
            cur_size    <= PIPE_L_BUS.req_size;
            cur_wdata   <= PIPE_L_BUS.req_wdata;
            cur_wstrb   <= live_wstrb;
        end
        //cur_way_nx is the one-LUT-per-bit form of hit ? hit_way : victim.
        if((acc_d_q || acc_i_q) && state == S_IDLE) begin
            cur_way     <= cur_way_nx;
        end

        ////////  Request-edge captures (the former CEN_n block, now the same edge).
        //The cache ALWAYS captures something: D when present, else the IF fetch_pc
        //(driven even when I req_valid is low) - the unconditional read-ahead that
        //keeps hits back-to-back. The RAMs capture the same live index this edge.
        bram_is_data <= grant_d;
        bram_addr    <= PIPE_L_BUS.req_addr;                //SINGLE source (the shared AGU)
        bram_write   <= grant_d && PIPE_L_BUS.req_write;
        bram_size    <= PIPE_L_BUS.req_size;
        bram_pref    <= grant_d && i_PIPE_D_PREF;
        bram_lock    <= grant_d && PIPE_L_BUS.req_lock;
        bram_wdata_q <= PIPE_L_BUS.req_wdata;               //store data held for the commit edge

        //Running-access classification latches - region decode off the LIVE address, in
        //parallel with the bram_addr capture.
        bram_wb_mode_p1 <= PIPE_L_BUS.req_addr[31:29] == 3'b100;
        bram_region_c   <= cacheable(PIPE_L_BUS.req_addr);
        bram_is_tagarr  <= PIPE_L_BUS.req_addr[31:24] == 8'hF0;
        bram_is_dataarr <= PIPE_L_BUS.req_addr[31:24] == 8'hF1;
        bram_is_ccr     <= PIPE_L_BUS.req_addr == ADDR_CCR;
        bram_is_ccr2    <= PIPE_L_BUS.req_addr == ADDR_CCR2_P4;

        //Pair freshness + accept captures for the coming resolve edge. A swap
        //edge poisons the pair like an FSM excursion: its RAM read used the
        //dying bank, so a live re-presented store/fetch must not resolve on it
        //(a hit there would resurrect a flushed line into the fresh bank).
        resq_q  <= (state == S_IDLE) && !flush_swap;
        acc_d_q <= acc_d_nx;
        acc_i_q <= acc_i_nx;
    end end
end
endmodule

`default_nettype none
