`default_nettype none
//============================================================================
// CV1k_sscopy.sv - save-state MEMORY COPY ENGINE (step 3 of
// docs/savestate_agent_requirements.md, section 4)
//
// One engine, one 1 KB buffer, three legs run STRICTLY SEQUENTIALLY:
// VRAM, work RAM, SBUF.
//
// THE SLOT (save-state step 5, docs/savestate_ui_and_persistence.md).  A
// CORE SLOT is TWO consecutive framework save-state chunks of CHUNK_W
// words (41 MB) each, because the framework's `SS<base>:<size>` entry maps
// four equal chunks and one core slot does not fit in one:
//
//   chunk offset   size      content
//   0x0000_0000    8 B       Main's header {change counter, payload words}
//   0x0001_0000    32 KB     SBUF image (FIRST chunk of the pair only)
//   0x0010_0000    40 MB     payload
//
//   core slot, chunk 1 payload : VRAM  [0 MB, 40 MB)
//   core slot, chunk 2 payload : VRAM  [40 MB, 64 MB) then work RAM 16 MB
//
// i_SLOT picks core slot 0 (chunks 1+2) or 1 (chunks 3+4).  The image
// format is a flat byte image of each memory - it does NOT depend on any
// internal RAM size.
//
// SD persistence (i_HDR_EN): after a SAVE has written every payload word
// the engine writes the two chunk HEADERS LAST, with a fresh change
// counter, and stock Main_MiSTer then copies both chunks out to
// <rom>_N.ss.  With i_HDR_EN low the headers are never touched, Main sees
// no change, and the slot stays a lag-free DDR3-only one.
//
// A LOAD first PROBES the slot: the 'PERA' magic of the peripheral image
// inside the stored SBUF image.  If it is absent the slot is empty and the
// job is refused (o_EMPTY) before a single word of live memory is touched.
//
// Two memory faces, two clock domains:
//
//   * SDRAM side (i_CLK, c102): the engine INJECTS transactions into the
//     EXISTING CPU transaction port of CV1k_sdram while the SH-3 is parked
//     (o_MEM_OWN selects the mux in front of u_pump's request inputs).  The
//     pump's qualified CL3/BL2 schedule is untouched - these are ordinary
//     CS3 read/write units of the same shape the CPU issues, 16 beats
//     (64 B) each, and the port is the only thing that moves.
//   * DDR3 side (i_CLK_DDR, c153): a SIXTH, LOWEST-PRIORITY client of
//     CV1k_ddr3_harness - 128-word read bursts and posted 64-bit writes,
//     exactly the OWN_ND client shape.
//
// The 1 KB buffer is the domain crossing: a true dual-port RAM, 128 x 64
// held as two 128 x 32 halves (bl = the even longword, bh = the odd one),
// port A on i_CLK (32-bit, SDRAM / SBUF side), port B on i_CLK_DDR
// (64-bit, DDR3 side).  Which side fills it and which side drains it is
// decided per leg; the two are never live at once - a 4-phase req/ack pair
// hands the buffer over per 1 KB chunk.
//
// SDRAM transaction shapes used (both are classes the CPU/blitter already
// mint, so the engine adds no new class to the pump):
//   read  unit: EREQ, then REQ with WR=0 LEN=16 BURST=0 at a 64 B-aligned
//               address; pop one 32-bit beat per cycle whenever the pump's
//               serve face (o_G_RDATA_OE) is up, 16 pops = the unit.
//   write unit: EREQ, then REQ with WR=1 LEN=16 WSTRB=F, then 16 pushes at
//               one per two cycles (= the engine's CAS pitch, so the 16-deep
//               write FIFO never fills); the unit is complete when the pump
//               reports its engine idle again (i_ENG_IDLE).
// A 64 B-aligned 16-beat unit can never cross an SDRAM row (the pump's CS3
// column is {A[23], A[9:2]}, so a row ends at A[9:2] == 0xFF, which is the
// unit's LAST beat and therefore not a split).
//============================================================================
module CV1k_sscopy #(
    parameter [28:0] SLOT_BASE_W = 29'h04C0_0000,   // byte 0x2600_0000 >> 3
    parameter [28:0] CHUNK_W     = 29'h0052_0000,   // 41 MB framework chunk
    parameter [28:0] VRAM_BASE_W = 29'h0608_0000,   // byte 0x3040_0000 >> 3
    parameter [28:0] WRAM_PA     = 29'h0C00_0000,   // CS3 work RAM byte base
    parameter [12:0] PER_BASE    = 13'h1560,        // SBUF word of 'PERA'
    parameter [31:0] PER_MAGIC   = 32'h5045_5241
)(
    //------------------------------------------------------------------
    // c102: command face + the injected CPU transaction port + SBUF
    //------------------------------------------------------------------
    input  wire        i_CLK,
    input  wire        i_RST_n,

    input  wire        i_GO,             // 1-cycle pulse: run one job
    input  wire        i_LOAD,           // 0 = save (mem -> slot), 1 = load
    input  wire        i_SLOT,           // core slot select (latched at i_GO)
    input  wire        i_HDR_EN,         // SAVE: write Main's chunk headers
    output reg         o_BUSY,
    output reg         o_DONE,           // 1-cycle pulse at the end of a job
    output reg         o_EMPTY,          // level: the last LOAD was refused

    // transaction-port injection (mux in front of u_pump)
    output reg         o_MEM_OWN,        // the mux select; high for the job
    output reg         o_MEM_EREQ,
    output reg  [28:0] o_MEM_EADDR,
    output reg         o_MEM_EWR,
    output reg         o_MEM_REQ,
    output reg         o_MEM_WR,
    output reg  [28:0] o_MEM_ADDR,
    output reg  [4:0]  o_MEM_LEN,
    output wire        o_MEM_DE,
    output reg  [31:0] o_MEM_WDATA,
    input  wire [31:0] i_MEM_RDATA,      // pump o_G_RDATA
    input  wire        i_MEM_RVLD,       // pump o_G_RDATA_OE
    input  wire        i_ENG_IDLE,       // pump engine idle + queue empty
    // the CPU's raw request rails: ownership may only be taken or given
    // back on a cycle where the pump holds NO CPU unit and none is being
    // announced, or a masked EREQ/REQ pair would be split in half
    input  wire        i_CPU_REQ,
    input  wire        i_CPU_EREQ,
    input  wire        i_CPU_WR,
    input  wire [4:0]  i_CPU_LEN,
    input  wire        i_CPU_DE,

    // agent SBUF face (third source of its write port, and its read port
    // while o_SB_RD is up)
    output reg  [12:0] o_SB_ADDR,
    output reg         o_SB_RD,
    input  wire [31:0] i_SB_RDATA,
    output reg         o_SB_WE,
    output reg  [31:0] o_SB_WDATA,

    //------------------------------------------------------------------
    // c153: DDR3 harness client (lowest priority)
    //------------------------------------------------------------------
    input  wire        i_CLK_DDR,
    input  wire        i_RST_DDR_n,
    output reg         o_ss_req,
    output reg  [28:0] o_ss_addr,
    output reg  [10:0] o_ss_len,
    input  wire        i_ss_rdy,
    input  wire        i_ss_dvld,
    input  wire [63:0] i_ss_data,
    output reg         o_ss_we,
    output reg  [63:0] o_ss_wdata,
    input  wire        i_ss_wack
);

//------------------------------------------------------------------
// CPU unit tracker.  The port may only change hands on a cycle where the
// CPU has NO unit in flight.  Taking it mid-unit would mask the rest of
// that unit's DE pops and leave the pump's serve slot open for ever;
// giving it back mid-unit lets the pump attribute the CPU's trailing pops
// to the engine's held mirror ("DE pop with no serve slot").
// Only READ units are counted: a CS0 write unit is never taken by the pump
// (cpu_take_w is CS3-only), so it can neither pop nor push there, and on a
// narrow port it pushes once regardless of LEN (Transaction Port Guide A8).
//------------------------------------------------------------------
reg  [4:0] cpu_left;
wire       cpu_quiet = (cpu_left == 5'd0) && !i_CPU_REQ && !i_CPU_EREQ;

//------------------------------------------------------------------
// slot geometry (word addresses, all relative to the LATCHED core-slot
// base sbase = SLOT_BASE_W + slot*2*CHUNK_W)
//------------------------------------------------------------------
localparam [28:0] OFF_SBUF_W = 29'h0000_2000;                 // + 0x10000 B
localparam [28:0] OFF_PAY_W  = 29'h0002_0000;                 // + 0x100000 B
localparam [28:0] VSPLIT_W   = 29'h0050_0000;                 // 40 MB
localparam [28:0] VRAM_ALL_W = 29'h0080_0000;                 // 64 MB
localparam [16:0] NC_VSPLIT  = 17'd40960;                     // 40 MB / 1 KB
// Main's header word: payload size in 32-bit words from the chunk base
localparam [31:0] HDR_SIZE   = {2'd0, CHUNK_W, 1'b0} - 32'd2;  // CHUNK_W*2 - 2

reg         slot_q;                 // core slot, latched for the whole job
reg         hdr_en;                 // write the chunk headers at the end
reg  [31:0] hcnt;                   // change counter (any change = Main saves)

wire [28:0] sbase    = slot_q ? (SLOT_BASE_W + CHUNK_W + CHUNK_W) : SLOT_BASE_W;
wire [28:0] hdr1_w   = sbase;
wire [28:0] hdr2_w   = sbase + CHUNK_W;
wire [28:0] slot_sb  = sbase + OFF_SBUF_W;
wire [28:0] slot_vlo = sbase + OFF_PAY_W;
// chunk 2's payload, biased so the SAME chunk*128 offset addresses it
wire [28:0] slot_vhi = sbase + CHUNK_W + OFF_PAY_W - VSPLIT_W;
wire [28:0] slot_wr  = sbase + CHUNK_W + OFF_PAY_W + (VRAM_ALL_W - VSPLIT_W);
// the probe word: the 64-bit word holding SBUF longwords {PER_BASE+1, PER_BASE}
wire [28:0] probe_w  = slot_sb + {17'd0, PER_BASE[12:1]};

// chunk = 1024 B = 128 DDR3 words = 256 SDRAM/SBUF longwords
localparam [16:0] NC_VRAM = 17'd65536;
localparam [16:0] NC_WRAM = 17'd16384;
localparam [16:0] NC_SBUF = 17'd32;
localparam [7:0]  BURST   = 8'd128;

// The leg lengths are constants.  In SIMULATION ONLY they can be shortened
// with +sscopy_nvram=<chunks> / +sscopy_nwram=<chunks> so a mechanism test
// does not have to move 80 MB; every gate runs with the full lengths.
reg [16:0] nc_v = NC_VRAM;
reg [16:0] nc_w = NC_WRAM;
`ifndef SYNTHESIS
initial begin
    int unsigned t;
    if ($value$plusargs("sscopy_nvram=%d", t)) nc_v = 17'(t);
    if ($value$plusargs("sscopy_nwram=%d", t)) nc_w = 17'(t);
end
`endif

//------------------------------------------------------------------
// the 1 KB chunk buffer: 128 x 64 as two 128 x 32 halves, true dual
// port (A = i_CLK / 32-bit, B = i_CLK_DDR / 64-bit).  Reset-free, one
// write statement per port per array - the M10K inference shape.
//------------------------------------------------------------------
// true dual port: one write+read port per clock domain.  The two ports
// are never live together (the 4-phase chunk handover below is the
// interlock), so the simultaneous-write corner does not arise.
/* verilator lint_off MULTIDRIVEN */
(* ramstyle = "M10K" *) reg [31:0] bl [0:127];
(* ramstyle = "M10K" *) reg [31:0] bh [0:127];

reg  [6:0]  a_addr;
reg         a_we_l, a_we_h;
reg  [31:0] a_wd;
reg  [31:0] a_ql, a_qh;
// Quartus 17 dual-clock true-dual-port template (handbook "True Dual-Port
// RAM with Dual Clocks"): each port either writes (q takes the written
// data) or reads.  The engine never reads and writes a port in the same
// cycle, so this is behaviourally identical to a free read.
always @(posedge i_CLK) begin
    if (a_we_l) begin bl[a_addr] <= a_wd; a_ql <= a_wd; end
    else              a_ql <= bl[a_addr];
    if (a_we_h) begin bh[a_addr] <= a_wd; a_qh <= a_wd; end
    else              a_qh <= bh[a_addr];
end

reg  [6:0]  b_addr;
wire        b_we;
wire [63:0] b_wd;
reg  [63:0] b_q;
always @(posedge i_CLK_DDR) begin
    if (b_we) begin
        bl[b_addr] <= b_wd[31:0];
        bh[b_addr] <= b_wd[63:32];
        b_q        <= b_wd;
    end
    else b_q <= {bh[b_addr], bl[b_addr]};
end
/* verilator lint_on MULTIDRIVEN */

//------------------------------------------------------------------
// chunk handover: 4-phase req/ack.  b_cmd_* are held stable for the
// whole of b_req, so they cross without synchronisers.
//------------------------------------------------------------------
reg         b_req;                  // c102 -> c153 (level)
reg         b_cmd_wr;               // 1 = buffer -> DDR3
reg         b_cmd_one;              // 1 = ONE word (header write / probe read)
reg  [28:0] b_cmd_addr;             // DDR3 word address of the chunk
reg  [63:0] b_cmd_wdata;            // the single word to write
reg  [63:0] b_rdw;                  // the single word read back (probe)
reg         b_ack;                  // c153 -> c102 (level)
reg  [1:0]  breq_s, back_s;
wire        b_req_d = breq_s[1];    // in c153
wire        b_ack_d = back_s[1];    // in c102

//------------------------------------------------------------------
// c153 leg: one 128-word burst read or 128 posted writes per handover
//------------------------------------------------------------------
localparam [2:0] B_IDLE = 3'd0, B_RD = 3'd1, B_RDW = 3'd2,
                 B_WP   = 3'd3, B_WA = 3'd4, B_WD  = 3'd5, B_END = 3'd6;
reg  [2:0]  bst;
reg  [7:0]  b_cnt;

assign b_we = (bst == B_RDW) && i_ss_dvld && !b_cmd_one;
assign b_wd = i_ss_data;
wire [7:0] b_n = b_cmd_one ? 8'd1 : BURST;

always @(posedge i_CLK_DDR or negedge i_RST_DDR_n) begin
    if (!i_RST_DDR_n) begin
        breq_s     <= 2'b00;
        bst        <= B_IDLE;
        b_ack      <= 1'b0;
        b_cnt      <= 8'd0;
        b_addr     <= 7'd0;
        o_ss_req   <= 1'b0;
        o_ss_addr  <= 29'd0;
        o_ss_len   <= 11'd0;
        o_ss_we    <= 1'b0;
        o_ss_wdata <= 64'd0;
        b_rdw      <= 64'd0;
    end
    else begin
        breq_s <= {breq_s[0], b_req};

        case (bst)
        B_IDLE: begin
            b_ack  <= 1'b0;
            b_cnt  <= 8'd0;
            b_addr <= 7'd0;
            if (b_req_d) begin
                if (b_cmd_wr) bst <= B_WP;
                else begin
                    o_ss_req  <= 1'b1;
                    o_ss_addr <= b_cmd_addr;
                    o_ss_len  <= {3'd0, b_n};
                    bst       <= B_RD;
                end
            end
        end

        // read burst: the harness takes the command on rdy, then returns
        // BURST words in order (tag-routed, so o_ss_dvld is ours alone)
        B_RD: begin
            if (o_ss_req && i_ss_rdy) begin
                o_ss_req <= 1'b0;
                bst      <= B_RDW;
            end
        end
        B_RDW: begin
            if (i_ss_dvld) begin
                if (b_cmd_one) b_rdw <= i_ss_data;
                b_addr <= b_addr + 7'd1;
                b_cnt  <= b_cnt + 8'd1;
                if (b_cnt == b_n - 8'd1) bst <= B_END;
            end
        end

        // posted writes: the buffer read is one cycle ahead of the word
        // it serves (B_WP primes it, B_WD re-primes for the next word)
        B_WP: bst <= B_WA;
        B_WA: begin
            o_ss_wdata <= b_cmd_one ? b_cmd_wdata : b_q;    // word b_addr
            o_ss_addr  <= b_cmd_addr + {21'd0, b_cnt};
            o_ss_we    <= 1'b1;
            b_addr     <= b_addr + 7'd1;                    // prime the next
            bst        <= B_WD;
        end
        B_WD: begin
            if (i_ss_wack) begin
                o_ss_we <= 1'b0;
                b_cnt   <= b_cnt + 8'd1;
                bst     <= (b_cnt == b_n - 8'd1) ? B_END : B_WA;
            end
        end

        B_END: begin
            b_ack <= 1'b1;
            if (!b_req_d) begin
                b_ack <= 1'b0;
                bst   <= B_IDLE;
            end
        end

        default: bst <= B_IDLE;
        endcase
    end
end

//------------------------------------------------------------------
// c102 sequencer
//------------------------------------------------------------------
localparam [3:0] C_IDLE  = 4'd0,
                 C_TAKE  = 4'd10,  // wait for a clean instant to take the port
                 C_LEG   = 4'd1,   // start a leg
                 C_SRC   = 4'd2,   // start the source phase of a chunk
                 C_DST   = 4'd3,   // start the destination phase
                 C_BGO   = 4'd4,   // run the DDR3 phase (4-phase handover)
                 C_BFIN  = 4'd5,
                 C_ARD   = 4'd6,   // A-side read  (SDRAM or SBUF -> buffer)
                 C_AWR   = 4'd7,   // A-side write (buffer -> SDRAM or SBUF)
                 C_NEXT  = 4'd8,
                 C_END   = 4'd9,
                 C_PROBE = 4'd11,  // LOAD: read the slot's 'PERA' magic
                 C_PCHK  = 4'd12,
                 C_HDR   = 4'd13,  // SAVE: the two chunk headers, written LAST
                 C_HDR2  = 4'd14,
                 C_HDRE  = 4'd15;

reg  [3:0]  cst;
reg  [3:0]  b_ret;                  // state to enter when a handover ends
reg  [1:0]  leg;
reg  [16:0] chunk;
reg  [16:0] nchunk;
reg         load;

// A-side sub-sequencer
reg  [7:0]  aj;                     // longword index inside the chunk (0..255)
reg  [4:0]  a_beat;                 // beats left in the current SDRAM unit
reg         a_sd;                   // this A phase talks to the SDRAM (else SBUF)
reg  [2:0]  aph;                    // micro phase
reg         rd_act;                 // an injected read unit is in service
reg         wr_act;
reg         wr_push;                // registered write push (DE)

// injected DE: reads pop exactly on the pump's serve face, writes push on
// our own registered strobe
assign o_MEM_DE = rd_act ? i_MEM_RVLD : wr_push;
wire        rd_pop = rd_act && i_MEM_RVLD;

// leg geometry.  The VRAM leg spans the pair: chunks below NC_VSPLIT go to
// the first chunk's payload, the rest to the second one's - and because the
// two payload windows are exactly VSPLIT_W apart minus the 1 MB header gap,
// the SAME chunk*128 offset addresses both off their own base.
wire [28:0] doff     = {5'd0, chunk, 7'd0};                  // chunk * 128 words
wire [28:0] slot_v   = (chunk < NC_VSPLIT) ? slot_vlo : slot_vhi;
wire [28:0] slot_w   = (leg == 2'd0) ? slot_v  + doff
                     : (leg == 2'd1) ? slot_wr + doff
                     :                 slot_sb + doff;
wire [28:0] vram_w   = VRAM_BASE_W + doff;
// CS3 byte address of the chunk (16 MB window, 1 KB chunks)
wire [28:0] wram_a   = WRAM_PA + {5'd0, chunk[13:0], 10'd0};
// SBUF word index of the chunk (32 KB = 8192 words, 256 per chunk)
wire [12:0] sbuf_a   = {chunk[4:0], 8'd0};

// which side owns a phase: leg 0 is DDR3 on both ends; legs 1/2 have the
// memory on the A side, so a SAVE reads on A and writes on B and a LOAD
// the other way round.  The C_SRC / C_DST arms below encode exactly that.

//------------------------------------------------------------------
`ifndef SYNTHESIS
longint unsigned c_t0, c_tleg;
`endif

always @(posedge i_CLK or negedge i_RST_n) begin
    if (!i_RST_n) begin
        cst       <= C_IDLE;
        o_BUSY    <= 1'b0;
        o_DONE    <= 1'b0;
        o_MEM_OWN <= 1'b0;
        o_MEM_EREQ<= 1'b0;
        o_MEM_EADDR<= 29'd0;
        o_MEM_EWR <= 1'b0;
        o_MEM_REQ <= 1'b0;
        o_MEM_WR  <= 1'b0;
        o_MEM_ADDR<= 29'd0;
        o_MEM_LEN <= 5'd0;
        o_MEM_WDATA<= 32'd0;
        o_SB_ADDR <= 13'd0;
        o_SB_RD   <= 1'b0;
        o_SB_WE   <= 1'b0;
        o_SB_WDATA<= 32'd0;
        b_req     <= 1'b0;
        b_cmd_wr  <= 1'b0;
        b_cmd_one <= 1'b0;
        b_cmd_addr<= 29'd0;
        b_cmd_wdata<= 64'd0;
        b_ret     <= C_IDLE;
        slot_q    <= 1'b0;
        hdr_en    <= 1'b0;
        hcnt      <= 32'd0;
        o_EMPTY   <= 1'b0;
        back_s    <= 2'b00;
        leg       <= 2'd0;
        chunk     <= 17'd0;
        nchunk    <= 17'd0;
        load      <= 1'b0;
        aj        <= 8'd0;
        a_beat    <= 5'd0;
        a_sd      <= 1'b0;
        aph       <= 3'd0;
        rd_act    <= 1'b0;
        wr_act    <= 1'b0;
        wr_push   <= 1'b0;
        a_addr    <= 7'd0;
        a_we_l    <= 1'b0;
        a_we_h    <= 1'b0;
        a_wd      <= 32'd0;
        cpu_left  <= 5'd0;
    end
    else begin
        if (i_CPU_REQ)
            cpu_left <= i_CPU_WR ? 5'd0
                      : ((i_CPU_LEN == 5'd0) ? 5'd1 : i_CPU_LEN);
        else if (i_CPU_DE && (cpu_left != 5'd0))
            cpu_left <= cpu_left - 5'd1;

        back_s     <= {back_s[0], b_ack};
        o_DONE     <= 1'b0;
        o_MEM_EREQ <= 1'b0;
        o_MEM_REQ  <= 1'b0;
        o_SB_WE    <= 1'b0;
        a_we_l     <= 1'b0;
        a_we_h     <= 1'b0;
        wr_push    <= 1'b0;

        // a read pop always lands in the buffer at the current longword
        if (rd_pop) begin
            a_addr <= aj[7:1];
            a_wd   <= i_MEM_RDATA;
            a_we_l <= !aj[0];
            a_we_h <=  aj[0];
            aj     <= aj + 8'd1;
            a_beat <= a_beat - 5'd1;
            if (a_beat == 5'd1) rd_act <= 1'b0;
        end

        case (cst)
        C_IDLE: begin
            o_MEM_OWN <= 1'b0;
            o_SB_RD   <= 1'b0;
            if (i_GO) begin
                load    <= i_LOAD;
                slot_q  <= i_SLOT;
                hdr_en  <= i_HDR_EN;
                leg     <= 2'd0;
                o_BUSY  <= 1'b1;
                o_EMPTY <= 1'b0;
                if (!i_LOAD) hcnt <= hcnt + 32'd1;
                cst     <= i_LOAD ? C_PROBE : C_TAKE;
`ifndef SYNTHESIS
                c_t0   = $time;
                c_tleg = $time;
                $display("[sscopy] %s job start slot=%0d hdr_en=%0b t=%0t",
                         i_LOAD ? "LOAD" : "SAVE", i_SLOT, i_HDR_EN, $time);
`endif
            end
        end

        // Take the port only when the pump holds no CPU unit: a unit taken
        // mid-flight would have its remaining DE pops masked away, and its
        // serve slot (sv_active) would then block every dispatch for ever.
        C_TAKE: if (i_ENG_IDLE && cpu_quiet) begin
            o_MEM_OWN <= 1'b1;
            cst       <= C_LEG;
        end

        // A LOAD reads ONE word of the stored SBUF image first: the
        // peripheral image's 'PERA' magic.  Main zeroes an unused chunk at
        // ROM load, so an empty slot cannot carry it.  Nothing has been
        // taken or written at this point, so the refusal is free.
        C_PROBE: begin
            b_cmd_one  <= 1'b1;
            b_cmd_wr   <= 1'b0;
            b_cmd_addr <= probe_w;
            b_ret      <= C_PCHK;
            cst        <= C_BGO;
        end
        C_PCHK: begin
            b_cmd_one <= 1'b0;
            if (b_rdw[31:0] == PER_MAGIC) cst <= C_TAKE;
            else begin
                o_BUSY  <= 1'b0;
                o_EMPTY <= 1'b1;
                o_DONE  <= 1'b1;
                cst     <= C_IDLE;
`ifndef SYNTHESIS
                $display("[sscopy] LOAD refused: slot %0d empty (magic %08x) t=%0t",
                         slot_q, b_rdw[31:0], $time);
`endif
            end
        end

        // The two chunk headers, written AFTER every payload word so Main
        // can never copy a half-written chunk out to the SD card.
        C_HDR: begin
            b_cmd_one   <= 1'b1;
            b_cmd_wr    <= 1'b1;
            b_cmd_addr  <= hdr1_w;
            b_cmd_wdata <= {HDR_SIZE, hcnt};
            b_ret       <= C_HDR2;
            cst         <= C_BGO;
        end
        C_HDR2: begin
            b_cmd_addr <= hdr2_w;
            b_ret      <= C_HDRE;
            cst        <= C_BGO;
        end
        C_HDRE: begin
            b_cmd_one <= 1'b0;
            b_cmd_wr  <= 1'b0;
            cst       <= C_END;
`ifndef SYNTHESIS
            $display("[sscopy] headers written: counter=%0d size=%0d t=%0t",
                     hcnt, HDR_SIZE, $time);
`endif
        end

        C_LEG: begin
            chunk  <= 17'd0;
            nchunk <= (leg == 2'd0) ? nc_v : (leg == 2'd1) ? nc_w : NC_SBUF;
            cst    <= C_SRC;
        end

        // ---- source phase of the chunk ----
        C_SRC: begin
            aj        <= 8'd0;
            aph       <= 3'd0;
            if (leg == 2'd0 || load) begin
                // DDR3 -> buffer
                b_cmd_wr   <= 1'b0;
                b_cmd_addr <= (leg == 2'd0) ? (load ? slot_w : vram_w) : slot_w;
                b_ret      <= C_DST;
                cst        <= C_BGO;
            end else begin
                // A side -> buffer (SDRAM read units, or SBUF words)
                a_sd    <= (leg == 2'd1);
                a_beat  <= 5'd0;
                o_SB_RD <= (leg == 2'd2);
                cst     <= C_ARD;
            end
        end

        // ---- destination phase of the chunk ----
        C_DST: begin
            aj        <= 8'd0;
            aph       <= 3'd0;
            if (leg == 2'd0 || !load) begin
                // buffer -> DDR3
                b_cmd_wr   <= 1'b1;
                b_cmd_addr <= (leg == 2'd0) ? (load ? vram_w : slot_w) : slot_w;
                b_ret      <= C_NEXT;
                cst        <= C_BGO;
            end else begin
                a_sd   <= (leg == 2'd1);
                a_beat <= 5'd0;
                cst    <= C_AWR;
            end
        end

        // ---- DDR3 phase: 4-phase handover ----
        C_BGO: begin
            b_req <= 1'b1;
            if (b_ack_d) begin
                b_req <= 1'b0;
                cst   <= C_BFIN;
            end
        end
        C_BFIN: if (!b_ack_d) cst <= b_ret;

        // ---- A side: memory -> buffer ----
        C_ARD: begin
            if (a_sd) begin
                // 16 SDRAM read units of 16 beats each
                case (aph)
                3'd0: begin                          // EREQ (engine free)
                    if (i_ENG_IDLE) begin
                        o_MEM_EREQ  <= 1'b1;
                        o_MEM_EWR   <= 1'b0;
                        o_MEM_EADDR <= wram_a + {19'd0, aj, 2'b00};
                        aph         <= 3'd1;
                    end
                end
                3'd1: begin                          // REQ
                    o_MEM_REQ  <= 1'b1;
                    o_MEM_WR   <= 1'b0;
                    o_MEM_ADDR <= o_MEM_EADDR;
                    o_MEM_LEN  <= 5'd16;
                    rd_act     <= 1'b1;
                    a_beat     <= 5'd16;
                    aph        <= 3'd2;
                end
                default: begin                       // drain the unit
                    if (!rd_act && (a_beat == 5'd0)) begin
                        if (aj == 8'd0) cst <= C_DST;    // wrapped = 256 done
                        else            aph <= 3'd0;
                    end
                end
                endcase
            end
            else begin
                // SBUF -> buffer.  Four phases: the agent latches our
                // address into its sbuf_ra at the end of phase 1, its RAM
                // output at the end of phase 2, so the word is ours in 3.
                case (aph)
                3'd0: begin
                    o_SB_ADDR <= sbuf_a + {5'd0, aj};
                    aph       <= 3'd1;
                end
                3'd1: aph <= 3'd2;
                3'd2: aph <= 3'd3;
                default: begin
                    a_addr <= aj[7:1];
                    a_wd   <= i_SB_RDATA;
                    a_we_l <= !aj[0];
                    a_we_h <=  aj[0];
                    aj     <= aj + 8'd1;
                    aph    <= 3'd0;
                    if (aj == 8'd255) begin
                        o_SB_RD <= 1'b0;
                        cst     <= C_DST;
                    end
                end
                endcase
            end
        end

        // ---- A side: buffer -> memory ----
        C_AWR: begin
            if (a_sd) begin
                case (aph)
                3'd0: begin                          // EREQ (engine free)
                    if (i_ENG_IDLE) begin
                        o_MEM_EREQ  <= 1'b1;
                        o_MEM_EWR   <= 1'b1;
                        o_MEM_EADDR <= wram_a + {19'd0, aj, 2'b00};
                        a_addr      <= aj[7:1];      // aim the first word
                        aph         <= 3'd1;
                    end
                end
                3'd1: begin                          // REQ
                    o_MEM_REQ  <= 1'b1;
                    o_MEM_WR   <= 1'b1;
                    o_MEM_ADDR <= o_MEM_EADDR;
                    o_MEM_LEN  <= 5'd16;
                    wr_act     <= 1'b1;
                    a_beat     <= 5'd16;
                    aph        <= 3'd2;
                end
                3'd2: begin                          // push (1 per 2 cycles)
                    o_MEM_WDATA <= aj[0] ? a_qh : a_ql;
                    wr_push     <= 1'b1;
                    aj          <= aj + 8'd1;
                    a_addr      <= aj[7:1] + {6'd0, aj[0]};   // next word
                    a_beat      <= a_beat - 5'd1;
                    aph         <= (a_beat == 5'd1) ? 3'd4 : 3'd3;
                end
                3'd3: aph <= 3'd2;                   // the RAM read cycle
                default: begin                       // unit close
                    wr_act <= 1'b0;
                    if (i_ENG_IDLE) begin
                        if (aj == 8'd0) cst <= C_NEXT;
                        else            aph <= 3'd0;
                    end
                end
                endcase
            end
            else begin
                // buffer -> SBUF.  Three phases: the buffer read is
                // registered, so its word is ours one cycle after the
                // address edge.
                case (aph)
                3'd0: begin
                    a_addr <= aj[7:1];
                    aph    <= 3'd1;
                end
                3'd1: aph <= 3'd2;
                default: begin
                    o_SB_ADDR  <= sbuf_a + {5'd0, aj};
                    o_SB_WDATA <= aj[0] ? a_qh : a_ql;
                    o_SB_WE    <= 1'b1;
                    aj         <= aj + 8'd1;
                    aph        <= 3'd0;
                    if (aj == 8'd255) cst <= C_NEXT;
                end
                endcase
            end
        end

        C_NEXT: begin
            if (chunk == nchunk - 17'd1) begin
`ifndef SYNTHESIS
                $display("[sscopy] leg %0d done in %0d ns (%0d us) t=%0t",
                         leg, $time - c_tleg, ($time - c_tleg) / 1000, $time);
                c_tleg = $time;
`endif
                if (leg == 2'd2) cst <= (!load && hdr_en) ? C_HDR : C_END;
                else begin
                    leg <= leg + 2'd1;
                    cst <= C_LEG;
                end
            end
            else begin
                chunk <= chunk + 17'd1;
                cst   <= C_SRC;
            end
        end

        // give the port back on the same kind of clean instant: an EREQ
        // that reached the pump must be able to deliver its REQ
        C_END: if (cpu_quiet) begin
            o_BUSY    <= 1'b0;
            o_MEM_OWN <= 1'b0;
            o_DONE    <= 1'b1;
            cst       <= C_IDLE;
`ifndef SYNTHESIS
            $display("[sscopy] job done in %0d ns (%0d us) t=%0t",
                     $time - c_t0, ($time - c_t0) / 1000, $time);
`endif
        end

        default: cst <= C_IDLE;
        endcase
    end
end

`ifndef SYNTHESIS
// +sscopy_prog: a progress line every 5 ms of a running job
reg cp_prog;
initial cp_prog = $test$plusargs("sscopy_prog") != 0;
longint unsigned cp_tick;
always @(posedge i_CLK) if (i_RST_n && cp_prog && o_BUSY) begin
    cp_tick <= cp_tick + 1;
    if (cp_tick % 512000 == 0)
        $display("[sscopy] prog cst=%0d leg=%0d chunk=%0d aph=%0d aj=%0d bst=%0d t=%0t",
                 cst, leg, chunk, aph, aj, bst, $time);
end

// the injected port must never pop a serve it did not ask for, and never
// leave a unit half-drained
always @(posedge i_CLK) if (i_RST_n) begin
    if (i_MEM_RVLD && o_MEM_OWN && !rd_act && (cst != C_IDLE))
        $display("[sscopy] WARNING serve face up with no read unit t=%0t", $time);
    if (o_MEM_REQ && !o_MEM_OWN)
        $fatal(2, "[sscopy] REQ injected without ownership t=%0t", $time);
end
`endif

endmodule
`default_nettype wire
