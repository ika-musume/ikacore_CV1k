`default_nettype none
//============================================================================
// CV1k_nvram.sv - MiSTer .nvm save (ioctl UPLOAD) engine
//
// Serves the save file Main_MiSTer reads back at the nvram index:
//   [0, 512)  the RTC-9701 EEPROM, 256 x 16-bit LE words (host read face)
//   [512, ..) NAND block 1, raw DDR3 words from NAND_BASE_W + 16896
// (2026-09-06 user decision: block 1 only - every measured late title
// erases and programs block 1 and never block 0.)
// The restore direction is the ioctl download lane in CV1k_ioctl; nothing
// here is game-visible.
//
// hps_io upload protocol (srcs/sys/hps_io.sv fio_block): each SPI data
// strobe samples ioctl_din for the CURRENT ioctl_addr and, on the SAME
// edge, advances ioctl_addr by 2 and raises ioctl_rd for one cycle - so
// in the cycle where i_RD is high, i_ADDR already names the NEXT
// halfword and addr_q (i_ADDR delayed one cycle) names the one just
// taken.  There is no handshake: o_DIN must always hold the halfword for
// i_ADDR, which is why the DDR3 half runs through a prefetch FIFO.  A
// leading ioctl_rd fires when ioctl_upload rises, at addr 0, with no
// sample - it lands in the EEPROM region and pops nothing.
//
// Clocking: the host face and the dirty timer are on i_CLK (102.4, =
// hps_io clk_sys); the harness nv client is on i_CLK_DDR (153.6).  The
// FIFO is the usual dual-clock gray-pointer pair.  Both halves hold
// themselves cleared while i_UPLOAD is low, so every save starts from
// empty pointers without a cross-domain flush handshake; the fetcher
// tracks its outstanding burst independently of the upload, so a burst
// in flight when an upload ended drains (dropped) before the next one
// can be requested.
//============================================================================
module CV1k_nvram #(
    parameter [28:0]  NAND_BASE_W = 29'h0688_0000,  // NAND image base
    parameter integer NAND_WORDS  = 16896           // 1 block x 64 x 264
)(
    //------ host face (c102) ------
    input  wire        i_CLK,
    input  wire        i_RST_n,
    input  wire        i_UPLOAD,
    input  wire        i_RD,
    input  wire [26:0] i_ADDR,
    output reg  [15:0] o_DIN,
    output reg         o_UPLOAD_REQ,               // 1-cycle pulse
    input  wire        i_DIRTY_EE,                 // 1-cycle pulses (c102)
    input  wire        i_DIRTY_ND,
    output wire [7:0]  o_EE_RADDR,                 // RTC host read face
    input  wire [15:0] i_EE_RDATA,                 //   (sync, 1 cycle)

    //------ harness nv client (c153) ------
    input  wire        i_CLK_DDR,
    input  wire        i_RST_DDR_n,
    output reg         o_nv_req,
    output reg  [28:0] o_nv_addr,
    output reg  [7:0]  o_nv_len,
    input  wire        i_nv_ack,
    input  wire        i_nv_dvld,
    input  wire [63:0] i_nv_data
);

    localparam integer BURST = 128;                 // words per nv request
    localparam [28:0] BLK1_W = NAND_BASE_W + 29'd16896;   // block 1 base

    // 1 s of quiet after the last write before asking Main to save.  Sim
    // shortens it: o_UPLOAD_REQ is a host-side hint with no game-visible
    // effect, and a 102.4 M-cycle wait is not reachable in a board sim.
`ifdef SYNTHESIS
    localparam [26:0] DIRTY_TICKS = 27'd102_400_000;
`else
    localparam [26:0] DIRTY_TICKS = 27'd10_240;     // 100 us
`endif

    //------------------------------------------------------------------
    // prefetch FIFO, 256 x 64: c153 fetcher writes, c102 host reads
    //------------------------------------------------------------------
    reg [63:0] fmem [0:255];
    reg [8:0]  f_wp, f_rp;                          // binary, own domains
    reg [8:0]  f_wg, f_rg;                          // gray launch registers
    reg [8:0]  wg_s1, wg_s2;                        // write gray -> c102
    reg [8:0]  rg_s1, rg_s2;                        // read gray  -> c153

    function automatic [8:0] gray2bin9(input [8:0] g);
        integer i;
        begin
            gray2bin9[8] = g[8];
            for (i = 7; i >= 0; i = i - 1)
                gray2bin9[i] = gray2bin9[i+1] ^ g[i];
        end
    endfunction

    //------------------------------------------------------------------
    // c153 fetcher: refill the FIFO from DDR3 while the upload is up
    //------------------------------------------------------------------
    reg  [1:0]  up_s;                               // i_UPLOAD -> c153
    reg         busy;                               // one burst outstanding
    reg  [7:0]  burst_left;
    reg  [16:0] fetched;                            // words requested so far

    wire        up_ddr  = up_s[1];
    wire [8:0]  f_used  = f_wp - gray2bin9(rg_s2);
    wire        f_room  = (f_used <= 9'd127);

    always @(posedge i_CLK_DDR or negedge i_RST_DDR_n) begin
        if (!i_RST_DDR_n) begin
            up_s <= 2'b00;
            f_wp <= 9'd0;  f_wg <= 9'd0; rg_s1 <= 9'd0; rg_s2 <= 9'd0;
            busy <= 1'b0;  burst_left <= 8'd0; fetched <= 17'd0;
            o_nv_req <= 1'b0; o_nv_addr <= 29'd0; o_nv_len <= 8'd0;
        end
        else begin
            up_s  <= {up_s[0], i_UPLOAD};
            rg_s1 <= f_rg;
            rg_s2 <= rg_s1;

            // the harness transaction is tracked to completion whatever
            // the upload does, so a burst still in flight when an upload
            // ended finishes (its words dropped) before the next upload
            // can request one - a request needs !busy
            if (i_nv_dvld && busy) begin
                if (up_ddr) begin
                    fmem[f_wp[7:0]] <= i_nv_data;
                    f_wp <= f_wp + 9'd1;
                    f_wg <= (f_wp + 9'd1) ^ ((f_wp + 9'd1) >> 1);
                end
                if (burst_left == 8'd1) busy <= 1'b0;
                burst_left <= burst_left - 8'd1;
            end
            if (o_nv_req && i_nv_ack) begin
                o_nv_req   <= 1'b0;
                o_nv_addr  <= o_nv_addr + 29'(BURST);
                fetched    <= fetched + 17'(BURST);
                busy       <= 1'b1;
                burst_left <= 8'(BURST);
            end

            if (!up_ddr) begin
                f_wp <= 9'd0; f_wg <= 9'd0;
                fetched   <= 17'd0;
                o_nv_req  <= 1'b0;
                o_nv_addr <= BLK1_W;
                o_nv_len  <= 8'(BURST);
            end
            else if (!o_nv_req && !busy && f_room
                     && (fetched < 17'(NAND_WORDS)))
                o_nv_req <= 1'b1;
`ifndef SYNTHESIS
            if (i_nv_dvld && up_ddr && (f_used >= 9'd256))
                $fatal(2, "[CV1k_nvram] prefetch FIFO overflow t=%0t", $time);
`endif
        end
    end

    //------------------------------------------------------------------
    // c102 host face: head register + halfword mux + dirty timer
    //------------------------------------------------------------------
    reg  [63:0] head_q;
    reg         head_v;
    reg  [26:0] addr_q;
    reg         dirty;
    reg  [26:0] dtmr;

    wire        f_ne  = (gray2bin9(wg_s2) != f_rp);
    wire        ee_rd = (i_ADDR < 27'd512);
    wire        pop   = i_RD && (addr_q >= 27'd512) && (addr_q[2:1] == 2'b11);

    assign o_EE_RADDR = i_ADDR[8:1];

    always @(*) o_DIN = ee_rd ? i_EE_RDATA : head_q[{i_ADDR[2:1], 4'b0000} +: 16];

    always @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) begin
            f_rp <= 9'd0; f_rg <= 9'd0; wg_s1 <= 9'd0; wg_s2 <= 9'd0;
            head_q <= 64'd0; head_v <= 1'b0; addr_q <= 27'd0;
            dirty <= 1'b0; dtmr <= 27'd0; o_UPLOAD_REQ <= 1'b0;
        end
        else begin
            wg_s1 <= f_wg;
            wg_s2 <= wg_s1;
            addr_q       <= i_ADDR;
            o_UPLOAD_REQ <= 1'b0;

            if (!i_UPLOAD) begin
                f_rp <= 9'd0; f_rg <= 9'd0; head_v <= 1'b0;
            end
            else if (!head_v || pop) begin
                if (f_ne) begin                     // sync read into the head
                    head_q <= fmem[f_rp[7:0]];
                    head_v <= 1'b1;
                    f_rp <= f_rp + 9'd1;
                    f_rg <= (f_rp + 9'd1) ^ ((f_rp + 9'd1) >> 1);
                end
                else head_v <= 1'b0;
            end

            // a write anywhere in the persisted state arms the save
            // request; the timer restarts on every pulse so a burst of
            // pages costs Main one request, not one per page
            if (i_DIRTY_EE || i_DIRTY_ND) begin
                dirty <= 1'b1;
                dtmr  <= 27'd0;
            end
            else if (dirty) begin
                if (dtmr == DIRTY_TICKS) begin
                    o_UPLOAD_REQ <= 1'b1;
                    dirty        <= 1'b0;
                end
                else dtmr <= dtmr + 27'd1;
            end
        end
    end

`ifndef SYNTHESIS
    // the host has no handshake: an empty FIFO under a data strobe means
    // the prefetch lost the race and the save file gets a stale word
    always @(posedge i_CLK)
        if (i_RST_n && i_RD && (addr_q >= 27'd512) && !head_v)
            $display("[CV1k_nvram] WARNING: upload underrun at byte %0d t=%0t",
                     addr_q, $time);
`endif

endmodule
`default_nettype wire
