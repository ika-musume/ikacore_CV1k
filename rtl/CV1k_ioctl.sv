`default_nettype none
//============================================================================
// CV1k_ioctl.sv - HPS ioctl download decoder + DDR3 packer          [H7b.4]
//
// Splits the ONE concatenated MRA download stream into the CV1k image
// stores, keyed on its OWN byte counter - hps_io's ioctl_addr is [26:0]
// = 128 MiB and the u2 part alone is 132 MiB, so ioctl_addr WRAPS
// mid-NAND and must never be trusted (i_ADDR is accepted only for its
// documented role in the port list; nothing here reads it).
//
// hps_io WIDE=1 (2026-07-27): each i_WR strobe carries a 16-bit word,
// little-endian - i_DATA[7:0] is stream byte cnt, [15:8] is cnt+1 - and
// the byte counter advances by 2.  Downloads always start at cnt=0, so
// cnt stays even and every region boundary below (all 8-byte aligned)
// falls between strobes: a word never straddles regions.
//
// 2026-09-03 - the GAME MRAs no longer send the DDR3 half of this
// layout.  Their NAND and YMZ roms carry an MRA `address=` attribute, so
// Main_MiSTer memcpys those images into DDR3 itself (0x3440_0000 and
// 0x3C80_0000, byte-for-byte what the packer below used to write) and
// this decoder sees only a download pulse at index 1/2 with no write
// strobes - its byte counter never leaves the u4 region and the packer
// never fires.  Nothing here changed: the full stream below is still
// supported and is what the Diag MRAs use.  Sim: +ioctl_ddr3direct.
// See docs/mra_ddr3_direct_upload_plan.md.
//
// Fixed game-agnostic layout (plan of record 2026-07-16; u4 moved to
// the FRONT 2026-07-28 - user directive: the boot image must reach the
// SDRAM NOR window (and the bring-up boot BRAM's NOR tap) FIRST, so a
// u4-only diag/boot MRA is simply a truncated stream and boots with
// DEFAULT OSD settings.  The MRA zero-pads short parts - see
// tb/ioctl_sim.sv for the sim streamer):
//
//   stream bytes                  target                       word base
//   [0,          0x040_0000)     u4 x2 (4 MiB)    -> SDRAM NOR window
//                                                    (addr = byte counter)
//   [0x040_0000, 0x880_0000)     NAND u2 132 MB   -> DDR3     0x0688_0000
//   [0x880_0000, 0x900_0000)     YMZ u23 8 MB slot-> DDR3     0x0790_0000
//   [0x900_0000, 0x980_0000)     YMZ u24 8 MB slot-> DDR3     0x07A0_0000
//   >= 0x980_0000                ignored (one-shot note)
//
// nvram restore (index 3, section C): its own byte counter, which IS
// the .nvm file offset (so an nvram download leaves the ROM-layout
// counter above untouched).  [0,512) are the RTC-9701 EEPROM's
// 256 LE words and go out on the o_EE_* write face; [512,...) are NAND
// BLOCK 1 raw (2026-09-06 user decision - the only block the measured
// titles write) and ride the same packer at NAND_BASE_W + 16896 (512 is
// 8-byte aligned, so no word straddles the split).  A short file stops.
//
// DDR3 lane rule: stream byte c -> 64-bit lane (c - region start) % 8
// little-endian (= the raw dump order = CV1k_nand's page layout).  All
// region boundaries are 8-byte aligned, so the packer never straddles
// regions and every region starts word-aligned.
//
// NOR byte order: a WIDE=1 word IS the bus halfword (NOR_BSWAP=0
// convention: stream "3d,df" -> i_DATA 0xdf3d - the accept probe), so
// the u4 sub-stream passes through as halfword strobes; u4-first means
// the byte counter IS the (even) NOR byte address - no rebase at all.
//
// Clocking: the ioctl/decoder side lives on i_CLK (102.4 MHz, = hps_io
// clk_sys); the DDR3 write face lives on i_CLK_DDR (153.6 MHz).  Packed
// words cross through a 16-deep dual-clock gray-pointer FIFO (redesign
// 2026-07-27: the old single-word toggle handshake held o_WAIT for the
// whole ~10-cycle round trip on EVERY 8th byte - roughly half the HPS
// duty cycle; the FIFO absorbs words at stream pace and o_WAIT only
// asserts near-full, which never happens at HPS byte pacing).  The board
// top muxes the DDRAM command pins to this module while o_DDR_OWN (DDR
// domain) - the core is held in reset for the whole download (o_HOLD
// keeps the reset sequencer's dl_hold up until the last word has
// drained), so the harness never contends for the face.
//============================================================================
module CV1k_ioctl #(
    // DDR3 word bases (64-bit-word addresses on DDRAM_ADDR).  Defaults are
    // the shipped map; ikacore_CV1k.sv overrides them from its single table.
    parameter [28:0] NAND_BASE_W = 29'h0688_0000,   // byte 0x3440_0000
    parameter [28:0] U23_BASE_W  = 29'h0790_0000,   // byte 0x3C80_0000
    parameter [28:0] U24_BASE_W  = 29'h07A0_0000    // u23 + 8 MB chip slot
) (
    //------ ioctl / decoder domain ------
    input  wire         i_CLK,           // 102.4 MHz (hps_io clk_sys)
    input  wire         i_RST_n,         // memory-subsystem reset (INITRST)

    // HPS ioctl in (hps_io WIDE=1: 16-bit data, {odd,even} bytes)
    input  wire         i_DOWNLOAD,
    input  wire         i_WR,
    input  wire [26:0]  i_ADDR,          // wraps at 128 MiB - documentation only
    input  wire [15:0]  i_DATA,
    input  wire [15:0]  i_INDEX,         // index 0 = the MRA ROM set, 3 = nvram
    output wire         o_WAIT,

    // CPU hold: download in flight OR packer draining (reset sequencer)
    output wire         o_HOLD,

    // H8t forensics: the internal byte counter, live
    output wire [27:0]  o_DBG_CNT,

    // u4 sub-stream -> CV1k_sdram loader port (rebased to 0; one strobe
    // per halfword, o_NOR_ADDR = the even byte address)
    output wire         o_NOR_DOWNLOAD,
    output reg          o_NOR_WR,
    output reg  [26:0]  o_NOR_ADDR,
    output reg  [15:0]  o_NOR_DATA,
    input  wire         i_NOR_WAIT,      // controller's o_LD_WAIT back in

    // nvram restore lane (index 3), EEPROM half -> the RTC-9701 host
    // write face; the NAND half rides the DDR3 packer below
    output reg          o_EE_WR,
    output reg  [7:0]   o_EE_ADDR,
    output reg  [15:0]  o_EE_DATA,

    //------ DDR3 face domain ------
    input  wire         i_CLK_DDR,       // 153.6 MHz (DDRAM face clock)
    output wire         o_DDR_OWN,       // board top: mux the DDRAM face here
    output reg          o_DDR_WE,        // held until !i_DDR_BUSY (f2sdram rule)
    output reg  [28:0]  o_DDR_ADDR,
    output reg  [63:0]  o_DDR_DIN,
    output reg  [7:0]   o_DDR_BE,
    input  wire         i_DDR_BUSY
);

// stream layout (byte counter units; u4-first 2026-07-28)
localparam [27:0] U4_END   = 28'h040_0000;   // u4 x2 NOR window (4 MiB)
localparam [27:0] NAND_END = 28'h880_0000;   // + u2 132 MiB
localparam [27:0] U23_END  = 28'h900_0000;   // + u23 8 MiB slot
localparam [27:0] U24_END  = 28'h980_0000;   // + u24 8 MiB slot = total

// DDR3 word bases: parameters, driven from the ONE map in ikacore_CV1k.sv

//------------------------------------------------------------------
// byte counter + region decode (102.4 domain)
//------------------------------------------------------------------
reg  [27:0] cnt;                         // accepted index-0 bytes this download
reg         dl_d;
wire        beat = i_DOWNLOAD && i_WR && (i_INDEX == 16'h0000);

// nvram restore (index 3): its OWN byte counter, so an nvram download
// leaves the ROM-layout counter untouched.  Bytes [0,512) are the
// EEPROM, the rest is NAND block 1 raw.
reg  [19:0] nvcnt;                           // .nvm file offset (135680 max)
wire        beat3 = i_DOWNLOAD && i_WR && (i_INDEX == 16'd3);
wire        nv_ee = (nvcnt < 20'd512);
localparam [24:0] NV_SKIP_W = 25'd64;        // 512 bytes >> 3
localparam [28:0] NV_BASE_W = NAND_BASE_W + 29'd16896;   // NAND block 1

// packed-word lane index: whichever counter drives this strobe
wire [1:0]  lane = beat3 ? nvcnt[2:1] : cnt[2:1];

// H8s bring-up fast lanes (board #19) - see the H8s block in
// ikacore_CV1k.sv; mainline folds both to constant 0
`ifdef CV1K_BRINGUP
wire beat4 = i_DOWNLOAD && i_WR && (i_INDEX == 16'd4) && !(|cnt[27:22]);
wire beat5 = i_DOWNLOAD && i_WR && (i_INDEX == 16'd5);
`else
wire beat4 = 1'b0;
wire beat5 = 1'b0;
`endif

wire in_u4   = (cnt < U4_END);
wire in_ddr3 = (cnt >= U4_END) && (cnt < U24_END);

// stream byte -> DDR3 word address.  The cnt-driven NAND/U23/U24 lanes
// share pk_cur_word, a running word counter that loads the region base
// on the beat that crosses a region boundary (lane==00, all boundaries
// 8-byte aligned) and otherwise increments once per completed word -
// no per-beat subtraction needed since the mapping is affine in cnt.
// beat5 (index-5 NAND-direct lane, bring-up only) counts its OWN bytes
// from 0 and writes raw pages from NAND page 0 - it must not ride the
// layout counter, so it keeps the explicit base+offset (folds away in a
// mainline fit where beat5 is constant 0).
wire [24:0] cw = cnt[27:3];              // bring-up beat5 lane only

//------------------------------------------------------------------
// 8-byte packer -> dual-clock word FIFO (16 x {addr, be, data})
//------------------------------------------------------------------
reg  [63:0] pk_data;
reg  [7:0]  pk_be_acc;                   // lanes filled so far (tail flush)
reg  [28:0] pk_cur_word;                 // word the bytes in pk_data belong to
reg         over_note;
reg         flush_pend;                  // download ended mid-word

reg         pf_push;
reg  [100:0] pf_din;                     // {addr[28:0], be[7:0], data[63:0]}

(* ramstyle = "MLAB" *) reg [100:0] pf_mem [0:15];
reg  [4:0]  pf_wp, pf_rp;                // binary pointers, own domains
reg  [4:0]  pf_wg, pf_rg;                // gray launch registers
reg  [4:0]  prg_s1, prg_s2;              // read gray  -> i_CLK
reg  [4:0]  pwg_s1, pwg_s2;              // write gray -> i_CLK_DDR

function automatic [4:0] g2b5(input [4:0] g);
    integer i;
    begin
        g2b5[4] = g[4];
        for (i = 3; i >= 0; i = i - 1) g2b5[i] = g2b5[i+1] ^ g[i];
    end
endfunction

wire [4:0] pf_used = pf_wp - g2b5(prg_s2);          // write-side view
wire       pf_room = (pf_used < 5'd14);
wire       pf_ne_w = (pf_used != 5'd0);             // write-side "not drained"

always @(posedge i_CLK) if (pf_push) pf_mem[pf_wp[3:0]] <= pf_din;

always @(posedge i_CLK or negedge i_RST_n) begin
    if (!i_RST_n) begin
        pf_wp <= 5'd0; pf_wg <= 5'd0; prg_s1 <= 5'd0; prg_s2 <= 5'd0;
    end
    else begin
        prg_s1 <= pf_rg;
        prg_s2 <= prg_s1;
        if (pf_push) begin
            pf_wp <= pf_wp + 5'd1;
            pf_wg <= (pf_wp + 5'd1) ^ ((pf_wp + 5'd1) >> 1);
        end
`ifndef SYNTHESIS
        if (pf_push && !pf_room && pf_used >= 5'd16)
            $fatal(2, "[CV1k_ioctl] word FIFO overflow t=%0t", $time);
`endif
    end
end

always @(posedge i_CLK or negedge i_RST_n) begin
    if (!i_RST_n) begin
        cnt <= 28'd0;   nvcnt <= 20'd0;  dl_d <= 1'b0;
        pk_data <= 64'd0; pk_be_acc <= 8'd0; pk_cur_word <= 29'd0;
        pf_push <= 1'b0; pf_din <= 101'd0;
        o_NOR_WR <= 1'b0; o_NOR_ADDR <= 27'd0; o_NOR_DATA <= 16'd0;
        o_EE_WR <= 1'b0; o_EE_ADDR <= 8'd0; o_EE_DATA <= 16'd0;
        over_note <= 1'b0; flush_pend <= 1'b0;
    end
    else begin
        dl_d    <= i_DOWNLOAD;
        pf_push <= 1'b0;
        if (i_DOWNLOAD && !dl_d) begin
            cnt        <= 28'd0;         // new download: restart the layout
            nvcnt      <= 20'd0;
            pk_be_acc  <= 8'd0;
            over_note  <= 1'b0;
            flush_pend <= 1'b0;
        end

        o_NOR_WR <= 1'b0;                // 1-cycle pulse per u4 halfword
        o_EE_WR  <= 1'b0;                // 1-cycle pulse per EEPROM word
        if (beat || beat3 || beat4 || beat5) begin
            if (beat3) nvcnt <= nvcnt + 20'd2;   // WIDE=1: two bytes/strobe
            else       cnt   <= cnt   + 28'd2;
            if (beat3 && nv_ee) begin
                o_EE_WR   <= 1'b1;       // the WIDE=1 word IS the LE file word
                o_EE_ADDR <= nvcnt[8:1];
                o_EE_DATA <= i_DATA;
            end
            else if ((beat && in_u4) || beat4) begin
                o_NOR_WR   <= 1'b1;
                o_NOR_ADDR <= {5'd0, cnt[21:1], 1'b0};   // u4-first: cnt IS the
                o_NOR_DATA <= i_DATA;                    // even NOR byte addr
            end
            else if ((beat && in_ddr3) || beat5 || beat3) begin
                pk_data[{lane, 4'b0000} +: 16] <= i_DATA;
                pk_be_acc  <= pk_be_acc | (8'h03 << {lane, 1'b0});
                if (beat3)
                    pk_cur_word <= NV_BASE_W + {4'd0, 25'(nvcnt[19:3]) - NV_SKIP_W};
                else if (beat5)
                    pk_cur_word <= NAND_BASE_W + {4'd0, cw};
                else if (lane == 2'b00) begin    // first beat of a new word
                    if (cnt == U4_END)        pk_cur_word <= NAND_BASE_W;
                    else if (cnt == NAND_END) pk_cur_word <= U23_BASE_W;
                    else if (cnt == U23_END)  pk_cur_word <= U24_BASE_W;
                    else                      pk_cur_word <= pk_cur_word + 29'd1;
                end
                if (lane == 2'b11) begin         // word complete -> enqueue
                    pf_push   <= 1'b1;
                    pf_din    <= {pk_cur_word, 8'hFF, {i_DATA, pk_data[47:0]}};
                    pk_be_acc <= 8'd0;
                end
            end
`ifndef SYNTHESIS
            else if (!over_note) begin
                $display("[CV1k_ioctl] note: stream bytes past 0x%07x ignored @%0t",
                         U24_END, $time);
                over_note <= 1'b1;
            end
`endif
        end
        // download ended mid-word (truncated stream): flush the partial
        // word with the lanes actually received
        if (!i_DOWNLOAD && dl_d && (pk_be_acc != 8'd0))
            flush_pend <= 1'b1;
        if (flush_pend && pf_room) begin
            pf_push    <= 1'b1;
            pf_din     <= {pk_cur_word, pk_be_acc, pk_data};
            pk_be_acc  <= 8'd0;
            flush_pend <= 1'b0;
        end
    end
end

assign o_NOR_DOWNLOAD = i_DOWNLOAD;
assign o_DBG_CNT      = cnt;
assign o_WAIT = ~pf_room | i_NOR_WAIT;
assign o_HOLD = i_DOWNLOAD | pf_ne_w | flush_pend | (pk_be_acc != 8'd0)
              | i_NOR_WAIT;

//------------------------------------------------------------------
// DDR3 write side (153.6 domain): pop the word FIFO, hold WE until the
// face takes it (!BUSY).  o_DDR_OWN covers the whole download plus any
// undrained words, so the board top's mux only ever hands a quiet face
// back to the harness (which is in reset throughout - o_HOLD keeps the
// CPU POR down).
//------------------------------------------------------------------
reg  [2:0] dl_s;                         // i_DOWNLOAD synced + hold

wire [4:0]   pf_head_used = g2b5(pwg_s2) - pf_rp;
wire         pf_ne_r      = (pf_head_used != 5'd0);
wire [100:0] pf_head      = pf_mem[pf_rp[3:0]];

always @(posedge i_CLK_DDR or negedge i_RST_n) begin
    if (!i_RST_n) begin
        pf_rp <= 5'd0; pf_rg <= 5'd0; pwg_s1 <= 5'd0; pwg_s2 <= 5'd0;
        dl_s <= 3'b000;
        o_DDR_WE <= 1'b0; o_DDR_ADDR <= 29'd0;
        o_DDR_DIN <= 64'd0; o_DDR_BE <= 8'd0;
    end
    else begin
        pwg_s1 <= pf_wg;
        pwg_s2 <= pwg_s1;
        dl_s   <= {dl_s[1:0], i_DOWNLOAD};
        if ((!o_DDR_WE || !i_DDR_BUSY) && pf_ne_r) begin
            o_DDR_WE   <= 1'b1;
            o_DDR_ADDR <= pf_head[100:72];
            o_DDR_BE   <= pf_head[71:64];
            o_DDR_DIN  <= pf_head[63:0];
            pf_rp <= pf_rp + 5'd1;
            pf_rg <= (pf_rp + 5'd1) ^ ((pf_rp + 5'd1) >> 1);
        end
        else if (o_DDR_WE && !i_DDR_BUSY) begin
            o_DDR_WE <= 1'b0;
        end
    end
end

assign o_DDR_OWN = (|dl_s) | o_DDR_WE | pf_ne_r;

wire _unused = &{1'b0, i_ADDR, i_INDEX[15:1], 1'b0};

endmodule
`default_nettype wire
