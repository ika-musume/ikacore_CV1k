`default_nettype none
//============================================================================
// CV1k_rtc9701.sv - Epson RTC-9701-JE serial RTC + 4 kbit EEPROM (U14)
//
// The SH-3 bit-bangs this part through the U13 CPLD register at 0x10C00001
// ({CE,CLK,DI} = d[2:0]; reads return {1,1,1,DO}), so every serial edge is a
// CKIO-grid event and the engine advances on i_CLK under i_CKIO_PCEN exactly
// as CV1k_cpld does.  Protocol and register map are the application manual's:
// a 4-bit MSB-first mode nibble (0h RTC write, 8h RTC read, 2h EEPROM write,
// Ah EEPROM read, 6h write-enable = ignored), then repeating RTC 12-bit
// address+data frames in cycle mode, or an EEPROM {seg,addr,0} field followed
// by 16 data bits.  DI is sampled on the clock rise and DO is updated on the
// fall; Busy is not modelled, so DO reads Ready outside a read mode.  The
// calendar is a BCD carry chain off i_TICK with the manual's month lengths
// and leap rule, seeded by i_SET from the host clock.  The EEPROM is one
// 256x16 block powered up all-FF (fresh chip) with a single write port muxed
// between the serial engine and the host restore face, and two independent
// read ports (serial engine / host save face) on the dual-port M10K.
//============================================================================

module CV1k_rtc9701 #(parameter integer TICKS_PER_SEC = 32768) (
    input  wire        i_CLK,
    input  wire        i_RST_n,
    input  wire        i_CKIO_PCEN,     // CPLD serial regs move only on PCEN

    input  wire        i_CE,            // CV1k_cpld o_EEPROM_CE
    input  wire        i_SCLK,          //             o_EEPROM_CLK
    input  wire        i_DI,            //             o_EEPROM_DI
    output reg         o_DO,            //          -> i_EEPROM_DO

    input  wire        i_TICK,          // 1-cycle i_CLK pulse, TICKS_PER_SEC/s
    input  wire        i_SET,           // 1-cycle pulse: load calendar
    input  wire [55:0] i_SET_BCD,       // {wday,year,month,day,hour,min,sec}

    input  wire        i_HW_WE,         // host EEPROM write (nvram restore)
    input  wire [7:0]  i_HW_ADDR,
    input  wire [15:0] i_HW_DATA,
    input  wire [7:0]  i_HR_ADDR,       // host EEPROM read (nvram save)
    output wire [15:0] o_HR_DATA,
    output reg         o_DIRTY          // 1-cycle pulse per serial EEPROM write
);

    //------------------------------------------------------------------
    // 256 x 16 EEPROM: one write port (serial | host restore), two
    // independent read ports (serial / host).  Fresh chip = FF.
    //------------------------------------------------------------------
    reg [15:0] mem [0:255];
    reg [15:0] qa;              // serial-side read port
    reg [15:0] qb, hr_q;        // host-side read port (2-cycle latency)

    initial begin
`ifdef SYNTHESIS
        $readmemh("rtl/CV1k_rtc9701_eeprom.hex", mem);
`else
        $readmemh("CV1k_rtc9701_eeprom.hex", mem);
`endif
    end

    //------------------------------------------------------------------
    // calendar registers (BCD) + the 8..F scratch bytes
    //------------------------------------------------------------------
    reg [7:0] r_sec, r_min, r_hour, r_wday, r_day, r_month, r_year;
    reg [7:0] r_aux [0:7];              // addresses 8..F (B reads 0)

    localparam integer     TCW    = (TICKS_PER_SEC > 2) ? $clog2(TICKS_PER_SEC) : 2;
    localparam [31:0]      TC_MAX = TICKS_PER_SEC - 1;
    localparam [TCW-1:0]   TC_ONE = 1;

    reg [TCW-1:0] tick_cnt;
    wire sec_tick = i_TICK && (tick_cnt == TC_MAX[TCW-1:0]);

    function automatic [7:0] bcd_inc(input [7:0] v);
        bcd_inc = (v[3:0] == 4'd9) ? {v[7:4] + 4'd1, 4'd0} : (v + 8'd1);
    endfunction

    // leap year: the register only spans 2000..2099, so "divisible by 4";
    // in BCD 10*T+U is congruent to 2*T+U mod 4
    wire [1:0] yr_mod4 = r_year[1:0] + {r_year[4], 1'b0};
    wire       leap    = (yr_mod4 == 2'b00);

    reg [7:0] last_day;
    always_comb begin
        case (r_month)
            8'h04, 8'h06, 8'h09, 8'h11: last_day = 8'h30;
            8'h02:                      last_day = leap ? 8'h29 : 8'h28;
            default:                    last_day = 8'h31;
        endcase
    end

    //------------------------------------------------------------------
    // serial engine
    //------------------------------------------------------------------
    localparam [2:0] S_MODE = 3'd0,   // collecting the 4-bit mode nibble
                     S_RTCW = 3'd1,
                     S_RTCR = 3'd2,
                     S_EEW  = 3'd3,
                     S_EER  = 3'd4,
                     S_IGN  = 3'd5;   // ignore everything until CE falls

    reg  [2:0]  state;
    reg  [4:0]  bitcnt;               // bit index inside the current frame
    reg  [14:0] sh;                   // DI shift register
    reg  [15:0] outsh;                // DO shift register
    reg  [3:0]  rtc_addr;
    reg  [7:0]  ee_addr;
    reg  [15:0] ee_wdata;
    reg         ee_ld1, ee_ld2;       // ee_addr valid -> qa valid -> outsh load
    reg         ser_we;               // serial EEPROM write strobe
    reg         rtc_we;               // serial RTC register write strobe
    reg  [7:0]  rtc_wdata;

    reg  sclk_d, ce_d;
    wire ce_rise   =  i_CE && !ce_d;
    wire sclk_rise =  i_CE &&  i_SCLK && !sclk_d;
    wire sclk_fall =  i_CE && !i_SCLK &&  sclk_d;
    wire ee_ld     =  i_CKIO_PCEN && sclk_rise && (state == S_EER) &&
                       (bitcnt == 5'd11);

    wire [3:0]  nib   = {sh[2:0], i_DI};      // mode nibble  at bit 3
    wire [3:0]  rtc_a = {sh[2:0], i_DI};      // RTC address  at bit 3
    wire [7:0]  rtc_d = {sh[6:0], i_DI};      // RTC data     at bit 11
    wire [7:0]  ee_a  =  sh[7:0];             // EEPROM addr  at bit 11
    wire [15:0] ee_d  = {sh[14:0], i_DI};     // EEPROM data  at bit 27

    // RTC read data (address 7 is the fixed 0x20 century byte)
    reg [7:0] rtc_rd;
    always_comb begin
        case (rtc_a)
            4'h0:    rtc_rd = r_sec;
            4'h1:    rtc_rd = r_min;
            4'h2:    rtc_rd = r_hour;
            4'h3:    rtc_rd = r_wday;
            4'h4:    rtc_rd = r_day;
            4'h5:    rtc_rd = r_month;
            4'h6:    rtc_rd = r_year;
            4'h7:    rtc_rd = 8'h20;
            4'hB:    rtc_rd = 8'h00;
            default: rtc_rd = r_aux[rtc_a[2:0]];
        endcase
    end

    always_ff @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) begin
            sclk_d <= 1'b0; ce_d <= 1'b0;
            state  <= S_MODE; bitcnt <= 5'd0;
            sh     <= 15'd0; outsh <= 16'd0;
            rtc_addr <= 4'd0; ee_addr <= 8'd0; ee_wdata <= 16'd0;
            ee_ld1 <= 1'b0; ee_ld2 <= 1'b0; ser_we <= 1'b0; rtc_we <= 1'b0; rtc_wdata <= 8'd0;
            o_DO   <= 1'b1; o_DIRTY <= 1'b0;
        end else begin
            ser_we  <= 1'b0;
            rtc_we  <= 1'b0;
            o_DIRTY <= 1'b0;

            // ee_addr valid one cycle after ee_ld; qa (dual-port read)
            // valid one cycle after that; load outsh the cycle after
            ee_ld1 <= ee_ld;
            ee_ld2 <= ee_ld1;
            if (ee_ld2) outsh <= qa;

            if (i_CKIO_PCEN) begin
                sclk_d <= i_SCLK;
                ce_d   <= i_CE;

                if (!i_CE || ce_rise) begin
                    state  <= S_MODE;
                    bitcnt <= 5'd0;
                    o_DO   <= 1'b1;              // Ready
                end else if (sclk_rise) begin
                    sh     <= {sh[13:0], i_DI};
                    bitcnt <= bitcnt + 5'd1;

                    case (state)
                    S_MODE: if (bitcnt == 5'd3) begin
                        bitcnt <= 5'd0;
                        case (nib)
                            4'b0000: state <= S_RTCW;
                            4'b1000: state <= S_RTCR;
                            4'b0010: state <= S_EEW;
                            4'b1010: state <= S_EER;
                            default: state <= S_IGN;  // incl. 0110 write-enable
                        endcase
                    end

                    S_RTCW: begin
                        if (bitcnt == 5'd3)  rtc_addr <= rtc_a;
                        if (bitcnt == 5'd11) begin
                            bitcnt    <= 5'd0;        // cycle mode: the mode
                            state     <= S_MODE;      // nibble repeats per frame
                            rtc_we    <= 1'b1;
                            rtc_wdata <= rtc_d;
                        end
                    end

                    S_RTCR: begin
                        if (bitcnt == 5'd3) begin
                            rtc_addr <= rtc_a;
                            outsh    <= {rtc_rd, 8'h00};
                        end
                        if (bitcnt == 5'd11) begin
                            bitcnt <= 5'd0;           // cycle mode
                            state  <= S_MODE;
                        end
                    end

                    S_EEW: begin
                        if (bitcnt == 5'd11) ee_addr <= ee_a;
                        if (bitcnt == 5'd27) begin
                            ee_wdata <= ee_d;
                            ser_we   <= 1'b1;
                            o_DIRTY  <= 1'b1;
                            state    <= S_IGN;
                        end
                    end

                    S_EER: begin
                        if (bitcnt == 5'd11) ee_addr <= ee_a;
                        if (bitcnt == 5'd27) state <= S_IGN;
                    end

                    default: ;                        // S_IGN
                    endcase
                end else if (sclk_fall) begin
                    if (state == S_RTCR || state == S_EER) begin
                        o_DO  <= outsh[15];
                        outsh <= {outsh[14:0], 1'b0};
                    end else begin
                        o_DO  <= 1'b1;                // Ready
                    end
                end
            end
        end
    end

    //------------------------------------------------------------------
    // calendar: tick divider then the BCD carry chain.  A serial register
    // write overrides the advance, and i_SET overrides both.
    //------------------------------------------------------------------
    integer k;
    always_ff @(posedge i_CLK or negedge i_RST_n) begin
        if (!i_RST_n) begin
            tick_cnt <= {TCW{1'b0}};
            r_sec <= 8'h00; r_min <= 8'h00; r_hour <= 8'h00; r_wday <= 8'h00;
            r_day <= 8'h00; r_month <= 8'h00; r_year <= 8'h00;
            for (k = 0; k < 8; k = k + 1) r_aux[k] <= 8'h00;
        end else begin
            if (i_TICK)
                tick_cnt <= sec_tick ? {TCW{1'b0}} : (tick_cnt + TC_ONE);

            if (sec_tick) begin
                if (r_sec != 8'h59) r_sec <= bcd_inc(r_sec);
                else begin
                    r_sec <= 8'h00;
                    if (r_min != 8'h59) r_min <= bcd_inc(r_min);
                    else begin
                        r_min <= 8'h00;
                        if (r_hour != 8'h23) r_hour <= bcd_inc(r_hour);
                        else begin
                            r_hour <= 8'h00;
                            r_wday <= r_wday[6] ? 8'h01 : {r_wday[6:0], 1'b0};
                            if (r_day != last_day) r_day <= bcd_inc(r_day);
                            else begin
                                r_day <= 8'h01;
                                if (r_month != 8'h12) r_month <= bcd_inc(r_month);
                                else begin
                                    r_month <= 8'h01;
                                    r_year  <= (r_year == 8'h99) ? 8'h00
                                                                : bcd_inc(r_year);
                                end
                            end
                        end
                    end
                end
            end

            if (rtc_we) begin
                case (rtc_addr)
                    4'h0:    r_sec   <= rtc_wdata;
                    4'h1:    r_min   <= rtc_wdata;
                    4'h2:    r_hour  <= rtc_wdata;
                    4'h3:    r_wday  <= rtc_wdata;
                    4'h4:    r_day   <= rtc_wdata;
                    4'h5:    r_month <= rtc_wdata;
                    4'h6:    r_year  <= rtc_wdata;
                    4'h7:    ;                          // Y100 is read-only
                    default: r_aux[rtc_addr[2:0]] <= rtc_wdata;
                endcase
            end

            if (i_SET) begin
                r_sec   <= i_SET_BCD[7:0];
                r_min   <= i_SET_BCD[15:8];
                r_hour  <= i_SET_BCD[23:16];
                r_day   <= i_SET_BCD[31:24];
                r_month <= i_SET_BCD[39:32];
                r_year  <= i_SET_BCD[47:40];
                r_wday  <= 8'h01 << i_SET_BCD[50:48];
            end
        end
    end

    //------------------------------------------------------------------
    // EEPROM array ports: one write port, two independent read ports
    // (serial engine / host save-restore) - a true dual-port M10K.
    //------------------------------------------------------------------
    wire        mem_we    = ser_we | i_HW_WE;
    wire [7:0]  mem_waddr = ser_we ? ee_addr  : i_HW_ADDR;
    wire [15:0] mem_wdata = ser_we ? ee_wdata : i_HW_DATA;

    always_ff @(posedge i_CLK) begin
        if (mem_we) mem[mem_waddr] <= mem_wdata;
    end

    always_ff @(posedge i_CLK) qa <= mem[ee_addr];

    always_ff @(posedge i_CLK) begin
        qb   <= mem[i_HR_ADDR];
        hr_q <= qb;
    end

    assign o_HR_DATA = hr_q;

    wire _unused = &{1'b0, i_SET_BCD[55:51], 1'b0};

`ifndef SYNTHESIS
    // bring-up trace (+rtctrace): decoded serial transactions
    reg rtctrace = 1'b0;
    initial rtctrace = $test$plusargs("rtctrace");
    always @(posedge i_CLK) if (rtctrace) begin
        if (i_CKIO_PCEN && sclk_rise && state == S_MODE && bitcnt == 5'd3)
            $display("[rtc] mode %01x t=%0t", nib, $time);
        if (rtc_we)
            $display("[rtc] RTC write reg %01x <= %02x t=%0t",
                     rtc_addr, rtc_wdata, $time);
        if (i_CKIO_PCEN && sclk_rise && state == S_RTCR && bitcnt == 5'd3)
            $display("[rtc] RTC read  reg %01x => %02x t=%0t",
                     rtc_a, rtc_rd, $time);
        if (i_SET)
            $display("[rtc] host SET %014x t=%0t", i_SET_BCD, $time);
        if (ser_we)
            $display("[rtc] EE write  %02x <= %04x t=%0t",
                     ee_addr, ee_wdata, $time);
        if (i_CKIO_PCEN && sclk_rise && state == S_EER && bitcnt == 5'd11)
            $display("[rtc] EE read   %02x t=%0t", ee_a, $time);
    end
`endif

endmodule
`default_nettype none
