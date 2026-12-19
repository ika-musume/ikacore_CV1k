// SPDX-License-Identifier: GPL-3.0-or-later
`default_nettype none

module CV1k_async_fifo #(
    parameter integer WIDTH = 8,
    parameter integer ADDR_WIDTH = 3,
    parameter RAMSTYLE = "MLAB"
) (
    input  wire                 i_wclk,
    input  wire                 i_wrst_n,
    input  wire                 i_wen,
    input  wire [WIDTH-1:0]     i_wdata,
    output wire                 o_wfull,

    input  wire                 i_rclk,
    input  wire                 i_rrst_n,
    input  wire                 i_ren,
    output wire [WIDTH-1:0]     o_rdata,
    output wire                 o_rempty
);

    localparam integer PTR_WIDTH = ADDR_WIDTH + 1;
    localparam integer DEPTH = 1 << ADDR_WIDTH;

    logic [PTR_WIDTH-1:0] wbin, wgray, rbin, rgray;
    logic wfull_q, rempty_q;
    (* async_reg = "true" *) logic [PTR_WIDTH-1:0] rgray_w1, rgray_w2;
    (* async_reg = "true" *) logic [PTR_WIDTH-1:0] wgray_r1, wgray_r2;

    wire wtake = i_wen && !wfull_q;
    wire rtake = i_ren && !rempty_q;
    wire [PTR_WIDTH-1:0] wbin_next = wbin + PTR_WIDTH'(wtake);
    wire [PTR_WIDTH-1:0] rbin_next = rbin + PTR_WIDTH'(rtake);
    wire [PTR_WIDTH-1:0] wgray_next = (wbin_next >> 1) ^ wbin_next;
    wire [PTR_WIDTH-1:0] rgray_next = (rbin_next >> 1) ^ rbin_next;

    wire wfull_next = (wgray_next ==
                      {~rgray_w2[PTR_WIDTH-1:PTR_WIDTH-2],
                        rgray_w2[PTR_WIDTH-3:0]});
    wire rempty_next = (rgray_next == wgray_r2);
    assign o_wfull = wfull_q;
    assign o_rempty = rempty_q;

    // M10K cannot serve an asynchronous read, so its address register holds
    // rbin_next: after the edge the unregistered output is mem[rbin], the
    // same word the LUT-RAM form presents combinationally.
    generate
    if (RAMSTYLE == "M10K") begin : g_m10k
        (* ramstyle = "M10K" *) logic [WIDTH-1:0] mem [0:DEPTH-1];
        logic [WIDTH-1:0] rdata_q;
        always_ff @(posedge i_wclk)
            if (i_wrst_n && wtake)
                mem[wbin[ADDR_WIDTH-1:0]] <= i_wdata;
        always_ff @(posedge i_rclk)
            rdata_q <= mem[rbin_next[ADDR_WIDTH-1:0]];
        assign o_rdata = rdata_q;
    end else begin : g_mlab
        // no_rw_check: the FIFO never reads the word being written (empty/full
        // guards); without it a same-clock instance is left as flops.
        (* ramstyle = "MLAB, no_rw_check" *) logic [WIDTH-1:0] mem [0:DEPTH-1];
        always_ff @(posedge i_wclk)
            if (i_wrst_n && wtake)
                mem[wbin[ADDR_WIDTH-1:0]] <= i_wdata;
        assign o_rdata = mem[rbin[ADDR_WIDTH-1:0]];
    end
    endgenerate

    always_ff @(posedge i_wclk or negedge i_wrst_n) begin
        if (!i_wrst_n) begin
            wbin <= '0;
            wgray <= '0;
            wfull_q <= 1'b0;
            rgray_w1 <= '0;
            rgray_w2 <= '0;
        end else begin
            rgray_w1 <= rgray;
            rgray_w2 <= rgray_w1;
            wfull_q <= wfull_next;
            if (wtake) begin
                wbin <= wbin_next;
                wgray <= wgray_next;
            end
        end
    end

    always_ff @(posedge i_rclk or negedge i_rrst_n) begin
        if (!i_rrst_n) begin
            rbin <= '0;
            rgray <= '0;
            rempty_q <= 1'b1;
            wgray_r1 <= '0;
            wgray_r2 <= '0;
        end else begin
            wgray_r1 <= wgray;
            wgray_r2 <= wgray_r1;
            rempty_q <= rempty_next;
            if (rtake) begin
                rbin <= rbin_next;
                rgray <= rgray_next;
            end
        end
    end

`ifndef SYNTHESIS
    /* verilator lint_off SYNCASYNCNET */
    always_ff @(posedge i_wclk)
        if (i_wrst_n && i_wen && o_wfull)
            $fatal(2, "[CV1k_async_fifo] write overflow");
    always_ff @(posedge i_rclk)
        if (i_rrst_n && i_ren && o_rempty)
            $fatal(2, "[CV1k_async_fifo] read underflow");
    /* verilator lint_on SYNCASYNCNET */
`endif

endmodule

`default_nettype wire
