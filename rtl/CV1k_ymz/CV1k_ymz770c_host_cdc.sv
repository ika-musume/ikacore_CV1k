// SPDX-License-Identifier: GPL-3.0-or-later
`default_nettype none

// Normal-mode-1 host interface.  The real device latches CD[7:0] and AD on
// the rising edge of /WR.  The captured 9-bit event crosses to the unrelated
// YMZ clock through an async FIFO, preserving address/data write order.
module CV1k_ymz770c_host_cdc (
    input  wire       i_host_clk,
    input  wire       i_host_rst_n,
    input  wire       i_host_cs_n,
    input  wire       i_host_wr_n,
    input  wire       i_host_ad,
    input  wire [7:0] i_host_data,
    input  wire       i_host_accept,
    output logic      o_host_overflow,

    input  wire       i_ymz_clk,
    input  wire       i_ymz_rst_n,
    input  wire       i_ymz_ce,
    output wire       o_event_valid,
    input  wire       i_event_ready,
    output wire       o_event_ad,
    output wire [7:0] o_event_data
);

    logic write_active_d;
    logic event_ad_q;
    logic [7:0] event_data_q;
    logic fifo_write;
    wire fifo_full, fifo_empty;
    wire [8:0] fifo_rdata;
    wire write_active = !i_host_cs_n && !i_host_wr_n;

    always_ff @(posedge i_host_clk or negedge i_host_rst_n) begin
        if (!i_host_rst_n) begin
            write_active_d <= 1'b0;
            event_ad_q <= 1'b0;
            event_data_q <= 8'd0;
            fifo_write <= 1'b0;
            o_host_overflow <= 1'b0;
        end else begin
            write_active_d <= write_active;
            fifo_write <= 1'b0;
            if (write_active) begin
                event_ad_q <= i_host_ad;
                event_data_q <= i_host_data;
            end
            if (write_active_d && !write_active && i_host_accept) begin
                if (!fifo_full)
                    fifo_write <= 1'b1;
                else
                    o_host_overflow <= 1'b1;
            end
        end
    end

    CV1k_async_fifo #(.WIDTH(9), .ADDR_WIDTH(4)) u_host_fifo (
        .i_wclk(i_host_clk), .i_wrst_n(i_host_rst_n),
        .i_wen(fifo_write), .i_wdata({event_ad_q, event_data_q}),
        .o_wfull(fifo_full),
        .i_rclk(i_ymz_clk), .i_rrst_n(i_ymz_rst_n),
        .i_ren(i_ymz_ce && o_event_valid && i_event_ready),
        .o_rdata(fifo_rdata), .o_rempty(fifo_empty)
    );

    assign o_event_valid = !fifo_empty;
    assign {o_event_ad, o_event_data} = fifo_rdata;

endmodule

`default_nettype wire
