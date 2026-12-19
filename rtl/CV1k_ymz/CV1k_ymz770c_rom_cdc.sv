// SPDX-License-Identifier: GPL-3.0-or-later
`default_nettype none

// One-train-at-a-time CDC bridge between the 16.384 MHz YMZ domain and
// the unrelated MiSTer DDR3 harness clock.  Commands and return data cross
// only through gray-pointer asynchronous FIFOs; every level crossing is
// contained inside CV1k_async_fifo's 2FF synchronizers.
module CV1k_ymz770c_rom_cdc (
    input  wire         i_ymz_clk,
    input  wire         i_ymz_rst_n,
    input  wire         i_ymz_ce,
    output wire         o_ymz_idle,
    input  wire         i_cmd_valid,
    output wire         o_cmd_ready,
    input  wire [28:0]  i_cmd_addr,
    input  wire [10:0]  i_cmd_len,
    output wire         o_rsp_valid,
    input  wire         i_rsp_ready,
    output wire [63:0]  o_rsp_data,
    output wire         o_rsp_last,

    input  wire         i_ddr_clk,
    input  wire         i_ddr_rst_n,
    output logic        o_ddr_req,
    output logic [28:0] o_ddr_addr,
    output logic [10:0] o_ddr_len,
    input  wire         i_ddr_rdy,
    input  wire         i_ddr_dvld,
    input  wire [63:0]  i_ddr_data
);

    // Every YMZ-side FIFO handshake is qualified by the core enable: a
    // frontend strobe now spans several i_clk cycles between enabled edges.
    wire cmd_push, rsp_pop;

    wire cmd_full, cmd_empty;
    wire [39:0] cmd_rdata;
    logic cmd_pop;
    CV1k_async_fifo #(.WIDTH(40), .ADDR_WIDTH(2)) u_cmd_fifo (
        .i_wclk(i_ymz_clk), .i_wrst_n(i_ymz_rst_n),
        .i_wen(cmd_push),
        .i_wdata({i_cmd_addr, i_cmd_len}), .o_wfull(cmd_full),
        .i_rclk(i_ddr_clk), .i_rrst_n(i_ddr_rst_n),
        .i_ren(cmd_pop), .o_rdata(cmd_rdata), .o_rempty(cmd_empty)
    );
    assign o_cmd_ready = !cmd_full;

    wire rsp_full, rsp_empty;
    wire [64:0] rsp_rdata;
    logic rsp_push;
    logic [64:0] rsp_wdata;
    CV1k_async_fifo #(.WIDTH(65), .ADDR_WIDTH(7),
                      .RAMSTYLE("M10K")) u_rsp_fifo (
        .i_wclk(i_ddr_clk), .i_wrst_n(i_ddr_rst_n),
        .i_wen(rsp_push), .i_wdata(rsp_wdata), .o_wfull(rsp_full),
        .i_rclk(i_ymz_clk), .i_rrst_n(i_ymz_rst_n),
        .i_ren(rsp_pop),
        .o_rdata(rsp_rdata), .o_rempty(rsp_empty)
    );
    assign o_rsp_valid = !rsp_empty;
    assign {o_rsp_last, o_rsp_data} = rsp_rdata;
    assign cmd_push = i_ymz_ce && i_cmd_valid && o_cmd_ready;
    assign rsp_pop  = i_ymz_ce && i_rsp_ready && o_rsp_valid;

    // Train tracking lives entirely in the YMZ domain: set when the command
    // is handed over, cleared when its last word is consumed.  o_ymz_idle is
    // the save-state agent's "no ROM traffic in flight" condition.
    logic train_active;
    always_ff @(posedge i_ymz_clk or negedge i_ymz_rst_n) begin
        if (!i_ymz_rst_n)
            train_active <= 1'b0;
        else if (cmd_push)
            train_active <= 1'b1;
        else if (rsp_pop && o_rsp_last)
            train_active <= 1'b0;
    end
    assign o_ymz_idle = !train_active && !o_rsp_valid;

    logic [10:0] return_left;
    logic active;

    always_ff @(posedge i_ddr_clk or negedge i_ddr_rst_n) begin
        if (!i_ddr_rst_n) begin
            cmd_pop <= 1'b0;
            rsp_push <= 1'b0;
            rsp_wdata <= '0;
            o_ddr_req <= 1'b0;
            o_ddr_addr <= '0;
            o_ddr_len <= '0;
            return_left <= '0;
            active <= 1'b0;
        end else begin
            cmd_pop <= 1'b0;
            rsp_push <= 1'b0;

            if (!active && !o_ddr_req && !cmd_empty) begin
                o_ddr_addr <= cmd_rdata[39:11];
                o_ddr_len <= cmd_rdata[10:0];
                o_ddr_req <= 1'b1;
                cmd_pop <= 1'b1;
            end
            if (o_ddr_req && i_ddr_rdy) begin
                o_ddr_req <= 1'b0;
                return_left <= o_ddr_len;
                active <= 1'b1;
            end
            if (i_ddr_dvld && active) begin
                rsp_push <= 1'b1;
                rsp_wdata <= {return_left == 11'd1, i_ddr_data};
                return_left <= return_left - 11'd1;
                if (return_left == 11'd1)
                    active <= 1'b0;
            end
        end
    end

`ifndef SYNTHESIS
    /* verilator lint_off SYNCASYNCNET */
    always_ff @(posedge i_ddr_clk) begin
        if (i_ddr_rst_n && i_ddr_dvld && !active)
            $fatal(2, "[CV1k_ymz770c_rom_cdc] stray DDR word");
        if (i_ddr_rst_n && rsp_push && rsp_full)
            $fatal(2, "[CV1k_ymz770c_rom_cdc] response FIFO overflow");
        if (i_ddr_rst_n && o_ddr_req && o_ddr_len == 11'd0)
            $fatal(2, "[CV1k_ymz770c_rom_cdc] zero-length request");
    end
    /* verilator lint_on SYNCASYNCNET */
`endif

endmodule

`default_nettype wire
