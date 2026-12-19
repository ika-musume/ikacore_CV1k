// SPDX-License-Identifier: GPL-3.0-or-later
`default_nettype none

// Asynchronous assertion, two-flop synchronous release for one clock domain.
module CV1k_reset_sync (
    input  wire i_clk,
    input  wire i_async_rst_n,
    output wire o_rst_n
);
    (* async_reg = "true" *) logic [1:0] sync_q;

    always_ff @(posedge i_clk or negedge i_async_rst_n) begin
        if (!i_async_rst_n)
            sync_q <= 2'b00;
        else
            sync_q <= {sync_q[0], 1'b1};
    end

    assign o_rst_n = sync_q[1];
endmodule

`default_nettype wire
