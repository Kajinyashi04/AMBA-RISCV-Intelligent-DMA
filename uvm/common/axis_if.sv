`timescale 1ns/1ps
// =============================================================================
// axis_if : giao dien AXI-Stream rut gon (tdata / tvalid / tready, 32 bit)
// =============================================================================
interface axis_if (input logic clk, input logic rst_n);
    logic [31:0] tdata;
    logic        tvalid, tready;

`ifndef NO_SVA
    a_hold: assert property (@(posedge clk) disable iff (!rst_n)
        tvalid && !tready |=> tvalid && $stable(tdata));
`endif
endinterface
