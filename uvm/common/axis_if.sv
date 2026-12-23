`timescale 1ns/1ps
// =============================================================================
// axis_if : giao dien AXI-Stream rut gon (tdata / tvalid / tready, 32 bit)
//   allow_drop: top noi vao tin hieu cho phep ben gui bo tvalid ma chua bat tay
//   (vd DMA huy job vi SLVERR). Khong dung thi noi 0.
// =============================================================================
interface axis_if (input logic clk, input logic rst_n);
    logic [31:0] tdata;
    logic        tvalid, tready;
    logic        allow_drop;

`ifndef NO_SVA
    a_hold: assert property (@(posedge clk) disable iff (!rst_n || allow_drop)
        tvalid && !tready |=> tvalid && $stable(tdata));
`endif
endinterface
