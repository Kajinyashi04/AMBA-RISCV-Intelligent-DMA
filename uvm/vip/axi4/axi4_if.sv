`timescale 1ns/1ps
// =============================================================================
// axi4_if : giao dien AXI4 rut gon nhu trong SoC (INCR, 32 bit, khong ID,
//           khong awsize / awburst): AW / W / B / AR / R, co awlen / arlen,
//           wlast / rlast. Kem assertion giao thuc (tat bang +define+NO_SVA).
// =============================================================================
interface axi4_if (input logic clk, input logic rst_n);
    logic [31:0] awaddr;  logic [7:0] awlen;  logic awvalid, awready;
    logic [31:0] wdata;   logic [3:0] wstrb;  logic wlast, wvalid, wready;
    logic [1:0]  bresp;   logic bvalid, bready;
    logic [31:0] araddr;  logic [7:0] arlen;  logic arvalid, arready;
    logic [31:0] rdata;   logic [1:0] rresp;  logic rlast, rvalid, rready;

`ifndef NO_SVA
    a_aw_hold: assert property (@(posedge clk) disable iff (!rst_n)
        awvalid && !awready |=> awvalid && $stable(awaddr) && $stable(awlen));
    a_w_hold:  assert property (@(posedge clk) disable iff (!rst_n)
        wvalid && !wready |=> wvalid && $stable(wdata) && $stable(wstrb) && $stable(wlast));
    a_b_hold:  assert property (@(posedge clk) disable iff (!rst_n)
        bvalid && !bready |=> bvalid && $stable(bresp));
    a_ar_hold: assert property (@(posedge clk) disable iff (!rst_n)
        arvalid && !arready |=> arvalid && $stable(araddr) && $stable(arlen));
    a_r_hold:  assert property (@(posedge clk) disable iff (!rst_n)
        rvalid && !rready |=> rvalid && $stable(rdata) && $stable(rresp) && $stable(rlast));
`endif
endinterface
