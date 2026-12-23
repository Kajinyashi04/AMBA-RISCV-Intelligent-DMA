`timescale 1ns/1ps
// =============================================================================
// axil_if : giao dien AXI4-Lite (5 kenh) cho agent UVM
//   Kem assertion giao thuc co ban (tat bang +define+NO_SVA):
//     VALID da bat thi giu cho toi READY, va dia chi / du lieu khong doi.
// =============================================================================
interface axil_if (input logic clk, input logic rst_n);
    logic [31:0] awaddr;  logic awvalid, awready;
    logic [31:0] wdata;   logic [3:0] wstrb;  logic wvalid, wready;
    logic [1:0]  bresp;   logic bvalid, bready;
    logic [31:0] araddr;  logic arvalid, arready;
    logic [31:0] rdata;   logic [1:0] rresp;  logic rvalid, rready;

`ifndef NO_SVA
    a_aw_hold: assert property (@(posedge clk) disable iff (!rst_n)
        awvalid && !awready |=> awvalid && $stable(awaddr));
    a_w_hold:  assert property (@(posedge clk) disable iff (!rst_n)
        wvalid && !wready |=> wvalid && $stable(wdata) && $stable(wstrb));
    a_b_hold:  assert property (@(posedge clk) disable iff (!rst_n)
        bvalid && !bready |=> bvalid && $stable(bresp));
    a_ar_hold: assert property (@(posedge clk) disable iff (!rst_n)
        arvalid && !arready |=> arvalid && $stable(araddr));
    a_r_hold:  assert property (@(posedge clk) disable iff (!rst_n)
        rvalid && !rready |=> rvalid && $stable(rdata) && $stable(rresp));
`endif
endinterface
