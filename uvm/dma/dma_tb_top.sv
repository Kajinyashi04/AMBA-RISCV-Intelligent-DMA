`timescale 1ns/1ps
// =============================================================================
// dma_tb_top : top cua moi truong UVM DMA. DUT = axi_dma, dung rieng (khong qua
// interconnect): cong master noi thang vao bo nho UVM (axi4_slave_agent).
// =============================================================================
module dma_tb_top;
    import uvm_pkg::*;
    import dma_pkg::*;

    logic clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    axil_if     axil (clk, rst_n);
    axi4_if     mem  (clk, rst_n);
    axis_if     sin  (clk, rst_n);     // TB -> DMA s_axis
    axis_if     sout (clk, rst_n);     // DMA m_axis -> TB
    dma_side_if side (clk, rst_n);

    // Khi DMA dung vi SLVERR (che do stream), no ha m_axis_tvalid ngay ca khi word
    // dang treo chua duoc nhan (xem uvm/README.md). Luc do done_o = 1, nen chi
    // cho phep bo tvalid khi done_o = 1; trong luc chay binh thuong van kiem tra.
    // Phia s_axis, TB cung bo phan goi con lai (flush) sau khi DMA dung.
    assign sin.allow_drop  = side.done;
    assign sout.allow_drop = side.done;

    axi_dma dut (
        .clk(clk), .rst_n(rst_n),
        .s_awaddr(axil.awaddr), .s_awvalid(axil.awvalid), .s_awready(axil.awready),
        .s_wdata(axil.wdata), .s_wstrb(axil.wstrb), .s_wvalid(axil.wvalid), .s_wready(axil.wready),
        .s_bresp(axil.bresp), .s_bvalid(axil.bvalid), .s_bready(axil.bready),
        .s_araddr(axil.araddr), .s_arvalid(axil.arvalid), .s_arready(axil.arready),
        .s_rdata(axil.rdata), .s_rresp(axil.rresp), .s_rvalid(axil.rvalid), .s_rready(axil.rready),
        .m_awaddr(mem.awaddr), .m_awlen(mem.awlen), .m_awvalid(mem.awvalid), .m_awready(mem.awready),
        .m_wdata(mem.wdata), .m_wstrb(mem.wstrb), .m_wlast(mem.wlast), .m_wvalid(mem.wvalid), .m_wready(mem.wready),
        .m_bresp(mem.bresp), .m_bvalid(mem.bvalid), .m_bready(mem.bready),
        .m_araddr(mem.araddr), .m_arlen(mem.arlen), .m_arvalid(mem.arvalid), .m_arready(mem.arready),
        .m_rdata(mem.rdata), .m_rresp(mem.rresp), .m_rlast(mem.rlast), .m_rvalid(mem.rvalid), .m_rready(mem.rready),
        .m_axis_tdata(sout.tdata), .m_axis_tvalid(sout.tvalid), .m_axis_tready(sout.tready),
        .s_axis_tdata(sin.tdata), .s_axis_tvalid(sin.tvalid), .s_axis_tready(sin.tready),
        .hiprio_o(side.hiprio), .done_o(side.done));

    initial begin
        uvm_config_db #(virtual axil_if)::set(null, "uvm_test_top.env.axil", "vif", axil);
        uvm_config_db #(virtual axi4_if)::set(null, "uvm_test_top.env.mem",  "vif", mem);
        uvm_config_db #(virtual axis_if)::set(null, "uvm_test_top.env.sin",  "vif", sin);
        uvm_config_db #(virtual axis_if)::set(null, "uvm_test_top.env.sout", "vif", sout);
        uvm_config_db #(virtual dma_side_if)::set(null, "uvm_test_top.env.side", "vif", side);
        repeat (5) @(posedge clk);
        rst_n = 1;
    end

    initial run_test();
endmodule
