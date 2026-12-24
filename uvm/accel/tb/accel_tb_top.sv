`timescale 1ns/1ps
// =============================================================================
// accel_tb_top : top cua moi truong UVM accelerator. DUT = axi_accel (S3).
// =============================================================================
module accel_tb_top;
    import uvm_pkg::*;
    import accel_pkg::*;

    logic clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    axil_if axil (clk, rst_n);
    axis_if sin  (clk, rst_n);
    axis_if sout (clk, rst_n);
    assign sin.allow_drop  = 1'b0;
    assign sout.allow_drop = 1'b0;

    axi_accel dut (
        .clk(clk), .rst_n(rst_n),
        .s_awaddr(axil.awaddr), .s_awvalid(axil.awvalid), .s_awready(axil.awready),
        .s_wdata(axil.wdata), .s_wstrb(axil.wstrb), .s_wvalid(axil.wvalid), .s_wready(axil.wready),
        .s_bresp(axil.bresp), .s_bvalid(axil.bvalid), .s_bready(axil.bready),
        .s_araddr(axil.araddr), .s_arvalid(axil.arvalid), .s_arready(axil.arready),
        .s_rdata(axil.rdata), .s_rresp(axil.rresp), .s_rvalid(axil.rvalid), .s_rready(axil.rready),
        .s_axis_tdata(sin.tdata), .s_axis_tvalid(sin.tvalid), .s_axis_tready(sin.tready),
        .m_axis_tdata(sout.tdata), .m_axis_tvalid(sout.tvalid), .m_axis_tready(sout.tready),
        .done_o());

    initial begin
        uvm_config_db #(virtual axil_if)::set(null, "uvm_test_top.env.axil", "vif", axil);
        uvm_config_db #(virtual axis_if)::set(null, "uvm_test_top.env.sin",  "vif", sin);
        uvm_config_db #(virtual axis_if)::set(null, "uvm_test_top.env.sout", "vif", sout);
        repeat (5) @(posedge clk);
        rst_n = 1;
    end

    initial run_test();
endmodule
