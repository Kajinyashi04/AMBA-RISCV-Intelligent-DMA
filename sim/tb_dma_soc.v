`timescale 1ns/1ps
// Test DMA tren soc_top: firmware sw_test/dma/dma_test.hex chay tren core,
// lap trinh DMA qua bus. Ket qua tai 0xC00, so cycle tai 0xC40.
module tb_dma_soc;
    reg clk = 0, rst_n = 0;
    wire bus_err, debug_done;
    soc_top uut (.clk(clk), .rst_n(rst_n), .bus_err(bus_err), .debug_done(debug_done));
    always #5 clk = ~clk;
    // Checker AXI4 tren cong DMA (M1) va RAM (S0) trong luc firmware chay that
    axi4_checker #(.NAME("soc-m1")) chk_m1 (.clk(clk), .rst_n(rst_n), .awaddr(uut.m1_awaddr), .awlen(uut.m1_awlen), .awvalid(uut.m1_awvalid), .awready(uut.m1_awready), .wdata(uut.m1_wdata), .wstrb(uut.m1_wstrb), .wlast(uut.m1_wlast), .wvalid(uut.m1_wvalid), .wready(uut.m1_wready), .bresp(uut.m1_bresp), .bvalid(uut.m1_bvalid), .bready(uut.m1_bready), .araddr(uut.m1_araddr), .arlen(uut.m1_arlen), .arvalid(uut.m1_arvalid), .arready(uut.m1_arready), .rdata(uut.m1_rdata), .rresp(uut.m1_rresp), .rlast(uut.m1_rlast), .rvalid(uut.m1_rvalid), .rready(uut.m1_rready));
    axi4_checker #(.NAME("soc-s0")) chk_s0 (.clk(clk), .rst_n(rst_n), .awaddr(uut.s0_awaddr), .awlen(uut.s0_awlen), .awvalid(uut.s0_awvalid), .awready(uut.s0_awready), .wdata(uut.s0_wdata), .wstrb(uut.s0_wstrb), .wlast(uut.s0_wlast), .wvalid(uut.s0_wvalid), .wready(uut.s0_wready), .bresp(uut.s0_bresp), .bvalid(uut.s0_bvalid), .bready(uut.s0_bready), .araddr(uut.s0_araddr), .arlen(uut.s0_arlen), .arvalid(uut.s0_arvalid), .arready(uut.s0_arready), .rdata(uut.s0_rdata), .rresp(uut.s0_rresp), .rlast(uut.s0_rlast), .rvalid(uut.s0_rvalid), .rready(uut.s0_rready));

    localparam RES = 32'hC00 >> 2, PERF = 32'hC40 >> 2, DONE = 32'hCFC >> 2;
    reg [8*40-1:0] name [0:6];
    integer i, npass, nfail, cyc;

    initial begin
        name[0] = "CPU copy 64 word";            name[1] = "DMA memcpy 64 word";
        name[2] = "DMA threshold 64 word";       name[3] = "DMA stream qua accelerator";
        name[4] = "DMA dia chi sai -> ERR";      name[5] = "CTRL doc kieu cu = 2";
        name[6] = "RAM 128 KB: DMA ghi nua tren";
        for (i = 0; i < 32768; i = i + 1) uut.u_ram.mem[i] = 32'h0;
        $readmemh("sw_test/dma/dma_test.hex", uut.u_ram.mem);
        #20 rst_n = 1;
        cyc = 0;
        while (uut.u_ram.mem[DONE] !== 32'h00C0FFEE && cyc < 300000) begin @(posedge clk); cyc = cyc + 1; end
        if (cyc >= 300000) $display("!! TIMEOUT sau %0d cycle", cyc);
        else               $display("Chay xong sau %0d cycle", cyc);
        npass = 0; nfail = 0;
        for (i = 0; i < 7; i = i + 1)
            if (uut.u_ram.mem[RES + i] == 1) begin npass = npass + 1; $display("  S%0d  %-30s PASS", i, name[i]); end
            else begin nfail = nfail + 1; $display("  S%0d  %-30s FAIL (%0d)", i, name[i], uut.u_ram.mem[RES + i]); end
        $display("  So cycle cho %0d word: CPU copy = %0d | DMA nhin tu CPU = %0d | DMA tu dem = %0d",
                 uut.u_ram.mem[PERF + 3], uut.u_ram.mem[PERF + 0], uut.u_ram.mem[PERF + 1], uut.u_ram.mem[PERF + 2]);
        // bus_err = 1 la dung o day: S4 co tinh truy cap dia chi sai qua DMA (M1),
        // nhung bus_err chi theo doi CPU (M0) nen phai van = 0
        $display("  AXI4 checker: M1 (DMA) %0d loi, %0d burst | S0 (RAM) %0d loi", chk_m1.errors, chk_m1.bursts, chk_s0.errors);
        if (chk_m1.errors != 0 || chk_s0.errors != 0) nfail = nfail + 1;
        $display("== Tong: %0d PASS / %0d FAIL, bus_err (CPU) = %0d ==", npass, nfail, bus_err);
        $finish;
    end
endmodule
