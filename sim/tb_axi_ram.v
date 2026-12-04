`timescale 1ns/1ps
// Buoc 1: test co huong cho axi_ram_slave (7 test)
module tb_axi_ram;
    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    wire [31:0] awaddr, wdata, araddr, rdata;
    wire [3:0]  wstrb;
    wire [1:0]  bresp, rresp;
    wire awvalid, awready, wvalid, wready, bvalid, bready, arvalid, arready, rvalid, rready;

    axi_ram_slave #(.MEM_WORDS(1024), .AW_BITS(10)) dut (
        .clk(clk), .rst_n(rst_n),
        .s_awaddr(awaddr), .s_awvalid(awvalid), .s_awready(awready),
        .s_wdata(wdata), .s_wstrb(wstrb), .s_wvalid(wvalid), .s_wready(wready),
        .s_bresp(bresp), .s_bvalid(bvalid), .s_bready(bready),
        .s_araddr(araddr), .s_arvalid(arvalid), .s_arready(arready),
        .s_rdata(rdata), .s_rresp(rresp), .s_rvalid(rvalid), .s_rready(rready));

    axi_lite_master_bfm bfm (
        .clk(clk), .awaddr(awaddr), .awvalid(awvalid), .awready(awready),
        .wdata(wdata), .wstrb(wstrb), .wvalid(wvalid), .wready(wready),
        .bresp(bresp), .bvalid(bvalid), .bready(bready),
        .araddr(araddr), .arvalid(arvalid), .arready(arready),
        .rdata(rdata), .rresp(rresp), .rvalid(rvalid), .rready(rready));

    axi_lite_checker #(.NAME("ram")) chk (
        .clk(clk), .rst_n(rst_n),
        .awaddr(awaddr), .awvalid(awvalid), .awready(awready),
        .wdata(wdata), .wstrb(wstrb), .wvalid(wvalid), .wready(wready),
        .bresp(bresp), .bvalid(bvalid), .bready(bready),
        .araddr(araddr), .arvalid(arvalid), .arready(arready),
        .rdata(rdata), .rresp(rresp), .rvalid(rvalid), .rready(rready));

    integer npass = 0, nfail = 0, i;
    reg [31:0] d; reg [1:0] r;

    task check(input integer id, input [8*40-1:0] name, input ok);
        begin
            if (ok) begin npass = npass + 1; $display("  R%0d  %-36s PASS", id, name); end
            else    begin nfail = nfail + 1; $display("  R%0d  %-36s FAIL", id, name); end
        end
    endtask

    task dly(input integer a, input integer w, input integer b, input integer rr);
        begin bfm.aw_dly = a; bfm.w_dly = w; bfm.b_dly = b; bfm.r_dly = rr; end
    endtask

    initial begin
        repeat (3) @(posedge clk); rst_n = 1; @(posedge clk);

        dly(0,0,0,0); bfm.write(32'h10, 32'hDEADBEEF, 4'hF, r); bfm.read(32'h10, d, r);
        check(1, "AW va W cung cycle", d === 32'hDEADBEEF && r === 2'b00);

        dly(0,3,0,0); bfm.write(32'h14, 32'h11223344, 4'hF, r); bfm.read(32'h14, d, r);
        check(2, "AW truoc, W tre 3 cycle", d === 32'h11223344);

        dly(3,0,0,0); bfm.write(32'h18, 32'h55667788, 4'hF, r); bfm.read(32'h18, d, r);
        check(3, "W truoc, AW tre 3 cycle", d === 32'h55667788);

        dly(0,0,3,0); bfm.write(32'h1C, 32'hCAFEF00D, 4'hF, r); bfm.read(32'h1C, d, r);
        check(4, "bready tre 3 cycle", d === 32'hCAFEF00D && chk.errors == 0);

        dly(0,0,0,0); bfm.write(32'h10, 32'hAAAAAAAA, 4'b0100, r); bfm.read(32'h10, d, r);
        check(5, "wstrb = 0100 chi doi byte 2", d === 32'hDEAABEEF);

        dly(0,0,0,2); bfm.read(32'h14, d, r);
        check(6, "rready tre 2 cycle", d === 32'h11223344 && chk.errors == 0);

        dly(0,0,0,0);
        for (i = 0; i < 10; i = i + 1) bfm.write(32'h100 + 4*i, 32'h1000 + i, 4'hF, r);
        d = 0;
        begin : rd10
            reg ok; ok = 1;
            for (i = 0; i < 10; i = i + 1) begin
                bfm.read(32'h100 + 4*i, d, r);
                if (d !== 32'h1000 + i) ok = 0;
            end
            check(7, "10 lan doc lien tiep", ok);
        end

        $display("== Tong: %0d PASS / %0d FAIL, loi giao thuc: %0d ==", npass, nfail, chk.errors);
        $finish;
    end

    initial begin #100000; $display("!! TIMEOUT"); $finish; end
endmodule
