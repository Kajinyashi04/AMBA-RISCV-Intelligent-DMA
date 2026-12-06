`timescale 1ns/1ps
// Buoc 3: test interconnect 2x4 voi 2 master gia lap, RAM o S0 va S2, stub o S1, S3
module tb_interconnect;
    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    wire [31:0] m0_awaddr, m0_wdata, m0_araddr, m0_rdata;
    wire [3:0]  m0_wstrb;
    wire [1:0]  m0_bresp, m0_rresp;
    wire m0_awvalid, m0_awready, m0_wvalid, m0_wready, m0_bvalid, m0_bready, m0_arvalid, m0_arready, m0_rvalid, m0_rready;
    wire [31:0] m1_awaddr, m1_wdata, m1_araddr, m1_rdata;
    wire [3:0]  m1_wstrb;
    wire [1:0]  m1_bresp, m1_rresp;
    wire m1_awvalid, m1_awready, m1_wvalid, m1_wready, m1_bvalid, m1_bready, m1_arvalid, m1_arready, m1_rvalid, m1_rready;
    wire [31:0] s0_awaddr, s0_wdata, s0_araddr, s0_rdata;
    wire [3:0]  s0_wstrb;
    wire [1:0]  s0_bresp, s0_rresp;
    wire s0_awvalid, s0_awready, s0_wvalid, s0_wready, s0_bvalid, s0_bready, s0_arvalid, s0_arready, s0_rvalid, s0_rready;
    wire [31:0] s1_awaddr, s1_wdata, s1_araddr, s1_rdata;
    wire [3:0]  s1_wstrb;
    wire [1:0]  s1_bresp, s1_rresp;
    wire s1_awvalid, s1_awready, s1_wvalid, s1_wready, s1_bvalid, s1_bready, s1_arvalid, s1_arready, s1_rvalid, s1_rready;
    wire [31:0] s2_awaddr, s2_wdata, s2_araddr, s2_rdata;
    wire [3:0]  s2_wstrb;
    wire [1:0]  s2_bresp, s2_rresp;
    wire s2_awvalid, s2_awready, s2_wvalid, s2_wready, s2_bvalid, s2_bready, s2_arvalid, s2_arready, s2_rvalid, s2_rready;
    wire [31:0] s3_awaddr, s3_wdata, s3_araddr, s3_rdata;
    wire [3:0]  s3_wstrb;
    wire [1:0]  s3_bresp, s3_rresp;
    wire s3_awvalid, s3_awready, s3_wvalid, s3_wready, s3_bvalid, s3_bready, s3_arvalid, s3_arready, s3_rvalid, s3_rready;

    reg m1_hiprio = 1'b0;
    axi_lite_interconnect dut (.clk(clk), .rst_n(rst_n), .m1_hiprio(m1_hiprio), .m0_awaddr(m0_awaddr), .m0_awvalid(m0_awvalid), .m0_awready(m0_awready), .m0_wdata(m0_wdata), .m0_wstrb(m0_wstrb), .m0_wvalid(m0_wvalid), .m0_wready(m0_wready), .m0_bresp(m0_bresp), .m0_bvalid(m0_bvalid), .m0_bready(m0_bready), .m0_araddr(m0_araddr), .m0_arvalid(m0_arvalid), .m0_arready(m0_arready), .m0_rdata(m0_rdata), .m0_rresp(m0_rresp), .m0_rvalid(m0_rvalid), .m0_rready(m0_rready), .m1_awaddr(m1_awaddr), .m1_awvalid(m1_awvalid), .m1_awready(m1_awready), .m1_wdata(m1_wdata), .m1_wstrb(m1_wstrb), .m1_wvalid(m1_wvalid), .m1_wready(m1_wready), .m1_bresp(m1_bresp), .m1_bvalid(m1_bvalid), .m1_bready(m1_bready), .m1_araddr(m1_araddr), .m1_arvalid(m1_arvalid), .m1_arready(m1_arready), .m1_rdata(m1_rdata), .m1_rresp(m1_rresp), .m1_rvalid(m1_rvalid), .m1_rready(m1_rready), .s0_awaddr(s0_awaddr), .s0_awvalid(s0_awvalid), .s0_awready(s0_awready), .s0_wdata(s0_wdata), .s0_wstrb(s0_wstrb), .s0_wvalid(s0_wvalid), .s0_wready(s0_wready), .s0_bresp(s0_bresp), .s0_bvalid(s0_bvalid), .s0_bready(s0_bready), .s0_araddr(s0_araddr), .s0_arvalid(s0_arvalid), .s0_arready(s0_arready), .s0_rdata(s0_rdata), .s0_rresp(s0_rresp), .s0_rvalid(s0_rvalid), .s0_rready(s0_rready), .s1_awaddr(s1_awaddr), .s1_awvalid(s1_awvalid), .s1_awready(s1_awready), .s1_wdata(s1_wdata), .s1_wstrb(s1_wstrb), .s1_wvalid(s1_wvalid), .s1_wready(s1_wready), .s1_bresp(s1_bresp), .s1_bvalid(s1_bvalid), .s1_bready(s1_bready), .s1_araddr(s1_araddr), .s1_arvalid(s1_arvalid), .s1_arready(s1_arready), .s1_rdata(s1_rdata), .s1_rresp(s1_rresp), .s1_rvalid(s1_rvalid), .s1_rready(s1_rready), .s2_awaddr(s2_awaddr), .s2_awvalid(s2_awvalid), .s2_awready(s2_awready), .s2_wdata(s2_wdata), .s2_wstrb(s2_wstrb), .s2_wvalid(s2_wvalid), .s2_wready(s2_wready), .s2_bresp(s2_bresp), .s2_bvalid(s2_bvalid), .s2_bready(s2_bready), .s2_araddr(s2_araddr), .s2_arvalid(s2_arvalid), .s2_arready(s2_arready), .s2_rdata(s2_rdata), .s2_rresp(s2_rresp), .s2_rvalid(s2_rvalid), .s2_rready(s2_rready), .s3_awaddr(s3_awaddr), .s3_awvalid(s3_awvalid), .s3_awready(s3_awready), .s3_wdata(s3_wdata), .s3_wstrb(s3_wstrb), .s3_wvalid(s3_wvalid), .s3_wready(s3_wready), .s3_bresp(s3_bresp), .s3_bvalid(s3_bvalid), .s3_bready(s3_bready), .s3_araddr(s3_araddr), .s3_arvalid(s3_arvalid), .s3_arready(s3_arready), .s3_rdata(s3_rdata), .s3_rresp(s3_rresp), .s3_rvalid(s3_rvalid), .s3_rready(s3_rready));

    axi_ram_slave   #(.MEM_WORDS(1024), .AW_BITS(10)) ram0 (.clk(clk), .rst_n(rst_n), .s_awaddr(s0_awaddr), .s_awvalid(s0_awvalid), .s_awready(s0_awready), .s_wdata(s0_wdata), .s_wstrb(s0_wstrb), .s_wvalid(s0_wvalid), .s_wready(s0_wready), .s_bresp(s0_bresp), .s_bvalid(s0_bvalid), .s_bready(s0_bready), .s_araddr(s0_araddr), .s_arvalid(s0_arvalid), .s_arready(s0_arready), .s_rdata(s0_rdata), .s_rresp(s0_rresp), .s_rvalid(s0_rvalid), .s_rready(s0_rready));
    axi_timer_slave #(.COUNTER_EN(0))                 stub1 (.clk(clk), .rst_n(rst_n), .s_awaddr(s1_awaddr), .s_awvalid(s1_awvalid), .s_awready(s1_awready), .s_wdata(s1_wdata), .s_wstrb(s1_wstrb), .s_wvalid(s1_wvalid), .s_wready(s1_wready), .s_bresp(s1_bresp), .s_bvalid(s1_bvalid), .s_bready(s1_bready), .s_araddr(s1_araddr), .s_arvalid(s1_arvalid), .s_arready(s1_arready), .s_rdata(s1_rdata), .s_rresp(s1_rresp), .s_rvalid(s1_rvalid), .s_rready(s1_rready));
    axi_ram_slave   #(.MEM_WORDS(1024), .AW_BITS(10)) ram2 (.clk(clk), .rst_n(rst_n), .s_awaddr(s2_awaddr), .s_awvalid(s2_awvalid), .s_awready(s2_awready), .s_wdata(s2_wdata), .s_wstrb(s2_wstrb), .s_wvalid(s2_wvalid), .s_wready(s2_wready), .s_bresp(s2_bresp), .s_bvalid(s2_bvalid), .s_bready(s2_bready), .s_araddr(s2_araddr), .s_arvalid(s2_arvalid), .s_arready(s2_arready), .s_rdata(s2_rdata), .s_rresp(s2_rresp), .s_rvalid(s2_rvalid), .s_rready(s2_rready));
    axi_timer_slave #(.COUNTER_EN(0))                 stub3 (.clk(clk), .rst_n(rst_n), .s_awaddr(s3_awaddr), .s_awvalid(s3_awvalid), .s_awready(s3_awready), .s_wdata(s3_wdata), .s_wstrb(s3_wstrb), .s_wvalid(s3_wvalid), .s_wready(s3_wready), .s_bresp(s3_bresp), .s_bvalid(s3_bvalid), .s_bready(s3_bready), .s_araddr(s3_araddr), .s_arvalid(s3_arvalid), .s_arready(s3_arready), .s_rdata(s3_rdata), .s_rresp(s3_rresp), .s_rvalid(s3_rvalid), .s_rready(s3_rready));

    axi_lite_master_bfm bfm0 (.clk(clk), .awaddr(m0_awaddr), .awvalid(m0_awvalid), .awready(m0_awready), .wdata(m0_wdata), .wstrb(m0_wstrb), .wvalid(m0_wvalid), .wready(m0_wready), .bresp(m0_bresp), .bvalid(m0_bvalid), .bready(m0_bready), .araddr(m0_araddr), .arvalid(m0_arvalid), .arready(m0_arready), .rdata(m0_rdata), .rresp(m0_rresp), .rvalid(m0_rvalid), .rready(m0_rready));
    axi_lite_master_bfm bfm1 (.clk(clk), .awaddr(m1_awaddr), .awvalid(m1_awvalid), .awready(m1_awready), .wdata(m1_wdata), .wstrb(m1_wstrb), .wvalid(m1_wvalid), .wready(m1_wready), .bresp(m1_bresp), .bvalid(m1_bvalid), .bready(m1_bready), .araddr(m1_araddr), .arvalid(m1_arvalid), .arready(m1_arready), .rdata(m1_rdata), .rresp(m1_rresp), .rvalid(m1_rvalid), .rready(m1_rready));

    axi_lite_checker #(.NAME("m0")) chk_m0 (.clk(clk), .rst_n(rst_n), .awaddr(m0_awaddr), .awvalid(m0_awvalid), .awready(m0_awready), .wdata(m0_wdata), .wstrb(m0_wstrb), .wvalid(m0_wvalid), .wready(m0_wready), .bresp(m0_bresp), .bvalid(m0_bvalid), .bready(m0_bready), .araddr(m0_araddr), .arvalid(m0_arvalid), .arready(m0_arready), .rdata(m0_rdata), .rresp(m0_rresp), .rvalid(m0_rvalid), .rready(m0_rready));
    axi_lite_checker #(.NAME("m1")) chk_m1 (.clk(clk), .rst_n(rst_n), .awaddr(m1_awaddr), .awvalid(m1_awvalid), .awready(m1_awready), .wdata(m1_wdata), .wstrb(m1_wstrb), .wvalid(m1_wvalid), .wready(m1_wready), .bresp(m1_bresp), .bvalid(m1_bvalid), .bready(m1_bready), .araddr(m1_araddr), .arvalid(m1_arvalid), .arready(m1_arready), .rdata(m1_rdata), .rresp(m1_rresp), .rvalid(m1_rvalid), .rready(m1_rready));
    axi_lite_checker #(.NAME("s0")) chk_s0 (.clk(clk), .rst_n(rst_n), .awaddr(s0_awaddr), .awvalid(s0_awvalid), .awready(s0_awready), .wdata(s0_wdata), .wstrb(s0_wstrb), .wvalid(s0_wvalid), .wready(s0_wready), .bresp(s0_bresp), .bvalid(s0_bvalid), .bready(s0_bready), .araddr(s0_araddr), .arvalid(s0_arvalid), .arready(s0_arready), .rdata(s0_rdata), .rresp(s0_rresp), .rvalid(s0_rvalid), .rready(s0_rready));
    axi_lite_checker #(.NAME("s2")) chk_s2 (.clk(clk), .rst_n(rst_n), .awaddr(s2_awaddr), .awvalid(s2_awvalid), .awready(s2_awready), .wdata(s2_wdata), .wstrb(s2_wstrb), .wvalid(s2_wvalid), .wready(s2_wready), .bresp(s2_bresp), .bvalid(s2_bvalid), .bready(s2_bready), .araddr(s2_araddr), .arvalid(s2_arvalid), .arready(s2_arready), .rdata(s2_rdata), .rresp(s2_rresp), .rvalid(s2_rvalid), .rready(s2_rready));

    integer npass = 0, nfail = 0, i;
    integer err0 = 0, err1 = 0;
    reg [31:0] d0, d1; reg [1:0] r0, r1;

    task check(input integer id, input [8*44-1:0] name, input ok);
        begin
            if (ok) begin npass = npass + 1; $display("  I%0d  %-42s PASS", id, name); end
            else    begin nfail = nfail + 1; $display("  I%0d  %-42s FAIL", id, name); end
        end
    endtask

    task rnd(input integer m);
        begin
            if (m == 0) begin bfm0.aw_dly = $urandom_range(0,2); bfm0.w_dly = $urandom_range(0,2);
                              bfm0.b_dly = $urandom_range(0,3);  bfm0.r_dly = $urandom_range(0,3); end
            else        begin bfm1.aw_dly = $urandom_range(0,2); bfm1.w_dly = $urandom_range(0,2);
                              bfm1.b_dly = $urandom_range(0,3);  bfm1.r_dly = $urandom_range(0,3); end
        end
    endtask

    task zero_dly;
        begin
            bfm0.aw_dly = 0; bfm0.w_dly = 0; bfm0.b_dly = 0; bfm0.r_dly = 0;
            bfm1.aw_dly = 0; bfm1.w_dly = 0; bfm1.b_dly = 0; bfm1.r_dly = 0;
        end
    endtask

    // Ghi lai thu tu cap grant khi ca hai master cung xin bus
    integer both_cnt = 0, same_twice = 0, m0_wins = 0;
    reg     prev_g, have_prev = 0, track = 0;
    always @(posedge clk) if (track && dut.state == 2'd0 && dut.req0 && dut.req1) begin
        if (have_prev && dut.pick == prev_g) same_twice = same_twice + 1;
        if (dut.pick == 1'b0) m0_wins = m0_wins + 1;
        prev_g = dut.pick; have_prev = 1; both_cnt = both_cnt + 1;
    end

    initial begin
        repeat (3) @(posedge clk); rst_n = 1; @(posedge clk);

        // I1: hai master chay song song, 100 lan ghi roi doc moi ben, do tre ngau nhien
        fork
            for (i = 0; i < 100; i = i + 1) begin : m0loop
                integer k; k = i;
                rnd(0); bfm0.write(32'h0000_0400 + 4*k, 32'hA000_0000 + k, 4'hF, r0);
                rnd(0); bfm0.read (32'h0000_0400 + 4*k, d0, r0);
                if (d0 !== 32'hA000_0000 + k || r0 !== 2'b00) err0 = err0 + 1;
            end
            begin : m1loop
                integer j;
                for (j = 0; j < 100; j = j + 1) begin
                    rnd(1); bfm1.write(32'h5000_0000 + 4*j, 32'hB000_0000 + j, 4'hF, r1);
                    rnd(1); bfm1.read (32'h5000_0000 + 4*j, d1, r1);
                    if (d1 !== 32'hB000_0000 + j || r1 !== 2'b00) err1 = err1 + 1;
                end
            end
        join
        check(1, "M0 + M1 song song, 2 x 100 ghi/doc", err0 == 0 && err1 == 0);

        // I2: ca hai lien tuc xin bus -> grant phai luan phien
        zero_dly; track = 1;
        fork
            begin : a integer j; for (j = 0; j < 20; j = j + 1) bfm0.read(32'h0000_0400, d0, r0); end
            begin : b integer j; for (j = 0; j < 20; j = j + 1) bfm1.read(32'h5000_0000, d1, r1); end
        join
        track = 0;
        check(2, "Round-robin: grant luan phien M0/M1", both_cnt >= 20 && same_twice == 0);

        // I3: dia chi khong ton tai -> DECERR, bus khong treo
        bfm0.write(32'h7000_0000, 32'h1234, 4'hF, r0);
        bfm0.read (32'h7000_0000, d0, r1);
        bfm0.read (32'h0000_0400, d1, r0);   // transaction binh thuong sau do
        check(3, "0x7000_0000 tra DECERR, bus van chay", r0 === 2'b00 && r1 === 2'b11 && d0 === 32'h0 && d1 === 32'hA000_0000);

        // I4: mot master bat awvalid va arvalid cung luc -> ghi truoc, doc sau
        fork
            bfm1.write(32'h5000_0010, 32'hFEED_0001, 4'hF, r1);
            bfm1.read (32'h5000_0010, d1, r0);
        join
        check(4, "awvalid + arvalid cung luc: ghi truoc", d1 === 32'hFEED_0001 && r0 === 2'b00);

        // I5: khong vi pham quy tac AXI tren port nao (do tre ngau nhien o I1)
        check(5, "Checker: 0 vi pham tren M0, M1, S0, S2",
              chk_m0.errors == 0 && chk_m1.errors == 0 && chk_s0.errors == 0 && chk_s2.errors == 0);

        // I6: m1_hiprio = 1 -> M1 thang moi lan tranh chap, M0 van xong (dung luc M1 nghi)
        zero_dly; both_cnt = 0; m0_wins = 0; have_prev = 0; m1_hiprio = 1'b1; track = 1;
        fork
            begin : c integer j; for (j = 0; j < 20; j = j + 1) bfm0.read(32'h0000_0400, d0, r0); end
            begin : d integer j; for (j = 0; j < 40; j = j + 1) bfm1.read(32'h5000_0000, d1, r1); end
        join
        track = 0; m1_hiprio = 1'b0;
        check(6, "m1_hiprio: M1 thang moi tranh chap", both_cnt >= 10 && m0_wins == 0 && d0 === 32'hA000_0000);

        $display("== Tong: %0d PASS / %0d FAIL ==", npass, nfail);
        $finish;
    end

    initial begin #2000000; $display("!! TIMEOUT (bus treo?)"); $finish; end
endmodule
