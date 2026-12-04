`timescale 1ns/1ps
// =============================================================================
// tb_axi_accel : test vo thanh ghi S3 + loi accelerator (A4)
//   X1  DATA_IN / DATA_OUT khi ranh -> SLVERR, bus khong treo
//   X2  PIO: conv qua DATA_IN / DATA_OUT, so khop golden model
//   X3  STATUS = DONE, bo dem CYC_* hop ly
//   X4  Ghi CTRL / SHAPE khi dang ban bi bo qua
//   X5  Stream (che do DMA): conv qua s_axis / m_axis co back-pressure
//   X6  Checker AXI: 0 vi pham tren S3
//   +DIR=<thu muc vector> (mac dinh build/vec/x)
// =============================================================================
module tb_axi_accel;
    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    wire [31:0] awaddr, wdata, araddr, rdata;
    wire [3:0]  wstrb;
    wire [1:0]  bresp, rresp;
    wire awvalid, awready, wvalid, wready, bvalid, bready, arvalid, arready, rvalid, rready;

    reg  [31:0] sx_tdata;  reg sx_tvalid = 0;  wire sx_tready;
    wire [31:0] mx_tdata;  wire mx_tvalid;     reg mx_tready = 0;
    wire        done_o;

    axi_accel dut (
        .clk(clk), .rst_n(rst_n),
        .s_awaddr(awaddr), .s_awvalid(awvalid), .s_awready(awready),
        .s_wdata(wdata), .s_wstrb(wstrb), .s_wvalid(wvalid), .s_wready(wready),
        .s_bresp(bresp), .s_bvalid(bvalid), .s_bready(bready),
        .s_araddr(araddr), .s_arvalid(arvalid), .s_arready(arready),
        .s_rdata(rdata), .s_rresp(rresp), .s_rvalid(rvalid), .s_rready(rready),
        .s_axis_tdata(sx_tdata), .s_axis_tvalid(sx_tvalid), .s_axis_tready(sx_tready),
        .m_axis_tdata(mx_tdata), .m_axis_tvalid(mx_tvalid), .m_axis_tready(mx_tready),
        .done_o(done_o));

    axi_lite_master_bfm bfm (
        .clk(clk), .awaddr(awaddr), .awvalid(awvalid), .awready(awready),
        .wdata(wdata), .wstrb(wstrb), .wvalid(wvalid), .wready(wready),
        .bresp(bresp), .bvalid(bvalid), .bready(bready),
        .araddr(araddr), .arvalid(arvalid), .arready(arready),
        .rdata(rdata), .rresp(rresp), .rvalid(rvalid), .rready(rready));

    axi_lite_checker #(.NAME("S3")) chk (
        .clk(clk), .rst_n(rst_n),
        .awaddr(awaddr), .awvalid(awvalid), .awready(awready),
        .wdata(wdata), .wstrb(wstrb), .wvalid(wvalid), .wready(wready),
        .bresp(bresp), .bvalid(bvalid), .bready(bready),
        .araddr(araddr), .arvalid(arvalid), .arready(arready),
        .rdata(rdata), .rresp(rresp), .rvalid(rvalid), .rready(rready));

    localparam A = 32'h6000_0000;
    localparam CTRL = A + 32'h00, STATUS = A + 32'h04, SHAPE = A + 32'h08, DIN = A + 32'h10,
               DOUT = A + 32'h14, FIFO = A + 32'h18, CYC_C = A + 32'h20, CYC_W = A + 32'h24,
               CYC_S = A + 32'h28, CYC_T = A + 32'h2C;

    reg [31:0] sin  [0:17000];
    reg [31:0] sexp [0:16400];
    integer h, w, pd, rl, nin, nout, fd, rc, i, nerr, seed;
    reg [31:0] d, d2; reg [1:0] r, r2, r3;
    reg [8*256-1:0] dir;
    integer npass = 0, nfail = 0;

    task check(input integer id, input [8*48-1:0] name, input ok);
        begin
            if (ok) begin npass = npass + 1; $display("  X%0d  %-46s PASS", id, name); end
            else    begin nfail = nfail + 1; $display("  X%0d  %-46s FAIL", id, name); end
        end
    endtask

    // Stream TB (chi dung o X5)
    integer i_in, i_out, s_err, s_on = 0;
    always @(posedge clk) if (rst_n && s_on) begin
        if (sx_tvalid && sx_tready) i_in = i_in + 1;
        if (!(sx_tvalid && !sx_tready)) begin
            if (i_in < nin && (($random(seed) & 32'h7FFFFFFF) % 100) < 70) begin
                sx_tvalid <= 1; sx_tdata <= sin[i_in];
            end else sx_tvalid <= 0;
        end
        if (mx_tvalid && mx_tready) begin
            if (i_out >= nout || mx_tdata !== sexp[i_out]) s_err = s_err + 1;
            i_out = i_out + 1;
        end
        mx_tready <= (($random(seed) & 32'h7FFFFFFF) % 100) < 40;
    end

    reg [31:0] ctrl_go;
    integer t0, tpio;

    initial begin
        if (!$value$plusargs("DIR=%s", dir)) dir = "build/vec/x";
        fd = $fopen({dir, "/cfg.txt"}, "r");
        if (fd == 0) begin $display("!! khong mo duoc %0s/cfg.txt", dir); $finish; end
        rc = $fscanf(fd, "%d %d %d %d %d %d", h, w, pd, rl, nin, nout);
        $fclose(fd);
        $readmemh({dir, "/in.hex"}, sin);
        $readmemh({dir, "/exp.hex"}, sexp);
        seed = 5;
        bfm.aw_dly = 0; bfm.w_dly = 0; bfm.b_dly = 0; bfm.r_dly = 0;
        repeat (3) @(posedge clk); rst_n = 1; @(posedge clk);

        // ---- X1 ----
        bfm.write(DIN, 32'h1234, 4'hF, r);
        bfm.read(DOUT, d, r2);
        bfm.read(STATUS, d2, r3);
        check(1, "DATA_IN/DATA_OUT khi ranh -> SLVERR", r == 2'b10 && r2 == 2'b10 && r3 == 2'b00 && d2 == 0);

        // ---- X2: PIO ----
        bfm.write(SHAPE, {17'd0, w[6:0], 1'b0, h[6:0]}, 4'hF, r);
        ctrl_go = 32'h3 | (pd << 2) | (rl << 3);
        bfm.write(CTRL, ctrl_go, 4'hF, r);
        t0 = $time;
        nerr = 0;
        for (i = 0; i < nin; i = i + 1) begin
            bfm.write(DIN, sin[i], 4'hF, r);
            if (r != 2'b00) nerr = nerr + 1;
            if (i == 10) begin                       // X4: doi cau hinh giua chung
                bfm.write(SHAPE, 32'h0000_0505, 4'hF, r);
                bfm.write(CTRL, 32'h1, 4'hF, r);
            end
        end
        for (i = 0; i < nout; i = i + 1) begin
            bfm.read(DOUT, d, r);
            if (d !== sexp[i] || r != 2'b00) begin
                nerr = nerr + 1;
                if (nerr < 5) $display("!! PIO word %0d = %h, mong %h (resp %b)", i, d, sexp[i], r);
            end
        end
        tpio = ($time - t0) / 10;
        check(2, "PIO: conv khop golden model tung word", nerr == 0);

        bfm.read(STATUS, d, r);
        bfm.read(CYC_C, d2, r);
        check(3, "STATUS = DONE, CYC_COMPUTE = Hout*Wout*9", d[1:0] == 2'b10 &&
              d2 == (pd ? h * w : (h - 2) * (w - 2)) * 9);
        bfm.read(SHAPE, d, r);
        bfm.read(CTRL, d2, r);
        check(4, "Ghi CTRL/SHAPE khi ban bi bo qua", d == {17'd0, w[6:0], 1'b0, h[6:0]} &&
              d2 == (ctrl_go & 32'hE));

        // ---- X5: stream ----
        i_in = 0; i_out = 0; s_err = 0;
        bfm.write(CTRL, (ctrl_go & ~32'h2), 4'hF, r);       // START, SRC_PIO = 0
        s_on = 1;
        bfm.read(STATUS, d, r);
        while (d[1] == 1'b0) bfm.read(STATUS, d, r);         // polling nhu firmware
        repeat (20) @(posedge clk);
        s_on = 0;
        bfm.read(CYC_T, d, r); bfm.read(CYC_S, d2, r);
        $display("       stream: %0d word vao, %0d ra, CYC_TOTAL = %0d, CYC_STALL_OUT = %0d", i_in, i_out, d, d2);
        check(5, "Stream: conv khop golden, back-pressure 60%", s_err == 0 && i_in == nin && i_out == nout);

        check(6, "Checker AXI: 0 vi pham tren S3", chk.errors == 0);
        $display("       PIO mat %0d cycle tu START toi word ra cuoi (BFM, khong co CPU)", tpio);
        $display("== Tong: %0d PASS / %0d FAIL ==", npass, nfail);
        $finish;
    end
    initial begin #50000000; $display("!! TIMEOUT"); $finish; end
endmodule
