`timescale 1ns/1ps
// Test don vi cho axi_dma: BFM o M0 lap trinh DMA qua S1 va doc RAM o S0,
// DMA la master M1. Cong stream noi voi mo hinh accelerator trong testbench.
module tb_axi_dma;
    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    wire [31:0] m0_awaddr, m0_wdata, m0_araddr, m0_rdata;
    wire [3:0]  m0_wstrb;
    wire [1:0]  m0_bresp, m0_rresp;
    wire m0_awvalid, m0_awready, m0_wvalid, m0_wready, m0_bvalid, m0_bready, m0_arvalid, m0_arready, m0_rvalid, m0_rready;
    wire [7:0]  m0_awlen, m0_arlen;
    wire        m0_wlast, m0_rlast;
    wire [31:0] m1_awaddr, m1_wdata, m1_araddr, m1_rdata;
    wire [3:0]  m1_wstrb;
    wire [1:0]  m1_bresp, m1_rresp;
    wire m1_awvalid, m1_awready, m1_wvalid, m1_wready, m1_bvalid, m1_bready, m1_arvalid, m1_arready, m1_rvalid, m1_rready;
    wire [7:0]  m1_awlen, m1_arlen;
    wire        m1_wlast, m1_rlast;
    wire [31:0] s0_awaddr, s0_wdata, s0_araddr, s0_rdata;
    wire [3:0]  s0_wstrb;
    wire [1:0]  s0_bresp, s0_rresp;
    wire s0_awvalid, s0_awready, s0_wvalid, s0_wready, s0_bvalid, s0_bready, s0_arvalid, s0_arready, s0_rvalid, s0_rready;
    wire [7:0]  s0_awlen, s0_arlen;
    wire        s0_wlast, s0_rlast;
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

    wire [31:0] ax_o_data, ax_i_data;
    wire        ax_o_valid, ax_o_ready, ax_i_valid, ax_i_ready, dma_done;

    wire dma_hiprio;
    axi_interconnect ic (.clk(clk), .rst_n(rst_n), .m1_hiprio(dma_hiprio), .m0_awaddr(m0_awaddr), .m0_awlen(m0_awlen), .m0_awvalid(m0_awvalid), .m0_awready(m0_awready), .m0_wdata(m0_wdata), .m0_wstrb(m0_wstrb), .m0_wlast(m0_wlast), .m0_wvalid(m0_wvalid), .m0_wready(m0_wready), .m0_bresp(m0_bresp), .m0_bvalid(m0_bvalid), .m0_bready(m0_bready), .m0_araddr(m0_araddr), .m0_arlen(m0_arlen), .m0_arvalid(m0_arvalid), .m0_arready(m0_arready), .m0_rdata(m0_rdata), .m0_rresp(m0_rresp), .m0_rlast(m0_rlast), .m0_rvalid(m0_rvalid), .m0_rready(m0_rready), .m1_awaddr(m1_awaddr), .m1_awlen(m1_awlen), .m1_awvalid(m1_awvalid), .m1_awready(m1_awready), .m1_wdata(m1_wdata), .m1_wstrb(m1_wstrb), .m1_wlast(m1_wlast), .m1_wvalid(m1_wvalid), .m1_wready(m1_wready), .m1_bresp(m1_bresp), .m1_bvalid(m1_bvalid), .m1_bready(m1_bready), .m1_araddr(m1_araddr), .m1_arlen(m1_arlen), .m1_arvalid(m1_arvalid), .m1_arready(m1_arready), .m1_rdata(m1_rdata), .m1_rresp(m1_rresp), .m1_rlast(m1_rlast), .m1_rvalid(m1_rvalid), .m1_rready(m1_rready), .s0_awaddr(s0_awaddr), .s0_awlen(s0_awlen), .s0_awvalid(s0_awvalid), .s0_awready(s0_awready), .s0_wdata(s0_wdata), .s0_wstrb(s0_wstrb), .s0_wlast(s0_wlast), .s0_wvalid(s0_wvalid), .s0_wready(s0_wready), .s0_bresp(s0_bresp), .s0_bvalid(s0_bvalid), .s0_bready(s0_bready), .s0_araddr(s0_araddr), .s0_arlen(s0_arlen), .s0_arvalid(s0_arvalid), .s0_arready(s0_arready), .s0_rdata(s0_rdata), .s0_rresp(s0_rresp), .s0_rlast(s0_rlast), .s0_rvalid(s0_rvalid), .s0_rready(s0_rready), .s1_awaddr(s1_awaddr), .s1_awvalid(s1_awvalid), .s1_awready(s1_awready), .s1_wdata(s1_wdata), .s1_wstrb(s1_wstrb), .s1_wvalid(s1_wvalid), .s1_wready(s1_wready), .s1_bresp(s1_bresp), .s1_bvalid(s1_bvalid), .s1_bready(s1_bready), .s1_araddr(s1_araddr), .s1_arvalid(s1_arvalid), .s1_arready(s1_arready), .s1_rdata(s1_rdata), .s1_rresp(s1_rresp), .s1_rvalid(s1_rvalid), .s1_rready(s1_rready), .s2_awaddr(s2_awaddr), .s2_awvalid(s2_awvalid), .s2_awready(s2_awready), .s2_wdata(s2_wdata), .s2_wstrb(s2_wstrb), .s2_wvalid(s2_wvalid), .s2_wready(s2_wready), .s2_bresp(s2_bresp), .s2_bvalid(s2_bvalid), .s2_bready(s2_bready), .s2_araddr(s2_araddr), .s2_arvalid(s2_arvalid), .s2_arready(s2_arready), .s2_rdata(s2_rdata), .s2_rresp(s2_rresp), .s2_rvalid(s2_rvalid), .s2_rready(s2_rready), .s3_awaddr(s3_awaddr), .s3_awvalid(s3_awvalid), .s3_awready(s3_awready), .s3_wdata(s3_wdata), .s3_wstrb(s3_wstrb), .s3_wvalid(s3_wvalid), .s3_wready(s3_wready), .s3_bresp(s3_bresp), .s3_bvalid(s3_bvalid), .s3_bready(s3_bready), .s3_araddr(s3_araddr), .s3_arvalid(s3_arvalid), .s3_arready(s3_arready), .s3_rdata(s3_rdata), .s3_rresp(s3_rresp), .s3_rvalid(s3_rvalid), .s3_rready(s3_rready));
    axi_ram_slave #(.MEM_WORDS(4096), .AW_BITS(12)) ram (.clk(clk), .rst_n(rst_n), .s_awaddr(s0_awaddr), .s_awlen(s0_awlen), .s_awvalid(s0_awvalid), .s_awready(s0_awready), .s_wdata(s0_wdata), .s_wstrb(s0_wstrb), .s_wlast(s0_wlast), .s_wvalid(s0_wvalid), .s_wready(s0_wready), .s_bresp(s0_bresp), .s_bvalid(s0_bvalid), .s_bready(s0_bready), .s_araddr(s0_araddr), .s_arlen(s0_arlen), .s_arvalid(s0_arvalid), .s_arready(s0_arready), .s_rdata(s0_rdata), .s_rresp(s0_rresp), .s_rlast(s0_rlast), .s_rvalid(s0_rvalid), .s_rready(s0_rready));
    axi_dma dut (.clk(clk), .rst_n(rst_n), .s_awaddr(s1_awaddr), .s_awvalid(s1_awvalid), .s_awready(s1_awready), .s_wdata(s1_wdata), .s_wstrb(s1_wstrb), .s_wvalid(s1_wvalid), .s_wready(s1_wready), .s_bresp(s1_bresp), .s_bvalid(s1_bvalid), .s_bready(s1_bready), .s_araddr(s1_araddr), .s_arvalid(s1_arvalid), .s_arready(s1_arready), .s_rdata(s1_rdata), .s_rresp(s1_rresp), .s_rvalid(s1_rvalid), .s_rready(s1_rready), .m_awaddr(m1_awaddr), .m_awlen(m1_awlen), .m_awvalid(m1_awvalid), .m_awready(m1_awready), .m_wdata(m1_wdata), .m_wstrb(m1_wstrb), .m_wlast(m1_wlast), .m_wvalid(m1_wvalid), .m_wready(m1_wready), .m_bresp(m1_bresp), .m_bvalid(m1_bvalid), .m_bready(m1_bready), .m_araddr(m1_araddr), .m_arlen(m1_arlen), .m_arvalid(m1_arvalid), .m_arready(m1_arready), .m_rdata(m1_rdata), .m_rresp(m1_rresp), .m_rlast(m1_rlast), .m_rvalid(m1_rvalid), .m_rready(m1_rready),
        .m_axis_tdata(ax_o_data), .m_axis_tvalid(ax_o_valid), .m_axis_tready(ax_o_ready),
        .s_axis_tdata(ax_i_data), .s_axis_tvalid(ax_i_valid), .s_axis_tready(ax_i_ready),
        .hiprio_o(dma_hiprio), .done_o(dma_done));
    axi_timer_slave #(.COUNTER_EN(1)) tmr  (.clk(clk), .rst_n(rst_n), .s_awaddr(s2_awaddr), .s_awvalid(s2_awvalid), .s_awready(s2_awready), .s_wdata(s2_wdata), .s_wstrb(s2_wstrb), .s_wvalid(s2_wvalid), .s_wready(s2_wready), .s_bresp(s2_bresp), .s_bvalid(s2_bvalid), .s_bready(s2_bready), .s_araddr(s2_araddr), .s_arvalid(s2_arvalid), .s_arready(s2_arready), .s_rdata(s2_rdata), .s_rresp(s2_rresp), .s_rvalid(s2_rvalid), .s_rready(s2_rready));
    axi_timer_slave #(.COUNTER_EN(0)) stub (.clk(clk), .rst_n(rst_n), .s_awaddr(s3_awaddr), .s_awvalid(s3_awvalid), .s_awready(s3_awready), .s_wdata(s3_wdata), .s_wstrb(s3_wstrb), .s_wvalid(s3_wvalid), .s_wready(s3_wready), .s_bresp(s3_bresp), .s_bvalid(s3_bvalid), .s_bready(s3_bready), .s_araddr(s3_araddr), .s_arvalid(s3_arvalid), .s_arready(s3_arready), .s_rdata(s3_rdata), .s_rresp(s3_rresp), .s_rvalid(s3_rvalid), .s_rready(s3_rready));
    axi4_master_bfm bfm0 (.clk(clk), .awaddr(m0_awaddr), .awlen(m0_awlen), .awvalid(m0_awvalid), .awready(m0_awready), .wdata(m0_wdata), .wstrb(m0_wstrb), .wlast(m0_wlast), .wvalid(m0_wvalid), .wready(m0_wready), .bresp(m0_bresp), .bvalid(m0_bvalid), .bready(m0_bready), .araddr(m0_araddr), .arlen(m0_arlen), .arvalid(m0_arvalid), .arready(m0_arready), .rdata(m0_rdata), .rresp(m0_rresp), .rlast(m0_rlast), .rvalid(m0_rvalid), .rready(m0_rready));

    axi4_checker #(.NAME("m1-dma")) chk_m1 (.clk(clk), .rst_n(rst_n), .awaddr(m1_awaddr), .awlen(m1_awlen), .awvalid(m1_awvalid), .awready(m1_awready), .wdata(m1_wdata), .wstrb(m1_wstrb), .wlast(m1_wlast), .wvalid(m1_wvalid), .wready(m1_wready), .bresp(m1_bresp), .bvalid(m1_bvalid), .bready(m1_bready), .araddr(m1_araddr), .arlen(m1_arlen), .arvalid(m1_arvalid), .arready(m1_arready), .rdata(m1_rdata), .rresp(m1_rresp), .rlast(m1_rlast), .rvalid(m1_rvalid), .rready(m1_rready));
    axi_lite_checker #(.NAME("s1-dmareg")) chk_s1 (.clk(clk), .rst_n(rst_n), .awaddr(s1_awaddr), .awvalid(s1_awvalid), .awready(s1_awready), .wdata(s1_wdata), .wstrb(s1_wstrb), .wvalid(s1_wvalid), .wready(s1_wready), .bresp(s1_bresp), .bvalid(s1_bvalid), .bready(s1_bready), .araddr(s1_araddr), .arvalid(s1_arvalid), .arready(s1_arready), .rdata(s1_rdata), .rresp(s1_rresp), .rvalid(s1_rvalid), .rready(s1_rready));

    // ------------------------------------------------------------------
    // Mo hinh accelerator: bo DROP word dau, cong 0x01010101 vao moi word con lai.
    // Hang doi ket qua 4 word (giong FIFO ra cua accelerator that) de ket qua co the
    // cho san trong luc DMA dang ghi; tready / tvalid ngau nhien ca hai chieu.
    // ------------------------------------------------------------------
    integer drop_n = 0, seen = 0, p_in = 75, p_out = 67;
    reg [31:0] aq [0:3];
    integer    aq_wp = 0, aq_rp = 0, aq_n = 0;
    reg        in_rdy = 0, out_en = 0;
    assign ax_o_ready = in_rdy && (aq_n < 4);
    assign ax_i_valid = out_en && (aq_n > 0);
    assign ax_i_data  = aq[aq_rp];
    always @(posedge clk) begin : acc_model
        integer push, pop;
        push = 0; pop = 0;
        if (ax_i_valid && ax_i_ready) pop = 1;
        if (ax_o_valid && ax_o_ready) begin
            seen = seen + 1;
            if (seen > drop_n) begin aq[aq_wp] <= ax_o_data + 32'h01010101; push = 1; end
        end
        aq_wp = (aq_wp + push) % 4;
        aq_rp = (aq_rp + pop) % 4;
        aq_n  = aq_n + push - pop;
        in_rdy <= ($urandom_range(0,99) < p_in);
        out_en <= ($urandom_range(0,99) < p_out);
    end

    // ------------------------------------------------------------------
    // Tiem loi (D13): RAM tra SLVERR dung o beat thu 3 cua burst doc dau tien
    // ------------------------------------------------------------------
    reg inj_on = 0; integer inj_cnt = 0;
    always @(posedge clk) if (inj_on && m1_rvalid && m1_rready) inj_cnt = inj_cnt + 1;
    always @(negedge clk) begin
        if (inj_on && inj_cnt == 2) force s0_rresp = 2'b10;
        else                        release s0_rresp;
    end

    // ------------------------------------------------------------------
    localparam BASE = 32'h4000_0000;
    integer npass = 0, nfail = 0, i, ok;
    reg [31:0] d, st; reg [1:0] r;

    task check(input integer id, input [8*52-1:0] name, input c);
        begin
            if (c) begin npass = npass + 1; $display("  D%0d  %-50s PASS", id, name); end
            else   begin nfail = nfail + 1; $display("  D%0d  %-50s FAIL", id, name); end
        end
    endtask

    task wreg(input [7:0] off, input [31:0] v); begin bfm0.write(BASE + off, v, 4'hF, r); end endtask
    task rreg(input [7:0] off, output [31:0] v); begin bfm0.read(BASE + off, v, r); end endtask
    task run(input [31:0] src, input [31:0] dst, input [31:0] len, input [31:0] olen, input [1:0] mode);
        begin
            wreg(8'h00, src); wreg(8'h04, dst); wreg(8'h08, len); wreg(8'h14, olen);
            wreg(8'h0C, 32'h1 | (mode << 1));
            st = 0;
            while (!st[1]) rreg(8'h10, st);
        end
    endtask

    integer cyc;
    initial begin
        repeat (3) @(posedge clk); rst_n = 1; @(posedge clk);

        // D1: memcpy 64 word
        for (i = 0; i < 64; i = i + 1) ram.mem[(32'h400 >> 2) + i] = 32'hC0DE0000 + i * 7;
        run(32'h400, 32'h800, 256, 0, 2'd0);
        ok = 1; for (i = 0; i < 64; i = i + 1) if (ram.mem[(32'h800 >> 2) + i] !== 32'hC0DE0000 + i * 7) ok = 0;
        rreg(8'h0C, d);
        check(1, "memcpy 64 word, STATUS = DONE, CTRL doc = 2", ok && st[2:0] == 3'b010 && d == 2);
        rreg(8'h18, d); cyc = d;
        $display("        memcpy 64 word: CYCLES = %0d (%0d.%0d cycle/word)", cyc, cyc / 64, (cyc * 10 / 64) % 10);

        // Do lai memcpy 64 word, lan nay KHONG polling (cho bang tin hieu done_o)
        // de thay anh huong cua CPU polling chiem bus
        wreg(8'h00, 32'h400); wreg(8'h04, 32'h800); wreg(8'h08, 256); wreg(8'h0C, 32'h1);
        @(posedge clk); while (!dma_done) @(posedge clk);
        rreg(8'h18, d);
        $display("        memcpy 64 word, khong polling: CYCLES = %0d (%0d.%0d cycle/word)", d, d / 64, (d * 10 / 64) % 10);

        // D2: threshold, bien 128 / 129
        ram.mem[(32'h400 >> 2) + 0] = 32'h81_80_7F_00;   // 129,128,127,0
        ram.mem[(32'h400 >> 2) + 1] = 32'hFF_C8_32_0A;
        run(32'h400, 32'hA00, 8, 0, 2'd1);
        check(2, "threshold: >128 -> FF, 128 -> 00", ram.mem[32'hA00 >> 2] === 32'hFF_00_00_00 && ram.mem[(32'hA00 >> 2) + 1] === 32'hFF_FF_00_00);

        // D3: stream qua mo hinh accelerator: vao 32 word, bo 2 word dau, ra 30 word
        drop_n = 2; seen = 0;
        for (i = 0; i < 32; i = i + 1) ram.mem[(32'h400 >> 2) + i] = 32'h10203000 + i;
        run(32'h400, 32'hC00, 128, 120, 2'd2);
        ok = 1; for (i = 0; i < 30; i = i + 1) if (ram.mem[(32'hC00 >> 2) + i] !== 32'h10203000 + (i + 2) + 32'h01010101) ok = 0;
        check(3, "stream: 32 vao, 30 ra, backpressure ngau nhien", ok && seen == 32 && !st[2]);

        // D4: LEN = 0 -> xong ngay, khong ghi gi
        ram.mem[32'hE00 >> 2] = 32'h5A5A5A5A;
        run(32'h400, 32'hE00, 0, 0, 2'd0);
        check(4, "LEN = 0: DONE ngay, khong ghi bo nho", ram.mem[32'hE00 >> 2] === 32'h5A5A5A5A && !st[2]);

        // D5: ghi SRC va START lan nua khi dang ban -> bi bo qua
        for (i = 0; i < 128; i = i + 1) ram.mem[(32'h1000 >> 2) + i] = 32'hAB000000 + i;
        wreg(8'h00, 32'h1000); wreg(8'h04, 32'h2000); wreg(8'h08, 512);
        wreg(8'h0C, 32'h1);
        wreg(8'h00, 32'h400);                 // dang ban: phai bi bo qua
        wreg(8'h0C, 32'h1);                   // START lan 2: phai bi bo qua
        rreg(8'h00, d);
        st = 0; while (!st[1]) rreg(8'h10, st);
        ok = 1; for (i = 0; i < 128; i = i + 1) if (ram.mem[(32'h2000 >> 2) + i] !== 32'hAB000000 + i) ok = 0;
        check(5, "Ghi cau hinh / START khi dang ban bi bo qua", ok && d == 32'h1000);

        // D6: dia chi khong ton tai -> ERR, CTRL doc = 3, bus khong treo
        run(32'h7000_0000, 32'h800, 16, 0, 2'd0);
        rreg(8'h0C, d);
        begin : d6 reg [31:0] st_err; st_err = st;
            run(32'h400, 32'h900, 4, 0, 2'd0);
            check(6, "SRC sai -> ERR, CTRL = 3, lan sau chay lai OK", st_err[2] && d == 3 && !st[2] && ram.mem[32'h900 >> 2] === ram.mem[32'h400 >> 2]);
        end

        // D9: stream dai 512 word, nhieu muc backpressure: phu cac goc cua FIFO doc 2 word
        //     (day + rut cung cycle) va nhan s_axis dung luc B xong
        begin : d9
            integer k, pass9, pi;
            pass9 = 1;
            for (pi = 0; pi < 3; pi = pi + 1) begin
                p_in = (pi == 0) ? 50 : (pi == 1) ? 90 : 30;
                p_out = (pi == 0) ? 50 : (pi == 1) ? 30 : 90;
                drop_n = 0; seen = 0;
                for (k = 0; k < 512; k = k + 1) ram.mem[(32'h1400 >> 2) + k] = 32'h5A000000 + k * 7 + pi;
                run(32'h1400, 32'h2400, 2048, 2048, 2'd2);
                for (k = 0; k < 512; k = k + 1)
                    if (ram.mem[(32'h2400 >> 2) + k] !== 32'h5A000000 + k * 7 + pi + 32'h01010101) pass9 = 0;
                if (seen != 512 || st[2]) pass9 = 0;
            end
            p_in = 75; p_out = 67;
            check(9, "stream 3 x 512 word, backpressure 30..90%", pass9);
        end

        // D10: memcpy 100 word, nguon va dich deu cat moc 4 KB, khong thang hang 16 word
        begin : d10
            integer k; reg ok10;
            for (k = 0; k < 100; k = k + 1) ram.mem[(32'h0F44 >> 2) + k] = 32'h3C000000 + k * 11;
            run(32'h0F44, 32'h2F88, 400, 0, 2'd0);
            ok10 = !st[2];
            for (k = 0; k < 100; k = k + 1) if (ram.mem[(32'h2F88 >> 2) + k] !== 32'h3C000000 + k * 11) ok10 = 0;
            check(10, "memcpy 100 word cat moc 4 KB (checker: khong vuot)", ok10 && chk_m1.errors == 0);
        end

        // D11: SRC la slave AXI4-Lite (timer) -> burst bi tra SLVERR -> ERR; lan sau chay lai OK
        run(32'h5000_0000, 32'h800, 64, 0, 2'd0);
        begin : d11 reg [31:0] st_err; st_err = st;
            run(32'h400, 32'h900, 8, 0, 2'd0);
            check(11, "SRC la slave Lite -> ERR, bus khong treo", st_err[2] && !st[2] && ram.mem[32'h904 >> 2] === ram.mem[32'h404 >> 2]);
        end

        // D12: DMA that su phat burst (khong phai 1 beat)
        check(12, "DMA phat burst (AxLEN > 0)", chk_m1.bursts > 100);

        // D13: loi o beat giua burst (beat 3/16) -> DMA van nhan het burst roi bao ERR
        inj_cnt = 0; inj_on = 1;
        run(32'h400, 32'hA80, 64, 0, 2'd0);
        inj_on = 0;
        begin : d13 reg [31:0] st_err; st_err = st;
            run(32'h400, 32'hA80, 64, 0, 2'd0);
            check(13, "SLVERR o beat 3/16 -> ERR, lan sau chay lai OK", st_err[2] && inj_cnt == 16 && !st[2] &&
                  ram.mem[32'hABC >> 2] === ram.mem[32'h43C >> 2]);
        end

        // D7: CYCLES hop ly (memcpy 64 word o D1)
        check(7, "CYCLES > 0 va < 20 cycle/word", cyc > 0 && cyc < 20 * 64);

        // D8: khong vi pham giao thuc AXI
        check(8, "Checker: 0 vi pham tren M1 (DMA) va S1", chk_m1.errors == 0 && chk_s1.errors == 0);

        $display("== Tong: %0d PASS / %0d FAIL ==", npass, nfail);
        $finish;
    end
    initial begin #5000000; $display("!! TIMEOUT"); $finish; end
endmodule
