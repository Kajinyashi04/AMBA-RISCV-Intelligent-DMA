`timescale 1ns/1ps
// =============================================================================
// tb_accel_core : test toan bo loi accelerator (A3) voi vector tu golden model
//   +DIR=<thu muc>  chua cfg.txt, in.hex, exp.hex (python3 model/conv_golden.py)
//   +PV=<0..100>    xac suat s_tvalid = 1 moi cycle (mac dinh 100)
//   +PR=<0..100>    xac suat m_tready = 1 moi cycle (mac dinh 100)
//   +RUNS=<n>       chay lai n lan lien tiep tren cung du lieu (mac dinh 1)
//   So sanh tung word ra voi exp.hex, kiem tra so word ra, DONE, bo dem.
// =============================================================================
module tb_accel_core;
    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    reg         start = 0;
    reg  [6:0]  cfg_h, cfg_w;
    reg         cfg_pad, cfg_relu;
    reg  [31:0] s_tdata;
    reg         s_tvalid = 0;
    wire        s_tready;
    wire [31:0] m_tdata;
    wire        m_tvalid;
    reg         m_tready = 0;
    wire        busy, done;
    wire [3:0]  phase;
    wire [31:0] cyc_compute, cyc_wait_in, cyc_stall_out, cyc_total;

    accel_core dut (
        .clk(clk), .rst_n(rst_n), .start(start),
        .cfg_h(cfg_h), .cfg_w(cfg_w), .cfg_pad(cfg_pad), .cfg_relu(cfg_relu),
        .s_tdata(s_tdata), .s_tvalid(s_tvalid), .s_tready(s_tready),
        .m_tdata(m_tdata), .m_tvalid(m_tvalid), .m_tready(m_tready),
        .busy(busy), .done(done), .phase(phase),
        .cyc_compute(cyc_compute), .cyc_wait_in(cyc_wait_in),
        .cyc_stall_out(cyc_stall_out), .cyc_total(cyc_total));

    reg [31:0] sin  [0:17000];
    reg [31:0] sexp [0:16400];
    integer h, w, pd, rl, nin, nout, fd, rc;
    integer pv, pr, runs, run, seed;
    integer i_in, i_out, n_err, cyc;
    reg [8*256-1:0] dir;

    // Phat stream vao: doi du lieu chi sau khi handshake
    always @(posedge clk) if (rst_n) begin
        if (s_tvalid && s_tready) i_in = i_in + 1;
        if (!(s_tvalid && !s_tready)) begin           // duoc phep doi
            if (i_in < nin && (($random(seed) & 32'h7FFFFFFF) % 100) < pv) begin
                s_tvalid <= 1; s_tdata <= sin[i_in];
            end else begin
                s_tvalid <= 0; s_tdata <= 32'hxxxxxxxx;
            end
        end
    end

    // Nhan stream ra
    always @(posedge clk) if (rst_n) begin
        if (m_tvalid && m_tready) begin
            if (i_out >= nout) begin
                n_err = n_err + 1; $display("!! word thua #%0d = %h", i_out, m_tdata);
            end else if (m_tdata !== sexp[i_out]) begin
                n_err = n_err + 1;
                if (n_err < 6) $display("!! word %0d (diem %0d, kenh %0d..%0d): %h, mong %h",
                                        i_out, i_out / 4, 4 * (i_out % 4), 4 * (i_out % 4) + 3, m_tdata, sexp[i_out]);
            end
            i_out = i_out + 1;
        end
        m_tready <= (($random(seed) & 32'h7FFFFFFF) % 100) < pr;
    end

    initial begin
        if (!$value$plusargs("DIR=%s", dir)) dir = "build/vec/case";
        if (!$value$plusargs("PV=%d", pv)) pv = 100;
        if (!$value$plusargs("PR=%d", pr)) pr = 100;
        if (!$value$plusargs("RUNS=%d", runs)) runs = 1;
        seed = pv * 1000 + pr;
        fd = $fopen({dir, "/cfg.txt"}, "r");
        if (fd == 0) begin $display("!! khong mo duoc %0s/cfg.txt", dir); $finish; end
        rc = $fscanf(fd, "%d %d %d %d %d %d", h, w, pd, rl, nin, nout);
        $fclose(fd);
        $readmemh({dir, "/in.hex"}, sin);
        $readmemh({dir, "/exp.hex"}, sexp);
        cfg_h = h; cfg_w = w; cfg_pad = pd; cfg_relu = rl;
        n_err = 0;
        repeat (3) @(posedge clk); rst_n = 1;

        for (run = 0; run < runs; run = run + 1) begin
            i_in = 0; i_out = 0;
            @(negedge clk); start = 1; @(negedge clk); start = 0;
            cyc = 0;
            while (!done && cyc < 2000000) begin @(posedge clk); cyc = cyc + 1; end
            repeat (20) @(posedge clk);
            if (cyc >= 2000000) begin n_err = n_err + 1; $display("!! TIMEOUT"); end
            if (i_in != nin)  begin n_err = n_err + 1; $display("!! nhan %0d word vao, can %0d", i_in, nin); end
            if (i_out != nout) begin n_err = n_err + 1; $display("!! ra %0d word, can %0d", i_out, nout); end
            if (cyc_compute != (pd ? h * w : (h - 2) * (w - 2)) * 9) begin
                n_err = n_err + 1; $display("!! CYC_COMPUTE = %0d", cyc_compute);
            end
        end
        $display("  %-16s H=%0d W=%0d PAD=%0d RELU=%0d PV=%0d PR=%0d x%0d: %0s  (total %0d, compute %0d, wait_in %0d, stall_out %0d)",
                 dir, h, w, pd, rl, pv, pr, runs, n_err == 0 ? "PASS" : "FAIL",
                 cyc_total, cyc_compute, cyc_wait_in, cyc_stall_out);
        $finish;
    end
endmodule
