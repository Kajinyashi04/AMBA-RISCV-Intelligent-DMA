`timescale 1ns/1ps
// =============================================================================
// tb_accel_array : test don vi cho mang 16x16 (A2)
//   Mo hinh tham chieu viet ngay trong testbench: psum[c] = sum_r a[r]*W[t][r][c]
//   AR1  nap trong so theo thu tu stream, doc lai dung tung PE
//   AR2  vector lien tuc, tap ngau nhien, gia tri bien (-128, 127)
//   AR3  in_valid ngat quang ngau nhien
//   AR4  en = 0 ngau nhien (back-pressure), dau vao giu nguyen
//   AR5  in_last di kem dung ket qua
//   AR6  do tre = 31 cycle
// =============================================================================
module tb_accel_array;
    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    localparam PW = 20, NQ = 4096;

    reg          en, w_we, in_valid, in_last;
    reg  [3:0]   w_t, w_r, in_tap;
    reg  [1:0]   w_cg;
    reg  [31:0]  w_data;
    reg  [127:0] in_vec;
    wire         out_valid, out_last;
    wire [16*PW-1:0] out_psum;

    accel_array #(.PW(PW)) dut (
        .clk(clk), .rst_n(rst_n), .en(en),
        .w_we(w_we), .w_t(w_t), .w_r(w_r), .w_cg(w_cg), .w_data(w_data),
        .in_valid(in_valid), .in_last(in_last), .in_tap(in_tap), .in_vec(in_vec),
        .out_valid(out_valid), .out_last(out_last), .out_psum(out_psum));

    reg signed [7:0] W [0:8][0:15][0:15];

    // Hang doi ket qua mong doi
    reg [16*32-1:0] q_psum [0:NQ-1];   // tong mong doi, 32 bit (khong cat theo PW)
    reg             q_last [0:NQ-1];
    integer cc; reg bad;
    integer q_wr = 0, q_rd = 0, n_err = 0, n_out = 0;

    integer npass = 0, nfail = 0;
    task check(input integer id, input [8*48-1:0] name, input ok);
        begin
            if (ok) begin npass = npass + 1; $display("  AR%0d  %-46s PASS", id, name); end
            else    begin nfail = nfail + 1; $display("  AR%0d  %-46s FAIL", id, name); end
        end
    endtask

    function [16*32-1:0] ref_psum(input [127:0] v, input [3:0] t);
        integer r, c, s;
        begin
            for (c = 0; c < 16; c = c + 1) begin
                s = 0;
                for (r = 0; r < 16; r = r + 1) s = s + $signed(v[8*r +: 8]) * W[t][r][c];
                ref_psum[32*c +: 32] = s;
            end
        end
    endfunction

    // Bo so sanh: tieu thu ket qua tai canh co en && out_valid
    always @(posedge clk) if (rst_n && en && out_valid) begin
        n_out = n_out + 1;
        if (q_rd >= q_wr) begin
            n_err = n_err + 1; $display("!! ket qua thua tai %0t", $time);
        end else begin
            bad = (out_last !== q_last[q_rd]);
            for (cc = 0; cc < 16; cc = cc + 1)
                if ($signed(out_psum[PW*cc +: PW]) !== $signed(q_psum[q_rd][32*cc +: 32])) bad = 1;
            if (bad) begin
                n_err = n_err + 1;
                if (n_err < 5) $display("!! sai ket qua #%0d: psum0 = %0d, mong %0d, last %b/%b", q_rd,
                    $signed(out_psum[PW-1:0]), $signed(q_psum[q_rd][31:0]), out_last, q_last[q_rd]);
            end
            q_rd = q_rd + 1;
        end
    end

    // Bo phat: tai canh co en, neu in_valid thi day ket qua mong doi vao hang doi
    always @(posedge clk) if (rst_n && en && in_valid) begin
        q_psum[q_wr] = ref_psum(in_vec, in_tap);
        q_last[q_wr] = in_last;
        q_wr = q_wr + 1;
    end

    integer seed = 32'h1234;
    integer t, r, c, k, i, n, p_valid, p_en, mode;

    function [7:0] rnd_byte(input integer mode);
        integer x;
        begin
            x = $random(seed);
            if (mode == 1) rnd_byte = x[0] ? 8'h80 : 8'h7F;          // gia tri bien
            else           rnd_byte = x[7:0];
        end
    endfunction

    // Chay n vector voi xac suat valid p_valid% va en p_en%
    task run(input integer nvec, input integer pv, input integer pe, input integer md);
        integer sent, j;
        begin
            sent = 0;
            in_valid = 0;
            while (sent < nvec) begin
                @(negedge clk);
                // Chi doi dau vao neu canh vua roi da tieu thu no (en luc do = 1)
                if (!in_valid || en) begin
                    if ((($random(seed) & 32'h7FFFFFFF) % 100) < pv) begin
                        in_valid = 1;
                        in_tap   = (($random(seed) & 32'h7FFFFFFF) % 9);
                        in_last  = (in_tap == 8);
                        for (j = 0; j < 16; j = j + 1) in_vec[8*j +: 8] = rnd_byte(md);
                    end else begin
                        in_valid = 0;
                        in_vec   = {4{$random(seed)}};    // rac, phai bi bo qua
                        in_tap   = 4'd3;
                        in_last  = 1;
                    end
                end
                en = (($random(seed) & 32'h7FFFFFFF) % 100) < pe;
                @(posedge clk);
                if (en && in_valid) sent = sent + 1;
            end
            @(negedge clk); in_valid = 0; en = 1;
            repeat (40) @(negedge clk);   // xa duong ong
        end
    endtask

    integer lat_start, lat;

    initial begin
        en = 1; w_we = 0; in_valid = 0; in_last = 0; in_tap = 0; in_vec = 0;
        w_t = 0; w_r = 0; w_cg = 0; w_data = 0;
        repeat (3) @(posedge clk); rst_n = 1;

        // ---- AR1: nap 576 word theo thu tu stream ----
        for (k = 0; k < 576; k = k + 1) begin
            @(negedge clk);
            w_we = 1; w_t = k / 64; w_r = (k / 4) % 16; w_cg = k % 4;
            for (i = 0; i < 4; i = i + 1) begin
                W[k/64][(k/4)%16][(k%4)*4 + i] = $random(seed);
                w_data[8*i +: 8] = W[k/64][(k/4)%16][(k%4)*4 + i];
            end
        end
        @(negedge clk); w_we = 0;
        // Doc lai bang vector one-hot: a[r] = 1 voi tap t -> psum[c] = W[t][r][c]
        for (t = 0; t < 9; t = t + 1) for (r = 0; r < 16; r = r + 1) begin
            @(negedge clk);
            in_valid = 1; in_tap = t; in_last = 0; in_vec = 128'd1 << (8*r);
        end
        @(negedge clk); in_valid = 0;
        repeat (40) @(negedge clk);
        check(1, "Nap 576 word, doc lai 144 vector one-hot", n_err == 0 && q_rd == 144);

        // ---- AR6: do tre ----
        @(negedge clk); en = 1; in_valid = 1; in_tap = 0; in_last = 0; in_vec = {16{8'h01}};
        @(posedge clk); lat_start = $time;
        @(negedge clk); in_valid = 0;
        while (!out_valid) @(posedge clk);
        lat = ($time - lat_start) / 10;
        repeat (40) @(negedge clk);
        check(6, "Do tre tu in_valid toi out_valid = 31 cycle", lat == 31 && n_err == 0);

        // ---- AR2: vector lien tuc, tap ngau nhien ----
        n = n_err; run(300, 100, 100, 0);
        check(2, "300 vector lien tuc, tap ngau nhien", n_err == n && q_rd == q_wr);
        n = n_err; run(100, 100, 100, 1);
        check(2, "100 vector gia tri bien (-128 / 127)", n_err == n && q_rd == q_wr);

        // ---- AR3: valid ngat quang ----
        n = n_err; run(300, 50, 100, 0);
        check(3, "in_valid ngau nhien 50%, rac bi bo qua", n_err == n && q_rd == q_wr);

        // ---- AR4: back-pressure ----
        n = n_err; run(300, 80, 60, 0);
        check(4, "en = 0 ngau nhien 40%, ket qua van dung", n_err == n && q_rd == q_wr);

        // ---- AR7: tong lon nhat / nho nhat, nap lai rieng tap 7 va 8 ----
        for (k = 7*64; k < 576; k = k + 1) begin
            @(negedge clk);
            w_we = 1; w_t = k / 64; w_r = (k / 4) % 16; w_cg = k % 4;
            for (i = 0; i < 4; i = i + 1) begin
                W[k/64][(k/4)%16][(k%4)*4 + i] = (k < 8*64) ? 8'h7F : 8'h80;
                w_data[8*i +: 8] = W[k/64][(k/4)%16][(k%4)*4 + i];
            end
        end
        @(negedge clk); w_we = 0;
        n = n_err;
        @(negedge clk); in_valid = 1; in_last = 0; in_tap = 8; in_vec = {16{8'h80}};   // +262144
        @(negedge clk); in_tap = 7; in_vec = {16{8'h80}};                              // -260096
        @(negedge clk); in_tap = 7; in_vec = {16{8'h7F}};                              // +258064
        @(negedge clk); in_valid = 0;
        repeat (40) @(negedge clk);
        check(7, "Tong cuc tri +-2^18 khong tran (psum 20 bit)", n_err == n && q_rd == q_wr);
        n = n_err; run(200, 90, 80, 0);
        check(7, "Nap lai tap 7, 8 khong anh huong tap 0..6", n_err == n && q_rd == q_wr);

        // ---- AR5: last ----
        check(5, "in_last di kem dung tung ket qua", n_err == 0 && n_out == q_wr);

        $display("== Tong: %0d PASS / %0d FAIL, %0d ket qua da so sanh ==", npass, nfail, n_out);
        $finish;
    end

    initial begin #20000000; $display("!! TIMEOUT"); $finish; end
endmodule
