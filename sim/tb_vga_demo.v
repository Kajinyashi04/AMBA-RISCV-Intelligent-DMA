`timescale 1ns/1ps
// =============================================================================
// tb_vga_demo : demo loc anh (sw_test/demo/demo.hex) tren soc_top voi VGA_EN = 1
//   Chon tung anh / bo loc bang SW nhu tren kit, cho firmware lam xong roi:
//     - ghi khung anh trai + phai trong bo nho hien thi ra build/demo/fb_<img>_<filter>.hex
//       (model/demo_golden.py so tung pixel voi golden model numpy)
//     - quet dung mot khung hinh o chan VGA, ghi ra build/demo/vga_<img>_<filter>.ppm va
//       do timing HS / VS
//   +IMGS=n +FILTERS=n : so anh / bo loc chay thu (mac dinh 4 x 8), bat dau tu +IMG0 / +FILT0
//   +MAP=k             : lay khung VGA cho moi to hop thu k, 2k... (mac dinh 1 = tat ca)
// =============================================================================
module tb_vga_demo;
    reg clk = 0, rst_n = 0;
    reg  [9:0] sw = 10'd0;
    wire bus_err, dd, vclk, hs, vs, bl;
    wire [1:0]  board;
    wire [31:0] dbg_val;
    wire [7:0]  r, g, b;
    soc_top #(.VGA_EN(1)) uut (.clk(clk), .rst_n(rst_n), .bus_err(bus_err), .debug_done(dd),
        .board_status(board), .dbg_sel(4'd0), .dbg_val(dbg_val), .sw_in(sw),
        .vga_clk(vclk), .vga_hs(hs), .vga_vs(vs), .vga_blank_n(bl), .vga_r(r), .vga_g(g), .vga_b(b));
    always #10 clk = ~clk;

    integer imgs, filters, img0, filt0, map, im, fi, i, f, cyc, runs, nerr, idx, npix;
    integer vs_per, hs_lo, t_h, lines;
    reg hs_q, vs_q;
    reg [8*64-1:0] fn;

    // Mot khung hinh o chan VGA, lay mau o canh len VGA_CLK nhu DAC that
    task grab;
        begin
            @(negedge vs);
            f = $fopen(fn, "w");
            $fwrite(f, "P3\n640 480\n255\n");
            npix = 0; lines = 0; hs_q = 1; hs_lo = 0; t_h = 0; vs_q = 0; vs_per = 0;
            begin : frame
                forever begin
                    @(posedge vclk);
                    if (vs_q && !vs) disable frame;      // sang khung moi
                    vs_per = vs_per + 1; t_h = t_h + 1;
                    if (bl) begin npix = npix + 1; $fwrite(f, "%0d %0d %0d\n", r, g, b); end
                    if (!hs) hs_lo = hs_lo + 1;
                    if (hs_q && !hs) begin
                        lines = lines + 1;
                        if (lines > 1 && t_h != 800) nerr = nerr + 1;
                        t_h = 0;
                    end
                    hs_q = hs; vs_q = vs;
                end
            end
            $fclose(f);
            if (npix != 640*480 || vs_per != 800*525 || hs_lo != 96*525) begin
                nerr = nerr + 1;
                $display("  !! VGA sai: %0d pixel, %0d nhip/khung, HS thap %0d", npix, vs_per, hs_lo);
            end
        end
    endtask

    initial begin
        if (!$value$plusargs("IMGS=%d", imgs))       imgs = 4;
        if (!$value$plusargs("FILTERS=%d", filters)) filters = 8;
        if (!$value$plusargs("IMG0=%d", img0))       img0 = 0;
        if (!$value$plusargs("FILT0=%d", filt0))     filt0 = 0;
        if (!$value$plusargs("MAP=%d", map))         map = 1;
        nerr = 0; runs = 0; idx = 0;
        for (i = 0; i < 32768; i = i + 1) uut.u_ram.mem[i] = 32'h0;
        $readmemh("sw_test/demo/demo.hex", uut.u_ram.mem, 0, 8208);
        #45 rst_n = 1;
        for (im = img0; im < img0 + imgs; im = im + 1)
            for (fi = filt0; fi < filt0 + filters; fi = fi + 1) begin
                sw = im * 8 + fi;
                cyc = 0;
                while (!(uut.u_timer.dbg[15] > runs && uut.u_timer.dbg[14] == im * 8 + fi) && cyc < 40000000) begin
                    @(posedge clk); cyc = cyc + 1;
                end
                runs = uut.u_timer.dbg[15];
                if (cyc >= 40000000 || board !== 2'd1) nerr = nerr + 1;
                $display("  anh %0d loc %0d: %0s  accelerator %0d cycle, CPU %0d cycle, xep du lieu %0d, pixel lech %0d",
                         im, fi, board === 2'd1 ? "PASS" : "FAIL", uut.u_timer.dbg[0], uut.u_timer.dbg[1],
                         uut.u_timer.dbg[2], uut.u_timer.dbg[3]);
                $sformat(fn, "build/demo/fb_%0d_%0d.hex", im, fi);
                $writememh(fn, uut.g_vga.u_vga.pix_mem);
                if (idx % map == 0) begin
                    $sformat(fn, "build/demo/vga_%0d_%0d.ppm", im, fi);
                    grab;
                end
                idx = idx + 1;
            end
        if (bus_err) nerr = nerr + 1;
        $display("== tb_vga_demo: %0d to hop, %0d loi, bus_err = %0d ==", idx, nerr, bus_err);
        $finish;
    end
endmodule
