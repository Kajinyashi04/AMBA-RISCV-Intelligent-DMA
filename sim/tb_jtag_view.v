`timescale 1ns/1ps
// =============================================================================
// tb_jtag_view : demo voi JTAG_EN = 1. Mo hinh altsource_probe duoi day thay IP Quartus.
//   JV1 chon bo loc / anh bang SW gia lap (cong tac kit de o gia tri khac)
//   JV2 doc 171 khoi qua probe, ghep lai phai trung bo nho hien thi cua VGA
//   JV3 so lan ghi dung yen khi man hinh dung yen; bo SW gia lap thi quay ve cong tac kit
//   Ghi probe ra build/demo/jtag_probe.hex (model/mock_quartus.tcl dung de thu laptop_view.py)
// =============================================================================
module altsource_probe #(
    parameter sld_auto_instance_index = "YES", parameter sld_instance_index = 0,
    parameter instance_id = "", parameter probe_width = 1, parameter source_width = 1,
    parameter source_initial_value = "0", parameter enable_metastability = "NO"
) (
    input  wire [probe_width-1:0]  probe,
    output reg  [source_width-1:0] source,
    input  wire source_clk, input wire source_ena
);
    reg [source_width-1:0] jt = 0, m = 0;       // jt: tb ghi thay JTAG
    initial source = 0;
    always @(posedge source_clk) if (source_ena) begin m <= jt; source <= m; end
endmodule

module tb_jtag_view;
    reg clk = 0, rst_n = 0;
    wire [1:0] board;
    soc_top #(.VGA_EN(1), .JTAG_EN(1)) uut (.clk(clk), .rst_n(rst_n), .bus_err(), .debug_done(),
        .board_status(board), .dbg_sel(4'd0), .dbg_val(), .sw_in(10'h00F),
        .vga_clk(), .vga_hs(), .vga_vs(), .vga_blank_n(), .vga_r(), .vga_g(), .vga_b());
    always #10 clk = ~clk;

    localparam [18:0] KIT = 19'h0;
    integer i, b, k, bad, nbad, f, nfail;
    reg [503:0] p;
    reg [15:0]  n0;
    reg [7:0]   e;
    initial begin
        nfail = 0; bad = 0; nbad = 0;
        for (i = 0; i < 32768; i = i + 1) uut.u_ram.mem[i] = 32'h0;
        $readmemh("sw_test/demo/demo.hex", uut.u_ram.mem, 0, 8208);
        uut.g_vga.g_jtag.u_view.u_issp.jt = {1'b1, 10'h004, 8'd0};      // anh 0, loc 4 (Sharpen)
        #45 rst_n = 1;
        wait (uut.u_timer.dbg[15] == 1);
        if (uut.u_timer.dbg[14] !== 4 || board !== 2'd1) nfail = nfail + 1;
        $display("  JV1 SW gia lap chon anh/loc = %0d (can 4), PASS = %0d", uut.u_timer.dbg[14], board == 1);
        repeat (200) @(posedge clk);
        f = $fopen("build/demo/jtag_probe.hex", "w");
        n0 = uut.g_vga.g_jtag.u_view.nwr;
        for (b = 0; b < 171; b = b + 1) begin
            uut.g_vga.g_jtag.u_view.u_issp.jt[7:0] = b;
            repeat (140) @(posedge clk);
            p = uut.g_vga.g_jtag.u_view.probe;
            $fwrite(f, "%h\n", p);
            if (p[503:496] !== b[7:0]) bad = bad + 1;
            if (p[495:480] !== n0) nbad = nbad + 1;
            for (k = 0; k < 60; k = k + 1) begin
                i = b * 60 + k;
                if (i < 10240) begin
                    e = (i < 8192) ? uut.g_vga.u_vga.pix_mem[i] : uut.g_vga.u_vga.txt_mem[i - 8192];
                    if (p[8*k +: 8] !== e) bad = bad + 1;
                end
            end
        end
        $fclose(f);
        $display("  JV2 171 khoi doc qua probe: %0d byte sai", bad);
        uut.g_vga.g_jtag.u_view.u_issp.jt = KIT;
        repeat (20) @(posedge clk);
        if (uut.g_vga.sw_use !== 10'h00F) nbad = nbad + 1;
        $display("  JV3 so lan ghi dung yen, tra SW ve kit: %0d loi", nbad);
        if (bad != 0) nfail = nfail + 1;
        if (nbad != 0) nfail = nfail + 1;
        $display("== tb_jtag_view: %0d loi ==", nfail);
        $finish;
    end
endmodule
