`timescale 1ns/1ps
// =============================================================================
// demo_top : top cho demo loc anh that tren DE10-Standard, hien ra man hinh VGA
//   Project Quartus rieng: fpga/soc_demo.qpf. Ban do hieu nang (soc_fpga.qpf,
//   fpga_top.v) khong doi.
//   - SW[2:0] bo loc, SW[4:3] anh, SW[9] tu chuyen
//   - SW[8]   LED 7 doan: 0 = cycle accelerator, 1 = cycle CPU
//   - LEDR[0] da xong it nhat mot anh, LEDR[1] bus_err, LEDR[2] nhip tim,
//     LEDR[3] PASS (moi pixel accelerator = CPU), LEDR[4] FAIL
//   - KEY[0]  reset
//   - Khong co man VGA: python3 fpga/laptop_view.py xem va dieu khien qua USB-Blaster
// =============================================================================
module demo_top #(
    parameter RAM_INIT  = "../sw_test/demo/demo.hex",
    parameter FONT_FILE = "../rtl/periph/font8x8.hex"
) (
    input  wire       CLOCK_50,
    input  wire [0:0] KEY,
    input  wire [9:0] SW,
    output wire [4:0] LEDR,
    output wire [6:0] HEX0, HEX1, HEX2, HEX3, HEX4, HEX5,
    output wire       VGA_CLK, VGA_HS, VGA_VS, VGA_BLANK_N, VGA_SYNC_N,
    output wire [7:0] VGA_R, VGA_G, VGA_B
);
    // Dong bo reset (nhu fpga_top)
    reg [1:0] rst_sync;
    always @(posedge CLOCK_50 or negedge KEY[0]) begin
        if (!KEY[0]) rst_sync <= 2'b00;
        else         rst_sync <= {rst_sync[0], 1'b1};
    end
    wire rst_n = rst_sync[1];

    reg sw8_m, sw8_s;
    always @(posedge CLOCK_50) begin sw8_m <= SW[8]; sw8_s <= sw8_m; end

    wire [1:0]  board;
    wire [31:0] dbg_val;
    assign VGA_SYNC_N = 1'b0;            // khong dung sync-on-green
    soc_top #(.RAM_INIT(RAM_INIT), .VGA_EN(1), .JTAG_EN(1), .FONT_FILE(FONT_FILE)) u_soc (
        .clk(CLOCK_50), .rst_n(rst_n),
        .bus_err(LEDR[1]), .debug_done(),
        .board_status(board), .dbg_sel({3'd0, sw8_s}), .dbg_val(dbg_val),
        .sw_in(SW),
        .vga_clk(VGA_CLK), .vga_hs(VGA_HS), .vga_vs(VGA_VS), .vga_blank_n(VGA_BLANK_N),
        .vga_r(VGA_R), .vga_g(VGA_G), .vga_b(VGA_B)
    );
    assign LEDR[0] = (board != 2'd0);
    assign LEDR[3] = (board == 2'd1);
    assign LEDR[4] = (board == 2'd2);

    reg [24:0] beat;
    always @(posedge CLOCK_50 or negedge rst_n) begin
        if (!rst_n) beat <= 25'd0;
        else        beat <= beat + 25'd1;
    end
    assign LEDR[2] = beat[24];

    // 6 chu so thap cua so cycle, an so 0 o dau (bin2bcd32, seg7 nam trong fpga_top.v)
    wire [39:0] bcd;
    bin2bcd32 u_bcd (.clk(CLOCK_50), .rst_n(rst_n), .bin(dbg_val), .bcd(bcd));
    reg [9:0] lit;
    integer d;
    always @(*) begin
        lit[9] = (bcd[39:36] != 4'd0);
        for (d = 8; d >= 1; d = d - 1) lit[d] = lit[d+1] || (bcd[4*d +: 4] != 4'd0);
        lit[0] = 1'b1;
    end
    seg7 u_h0 (.dig(bcd[3:0]),   .on(lit[0]), .seg(HEX0));
    seg7 u_h1 (.dig(bcd[7:4]),   .on(lit[1]), .seg(HEX1));
    seg7 u_h2 (.dig(bcd[11:8]),  .on(lit[2]), .seg(HEX2));
    seg7 u_h3 (.dig(bcd[15:12]), .on(lit[3]), .seg(HEX3));
    seg7 u_h4 (.dig(bcd[19:16]), .on(lit[4]), .seg(HEX4));
    seg7 u_h5 (.dig(bcd[23:20]), .on(lit[5]), .seg(HEX5));
endmodule
