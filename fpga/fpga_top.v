`timescale 1ns/1ps
// =============================================================================
// fpga_top : boc soc_top cho kit DE10-Standard (Cyclone V SX 5CSXFC6D6F31C6N)
//   - CLOCK_50 : thach anh 50 MHz
//   - KEY[0]   : reset (nhan = reset). Dong bo hoa: assert bat dong bo,
//                nha dong bo 2 tang de tranh metastability khi nha nut
//   - LEDR[0]  : firmware chay xong (BOARD != 0)
//   - LEDR[1]  : bus_err (co transaction tra loi loi, dinh toi khi reset)
//   - LEDR[2]  : nhip tim ~1,5 Hz, cho biet clock dang chay
//   - LEDR[3]  : PASS, ca 6 bai deu khop golden model
//   - LEDR[4]  : FAIL, co it nhat mot bai sai
//   - LEDR[5]  : DMA STATUS.DONE (lan DMA gan nhat da xong)
//   - SW[3:0]  : chon so DBG[k] cua firmware de hien len HEX5..HEX0 (thap phan)
//   - SW[4]    : 0 = 6 chu so thap, 1 = 4 chu so cao (HEX3..HEX0) cua so do
//   Bang DBG[k] xem fpga/README.md. Chi dung phan FPGA; HPS (ARM) bo trong.
//   RAM duoc nap san firmware qua tham so RAM_INIT (dat trong soc_fpga.qsf).
// =============================================================================
module fpga_top #(
    parameter RAM_INIT = "../sw_test/accel/accel_test.hex"
) (
    input  wire       CLOCK_50,
    input  wire [0:0] KEY,
    input  wire [4:0] SW,
    output wire [5:0] LEDR,
    output wire [6:0] HEX0, HEX1, HEX2, HEX3, HEX4, HEX5
);
    // Dong bo reset
    reg [1:0] rst_sync;
    always @(posedge CLOCK_50 or negedge KEY[0]) begin
        if (!KEY[0]) rst_sync <= 2'b00;
        else         rst_sync <= {rst_sync[0], 1'b1};
    end
    wire rst_n = rst_sync[1];

    // Cong tac khong dong bo voi clock: dong bo 2 tang
    reg [4:0] sw_m, sw_s;
    always @(posedge CLOCK_50) begin
        sw_m <= SW;
        sw_s <= sw_m;
    end

    wire [1:0]  board;
    wire [31:0] dbg_val;
    soc_top #(.RAM_INIT(RAM_INIT)) u_soc (
        .clk          (CLOCK_50),
        .rst_n        (rst_n),
        .bus_err      (LEDR[1]),
        .debug_done   (LEDR[5]),
        .board_status (board),
        .dbg_sel      (sw_s[3:0]),
        .dbg_val      (dbg_val),
        .sw_in        (10'd0),        // VGA_EN = 0: ban do hieu nang khong dung VGA
        .vga_clk(), .vga_hs(), .vga_vs(), .vga_blank_n(), .vga_r(), .vga_g(), .vga_b()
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

    // So DBG -> 10 chu so thap phan -> LED 7 doan
    wire [39:0] bcd;
    bin2bcd32 u_bcd (.clk(CLOCK_50), .rst_n(rst_n), .bin(dbg_val), .bcd(bcd));

    // An so 0 o dau: chu so i sang neu i = 0 hoac co chu so khac 0 tu i tro len
    reg [9:0] lit;
    integer d;
    always @(*) begin
        lit[9] = (bcd[39:36] != 4'd0);
        for (d = 8; d >= 1; d = d - 1) lit[d] = lit[d+1] || (bcd[4*d +: 4] != 4'd0);
        lit[0] = 1'b1;
    end

    wire hi = sw_s[4];
    seg7 u_h0 (.dig(hi ? bcd[27:24] : bcd[3:0]),   .on(hi ? lit[6] : lit[0]), .seg(HEX0));
    seg7 u_h1 (.dig(hi ? bcd[31:28] : bcd[7:4]),   .on(hi ? lit[7] : lit[1]), .seg(HEX1));
    seg7 u_h2 (.dig(hi ? bcd[35:32] : bcd[11:8]),  .on(hi ? lit[8] : lit[2]), .seg(HEX2));
    seg7 u_h3 (.dig(hi ? bcd[39:36] : bcd[15:12]), .on(hi ? lit[9] : lit[3]), .seg(HEX3));
    seg7 u_h4 (.dig(bcd[19:16]), .on(!hi && lit[4]), .seg(HEX4));
    seg7 u_h5 (.dig(bcd[23:20]), .on(!hi && lit[5]), .seg(HEX5));
endmodule

// =============================================================================
// bin2bcd32 : doi so nhi phan 32 bit sang 10 chu so BCD (double dabble tuan tu)
//   Moi lan doi mat 33 cycle, chay lien tuc; bcd cap nhat sau moi lan doi xong.
// =============================================================================
module bin2bcd32 (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [31:0] bin,
    output reg  [39:0] bcd
);
    reg [31:0] sh;
    reg [39:0] acc;
    reg [5:0]  n;
    reg [39:0] adj;
    integer k;
    always @(*) begin
        for (k = 0; k < 10; k = k + 1)
            adj[4*k +: 4] = (acc[4*k +: 4] >= 4'd5) ? acc[4*k +: 4] + 4'd3 : acc[4*k +: 4];
    end
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sh <= 32'd0; acc <= 40'd0; n <= 6'd0; bcd <= 40'd0;
        end else if (n == 6'd0) begin
            sh <= bin; acc <= 40'd0; n <= 6'd1;
        end else begin
            acc <= {adj[38:0], sh[31]};
            sh  <= {sh[30:0], 1'b0};
            if (n == 6'd32) begin bcd <= {adj[38:0], sh[31]}; n <= 6'd0; end
            else            n <= n + 6'd1;
        end
    end
endmodule

// =============================================================================
// seg7 : mot chu so 0-9 ra LED 7 doan cua DE10-Standard (anode chung, muc 0 = sang)
//   seg[0..6] = doan a..g
// =============================================================================
module seg7 (
    input  wire [3:0] dig,
    input  wire       on,
    output reg  [6:0] seg
);
    always @(*) begin
        if (!on) seg = 7'h7F;
        else case (dig)            //  gfedcba
            4'd0: seg = 7'b1000000;
            4'd1: seg = 7'b1111001;
            4'd2: seg = 7'b0100100;
            4'd3: seg = 7'b0110000;
            4'd4: seg = 7'b0011001;
            4'd5: seg = 7'b0010010;
            4'd6: seg = 7'b0000010;
            4'd7: seg = 7'b1111000;
            4'd8: seg = 7'b0000000;
            4'd9: seg = 7'b0010000;
            default: seg = 7'b0111111;   // dau gach ngang
        endcase
    end
endmodule
