`timescale 1ns/1ps
// =============================================================================
// vga_port : man hinh VGA 640x480 @ 60 Hz cho demo loc anh + doc cong tac SW
//
//   Nam chung vung 4 KB voi timer S2 (0x5000_0000), dung nua tren (offset >= 0x800)
//   ma timer khong dung. Khoi nay chi "nghe" kenh ghi cua S2 (timer van la ben tra
//   READY / B), nen interconnect va timer khong phai sua.
//     0x800  VGA_PTR   W  dia chi ghi ke tiep trong bo nho hien thi
//     0x804  VGA_DATA  W  ghi 1 byte vao VGA_PTR roi tu tang VGA_PTR
//     0x808  SW        R  bit9:0 = cong tac SW[9:0] (da dong bo 2 tang)
//
//   Bo nho hien thi (dia chi VGA_PTR):
//        0 -  4095  khung trai  (anh goc),     64x64, 1 byte xam 0..255
//     4096 -  8191  khung phai  (anh ket qua), 64x64
//     8192 - 10239  chu: 8192 + hang*64 + cot, 40 cot x 30 hang, moi o 16x16 pixel
//                   bit6:0 = ma ASCII, bit7 = 1 thi to mau xanh
//
//   Moi pixel anh phong to 4x4: khung trai x = 32..287, khung phai x = 352..607,
//   ca hai y = 60..315. Clock 50 MHz, pixel moi 2 clock (25 MHz).
// =============================================================================
module vga_port #(
    parameter FONT_FILE = "rtl/periph/font8x8.hex"
) (
    input  wire        clk,
    input  wire        rst_n,

    // Nghe bus S2
    input  wire [31:0] s_awaddr,
    input  wire        s_awvalid,
    input  wire        s_awready,
    input  wire [31:0] s_wdata,
    input  wire        s_wvalid,
    input  wire        s_wready,
    input  wire [31:0] s_araddr,
    input  wire        s_arvalid,
    input  wire        s_arready,
    output reg         rd_hit,       // 1 = lan doc nay la cua SW, soc_top lay rd_data
    output reg  [31:0] rd_data,

    // Lenh ghi bo nho hien thi, cho khoi xem qua JTAG (fpga/jtag_view.v) giu ban sao
    output wire        mem_we_o,
    output wire [13:0] mem_addr_o,
    output wire [7:0]  mem_data_o,

    input  wire [9:0]  sw_in,

    output reg         vga_clk,
    output reg         vga_hs,
    output reg         vga_vs,
    output reg         vga_blank_n,
    output reg  [7:0]  vga_r,
    output reg  [7:0]  vga_g,
    output reg  [7:0]  vga_b
);
    // ---------------- Kenh ghi: gom AW va W (cung luc hoac lech nhau) ----------------
    reg         aw_got, w_got;
    reg  [11:0] aw_q;
    reg  [13:0] w_q;
    wire        aw_hs = s_awvalid && s_awready;
    wire        w_hs  = s_wvalid  && s_wready;
    wire        wr_go = (aw_got || aw_hs) && (w_got || w_hs);
    wire [11:0] wr_off = aw_got ? aw_q : s_awaddr[11:0];
    wire [13:0] wr_dat = w_got  ? w_q  : s_wdata[13:0];

    reg  [13:0] ptr;
    wire        mem_we = wr_go && (wr_off[11:2] == 10'h201);
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_got <= 1'b0; w_got <= 1'b0; aw_q <= 12'd0; w_q <= 14'd0; ptr <= 14'd0;
        end else begin
            if (aw_hs) aw_q <= s_awaddr[11:0];
            if (w_hs)  w_q  <= s_wdata[13:0];
            if (wr_go) begin
                aw_got <= 1'b0; w_got <= 1'b0;
                if (wr_off[11:2] == 10'h200) ptr <= wr_dat;
                if (mem_we)                  ptr <= ptr + 14'd1;
            end else begin
                if (aw_hs) aw_got <= 1'b1;
                if (w_hs)  w_got  <= 1'b1;
            end
        end
    end

    assign mem_we_o   = mem_we;
    assign mem_addr_o = ptr;
    assign mem_data_o = wr_dat[7:0];

    // ---------------- Doc SW ----------------
    reg [9:0] sw_m, sw_s;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sw_m <= 10'd0; sw_s <= 10'd0; rd_hit <= 1'b0; rd_data <= 32'd0;
        end else begin
            sw_m <= sw_in; sw_s <= sw_m;
            if (s_arvalid && s_arready) begin
                rd_hit  <= (s_araddr[11:2] == 10'h202);
                rd_data <= {22'd0, sw_s};
            end
        end
    end

    // ---------------- Quet 640x480: H 640+16+96+48 = 800, V 480+10+2+33 = 525 ----------------
    reg       pe;                        // 1 clock trong 2: nhip pixel 25 MHz
    reg [9:0] h, v;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pe <= 1'b0; h <= 10'd0; v <= 10'd0; vga_clk <= 1'b0;
        end else begin
            pe      <= !pe;
            vga_clk <= !pe;              // canh len o giua pixel, DAC chot du lieu da on dinh
            if (pe) begin
                if (h == 10'd799) begin
                    h <= 10'd0;
                    v <= (v == 10'd524) ? 10'd0 : v + 10'd1;
                end else h <= h + 10'd1;
            end
        end
    end

    // Tang 0: tinh dia chi tu (h, v)
    wire       in_y  = (v >= 10'd60) && (v < 10'd316);
    wire       in_l  = in_y && (h >= 10'd32)  && (h < 10'd288);
    wire       in_r  = in_y && (h >= 10'd352) && (h < 10'd608);
    wire       fr_y  = (v >= 10'd58) && (v < 10'd318);
    wire       frame = fr_y && ((h >= 10'd30 && h < 10'd290) || (h >= 10'd350 && h < 10'd610));
    wire [9:0] px    = h - (in_r ? 10'd352 : 10'd32);
    wire [9:0] py    = v - 10'd60;
    wire [12:0] pix_ra = {in_r, py[7:2], px[7:2]};
    wire [9:0] tv     = v - 10'd8;                       // chu dich xuong 8 dong; v < 8 roi vao hang 31 (trong)
    wire [10:0] txt_ra = {tv[8:4], h[9:4]};

    // Tang 1: doc bo nho anh va bo nho chu (M10K, 1 ghi + 1 doc dong bo)
    reg [7:0] pix_mem [0:8191];
    reg [7:0] txt_mem [0:2047];
    reg [7:0] pix_q, txt_q;
    always @(posedge clk) begin
        if (mem_we && !ptr[13]) pix_mem[ptr[12:0]] <= wr_dat[7:0];
        if (pe) pix_q <= pix_mem[pix_ra];
    end
    always @(posedge clk) begin
        if (mem_we && ptr[13]) txt_mem[ptr[10:0]] <= wr_dat[7:0];
        if (pe) txt_q <= txt_mem[txt_ra];
    end

    // Tang 2: doc font 8x8 ASCII, 8 byte moi ky tu, bit 0 = cot trai nhat
    // (font8x8_basic cua Daniel Hepper, public domain)
    reg [7:0] font [0:1023];
    initial $readmemh(FONT_FILE, font);
    reg [7:0] font_q;
    always @(posedge clk) if (pe) font_q <= font[{txt_q[6:0], v1[3:1]}];

    reg [3:0] v1;
    reg [2:0] hc1, hc2;
    reg       img1, img2, fr1, fr2, hi2;
    reg       act1, act2, hs1, hs2, vs1, vs2;
    reg [7:0] pix2;
    wire      txt_on = font_q[hc2];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v1 <= 4'd0; hc1 <= 3'd0; hc2 <= 3'd0;
            {img1, img2, fr1, fr2, hi2, act1, act2} <= 7'd0;
            {hs1, hs2, vs1, vs2} <= 4'hF;
            pix2 <= 8'd0;
            vga_hs <= 1'b1; vga_vs <= 1'b1; vga_blank_n <= 1'b0;
            vga_r <= 8'd0; vga_g <= 8'd0; vga_b <= 8'd0;
        end else if (pe) begin
            v1   <= tv[3:0];         hc1 <= h[3:1];
            img1 <= in_l || in_r;   fr1 <= frame;
            act1 <= (h < 10'd640) && (v < 10'd480);
            hs1  <= !(h >= 10'd656 && h < 10'd752);      // xung am
            vs1  <= !(v >= 10'd490 && v < 10'd492);

            hc2  <= hc1;  img2 <= img1;  fr2 <= fr1;  act2 <= act1;
            hs2  <= hs1;  vs2  <= vs1;   pix2 <= pix_q;  hi2 <= txt_q[7];

            vga_hs <= hs2;  vga_vs <= vs2;  vga_blank_n <= act2;
            if (!act2)       {vga_r, vga_g, vga_b} <= 24'h000000;
            else if (img2)   {vga_r, vga_g, vga_b} <= {3{pix2}};
            else if (fr2)    {vga_r, vga_g, vga_b} <= 24'h5B7BA8;
            else if (txt_on) {vga_r, vga_g, vga_b} <= hi2 ? 24'h50E890 : 24'hF0F0F0;
            else             {vga_r, vga_g, vga_b} <= 24'h0C1424;
        end
    end
endmodule
