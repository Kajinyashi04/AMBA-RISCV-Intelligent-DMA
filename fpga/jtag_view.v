`timescale 1ns/1ps
// =============================================================================
// jtag_view : cho laptop xem man hinh demo va gat SW qua day USB-Blaster (JTAG)
//   Dung IP In-System Sources and Probes (altsource_probe) co san trong Quartus Lite.
//   Khoi nay giu mot ban sao cua bo nho hien thi (nghe cung lenh ghi voi vga_port),
//   duong VGA khong doi.
//
//   source (laptop -> FPGA), 19 bit:
//     [7:0]   khoi can doc, moi khoi 60 byte tu dia chi khoi*60 (0..170 phu het 10240 byte)
//     [17:8]  SW gia lap tu laptop
//     [18]    1 = dung SW gia lap, 0 = dung cong tac tren kit
//   probe (FPGA -> laptop), 504 bit:
//     [479:0]   60 byte cua khoi, byte dau o bit thap
//     [495:480] so lan bo nho hien thi duoc ghi (doi = man hinh da doi)
//     [503:496] so khoi vua doc, laptop doi chieu voi khoi da xin
//   Mach doc lap lai lien tuc (~62 clock mot vong), nhanh hon JTAG rat nhieu, nen luc
//   laptop chup probe thi gia tri da dung yen.
//   File nam trong fpga/ (khong phai rtl/) vi altsource_probe chi co trong Quartus.
// =============================================================================
module jtag_view (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        mem_we,
    input  wire [13:0] mem_addr,
    input  wire [7:0]  mem_data,
    input  wire [9:0]  sw_board,
    output wire [9:0]  sw_out
);
    wire [18:0]  src;
    reg  [503:0] probe;

    altsource_probe #(
        .sld_auto_instance_index("YES"),
        .sld_instance_index(0),
        .instance_id("DEMO"),
        .probe_width(504),
        .source_width(19),
        .source_initial_value("0"),
        .enable_metastability("YES")        // dong bo source ve clk
    ) u_issp (
        .probe(probe), .source(src), .source_clk(clk), .source_ena(1'b1)
    );

    assign sw_out = src[18] ? src[17:8] : sw_board;

    // Ban sao bo nho hien thi: 1 ghi + 1 doc dong bo
    reg [7:0]  mem [0:10239];
    reg [7:0]  q;
    reg [13:0] ra;
    always @(posedge clk) begin
        if (mem_we && mem_addr < 14'd10240) mem[mem_addr] <= mem_data;
        q <= mem[ra];
    end

    // n = 0: chot so khoi; n = 1..60: phat dia chi; q cua byte i co o n = i + 2
    reg [5:0]   n;
    reg [7:0]   blk;
    reg [479:0] sh;
    reg [15:0]  nwr, nwr0;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            n <= 6'd0; blk <= 8'd0; ra <= 14'd0; sh <= 480'd0;
            nwr <= 16'd0; nwr0 <= 16'd0; probe <= 504'd0;
        end else begin
            if (mem_we) nwr <= nwr + 16'd1;
            n  <= (n == 6'd62) ? 6'd0 : n + 6'd1;
            ra <= ra + 14'd1;
            if (n == 6'd0) begin
                blk  <= src[7:0];
                nwr0 <= nwr;
                ra   <= {src[7:0], 6'd0} - {4'd0, src[7:0], 2'd0};       // khoi * 60
            end
            if (n >= 6'd2 && n <= 6'd61) sh <= {q, sh[479:8]};
            if (n == 6'd62) probe <= {blk, nwr0, sh};
        end
    end
endmodule
