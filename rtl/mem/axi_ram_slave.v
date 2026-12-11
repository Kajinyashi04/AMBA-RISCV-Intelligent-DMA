`timescale 1ns/1ps
// =============================================================================
// axi_ram_slave : RAM on-chip voi giao dien AXI4 slave, ho tro burst INCR
//   - MEM_WORDS word 32-bit (mac dinh 16384 = 64 KB; soc_top dung 32768 = 128 KB)
//   - Moi beat 4 byte (AxSIZE = 2), burst INCR, AxLEN 0..255 (DMA dung toi 15)
//   - Ghi theo byte (wstrb). W chi duoc nhan cung luc hoac sau AW (slave cho
//     AWVALID roi moi bat WREADY, AXI cho phep). Ket thuc burst ghi theo WLAST.
//   - Doc: beat dau ra 1 cycle sau handshake AR, cac beat sau lien tiep moi
//     cycle neu master giu RREADY (doc truoc dia chi ke tiep, chot rdata khi
//     master chua nhan)
//   - bresp / rresp luon OKAY (2'b00)
//   - Master AXI4-Lite noi vao duoc: chi can AxLEN = 0 va WLAST = 1
// =============================================================================
module axi_ram_slave #(
    parameter MEM_WORDS = 16384,
    parameter AW_BITS   = 14,          // log2(MEM_WORDS)
    parameter INIT_FILE = ""
) (
    input  wire        clk,
    input  wire        rst_n,

    // AW
    input  wire [31:0] s_awaddr,
    input  wire [7:0]  s_awlen,
    input  wire        s_awvalid,
    output wire        s_awready,
    // W
    input  wire [31:0] s_wdata,
    input  wire [3:0]  s_wstrb,
    input  wire        s_wlast,
    input  wire        s_wvalid,
    output wire        s_wready,
    // B
    output wire [1:0]  s_bresp,
    output reg         s_bvalid,
    input  wire        s_bready,
    // AR
    input  wire [31:0] s_araddr,
    input  wire [7:0]  s_arlen,
    input  wire        s_arvalid,
    output wire        s_arready,
    // R
    output reg  [31:0] s_rdata,
    output wire [1:0]  s_rresp,
    output reg         s_rlast,
    output reg         s_rvalid,
    input  wire        s_rready
);

    // Mang nho theo mau "RAM co byte enable" cua Quartus: moi word la 4 byte
    // dong goi (SystemVerilog packed array), ghi tung byte bang mem[i][b].
    // Viet kieu Verilog-2001 (mem[i][7:0] <= ...) thi Quartus khong suy ra
    // M10K/M9K ma dung flip-flop cho ca 1 Mbit, compile het RAM may.
    // File nay phai duoc doc o che do SystemVerilog (qsf: SYSTEMVERILOG_FILE,
    // iverilog: -g2012).
    reg [3:0][7:0] mem [0:MEM_WORDS-1];

    // Nap san firmware. Khong boc $readmemh trong if: Quartus chi nhan khoi
    // initial co gia tri hang (warning 10855), nen dung generate.
    generate if (INIT_FILE != "") begin : g_init
        initial $readmemh(INIT_FILE, mem);
    end endgenerate

    // ------------------------------------------------------------------
    // Duong ghi
    //   w_act = 1: da nhan AW, dang nhan cac beat W (w_idx = dia chi beat ke tiep)
    // ------------------------------------------------------------------
    reg               w_act;
    reg [AW_BITS-1:0] w_idx;

    assign s_awready = !w_act && !s_bvalid;
    assign s_wready  = (w_act || s_awvalid) && !s_bvalid;
    assign s_bresp   = 2'b00;

    wire aw_hs = s_awvalid && s_awready;
    wire w_hs  = s_wvalid  && s_wready;
    wire [AW_BITS-1:0] cur_idx = w_act ? w_idx : s_awaddr[AW_BITS+1:2];


    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w_act    <= 1'b0;
            w_idx    <= {AW_BITS{1'b0}};
            s_bvalid <= 1'b0;
        end else begin
            if (w_hs) begin
                w_idx <= cur_idx + 1'b1;
                if (s_wlast) begin w_act <= 1'b0; s_bvalid <= 1'b1; end   // B o cycle sau
                else               w_act <= 1'b1;
            end else if (aw_hs) begin
                w_act <= 1'b1;
                w_idx <= s_awaddr[AW_BITS+1:2];
            end
            if (s_bvalid && s_bready) s_bvalid <= 1'b0;
        end
    end

    // ------------------------------------------------------------------
    // Duong doc
    //   r_cnt = so beat con lai SAU beat dang nam tren bus
    //   r_idx = dia chi beat ke tiep se doc
    // ------------------------------------------------------------------
    reg [7:0]         r_cnt;
    reg [AW_BITS-1:0] r_idx;

    assign s_arready = !s_rvalid;
    assign s_rresp   = 2'b00;

    wire ar_hs = s_arvalid && s_arready;
    wire r_hs  = s_rvalid && s_rready;
    wire r_adv = r_hs && (r_cnt != 8'd0);       // beat vua nhan khong phai beat cuoi

    // Mot cong doc dong bo: dia chi chon truoc RAM
    wire               r_en   = ar_hs || r_adv;
    wire [AW_BITS-1:0] r_addr = ar_hs ? s_araddr[AW_BITS+1:2] : r_idx;

    // ------------------------------------------------------------------
    // Mang nho: RAM 2 cong don gian (1 ghi co byte enable, 1 doc dong bo co
    // read enable), ghi va doc trong cung mot always, khong reset
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (w_hs) begin
            if (s_wstrb[0]) mem[cur_idx][0] <= s_wdata[7:0];
            if (s_wstrb[1]) mem[cur_idx][1] <= s_wdata[15:8];
            if (s_wstrb[2]) mem[cur_idx][2] <= s_wdata[23:16];
            if (s_wstrb[3]) mem[cur_idx][3] <= s_wdata[31:24];
        end
        if (r_en) s_rdata <= mem[r_addr];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s_rvalid <= 1'b0; s_rlast <= 1'b0;
            r_cnt <= 8'd0; r_idx <= {AW_BITS{1'b0}};
        end else if (ar_hs) begin
            s_rvalid <= 1'b1;
            s_rlast  <= (s_arlen == 8'd0);
            r_cnt    <= s_arlen;
            r_idx    <= s_araddr[AW_BITS+1:2] + 1'b1;
        end else if (r_hs) begin
            if (r_cnt == 8'd0) begin
                s_rvalid <= 1'b0; s_rlast <= 1'b0;
            end else begin
                r_cnt   <= r_cnt - 8'd1;
                r_idx   <= r_idx + 1'b1;
                s_rlast <= (r_cnt == 8'd1);
            end
        end
    end

endmodule
