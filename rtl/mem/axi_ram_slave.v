`timescale 1ns/1ps
// =============================================================================
// axi_ram_slave : RAM on-chip voi giao dien AXI4-Lite slave
//   - MEM_WORDS word 32-bit (mac dinh 16384 = 64 KB; soc_top dung 32768 = 128 KB)
//   - Ghi theo byte (wstrb), AW va W co the den cung luc hoac lech nhau
//   - Doc tre 1 cycle sau handshake AR
//   - bresp / rresp luon OKAY (2'b00)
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
    input  wire        s_awvalid,
    output wire        s_awready,
    // W
    input  wire [31:0] s_wdata,
    input  wire [3:0]  s_wstrb,
    input  wire        s_wvalid,
    output wire        s_wready,
    // B
    output wire [1:0]  s_bresp,
    output reg         s_bvalid,
    input  wire        s_bready,
    // AR
    input  wire [31:0] s_araddr,
    input  wire        s_arvalid,
    output wire        s_arready,
    // R
    output reg  [31:0] s_rdata,
    output wire [1:0]  s_rresp,
    output reg         s_rvalid,
    input  wire        s_rready
);

    reg [31:0] mem [0:MEM_WORDS-1];

    initial begin
        if (INIT_FILE != "") $readmemh(INIT_FILE, mem);
    end

    // ------------------------------------------------------------------
    // Duong ghi
    // ------------------------------------------------------------------
    reg              aw_got, w_got;
    reg [AW_BITS-1:0] aw_idx;
    reg [31:0]       w_data;
    reg [3:0]        w_strb;

    assign s_awready = !aw_got && !s_bvalid;
    assign s_wready  = !w_got  && !s_bvalid;
    assign s_bresp   = 2'b00;

    wire aw_hs = s_awvalid && s_awready;
    wire w_hs  = s_wvalid  && s_wready;

    // Gia tri "hien hanh" (lay tu thanh ghi neu da chot, hoac tu bus neu vua handshake)
    wire              have_aw  = aw_got || aw_hs;
    wire              have_w   = w_got  || w_hs;
    wire [AW_BITS-1:0] cur_idx  = aw_got ? aw_idx : s_awaddr[AW_BITS+1:2];
    wire [31:0]       cur_data = w_got  ? w_data : s_wdata;
    wire [3:0]        cur_strb = w_got  ? w_strb : s_wstrb;
    wire              do_write = have_aw && have_w && !s_bvalid;

    // Mang nho: khong reset de Quartus suy ra M9K co byte enable
    always @(posedge clk) begin
        if (do_write) begin
            if (cur_strb[0]) mem[cur_idx][7:0]   <= cur_data[7:0];
            if (cur_strb[1]) mem[cur_idx][15:8]  <= cur_data[15:8];
            if (cur_strb[2]) mem[cur_idx][23:16] <= cur_data[23:16];
            if (cur_strb[3]) mem[cur_idx][31:24] <= cur_data[31:24];
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_got   <= 1'b0;
            w_got    <= 1'b0;
            s_bvalid <= 1'b0;
            aw_idx   <= {AW_BITS{1'b0}};
            w_data   <= 32'h0;
            w_strb   <= 4'h0;
        end else begin
            if (do_write) begin
                // Da du AW + W: ghi xong trong cycle nay, tra B o cycle sau
                aw_got   <= 1'b0;
                w_got    <= 1'b0;
                s_bvalid <= 1'b1;
            end else begin
                if (aw_hs) begin aw_got <= 1'b1; aw_idx <= s_awaddr[AW_BITS+1:2]; end
                if (w_hs)  begin w_got  <= 1'b1; w_data <= s_wdata; w_strb <= s_wstrb; end
                if (s_bvalid && s_bready) s_bvalid <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------
    // Duong doc
    // ------------------------------------------------------------------
    assign s_arready = !s_rvalid;
    assign s_rresp   = 2'b00;

    always @(posedge clk) begin
        if (s_arvalid && s_arready) s_rdata <= mem[s_araddr[AW_BITS+1:2]];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                        s_rvalid <= 1'b0;
        else if (s_arvalid && s_arready)   s_rvalid <= 1'b1;
        else if (s_rvalid && s_rready)     s_rvalid <= 1'b0;
    end

endmodule
