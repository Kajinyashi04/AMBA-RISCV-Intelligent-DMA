`timescale 1ns/1ps
// =============================================================================
// axi_timer_slave : bo dem cycle 32-bit + thanh ghi bao ket qua ra kit
//   0x00       CYCLE  (RO) bo dem cycle, tang moi clock
//   0x10       BOARD  (RW) firmware bao ket qua: 1 = moi bai PASS, 2 = co bai FAIL
//                          (0 = chua xong). Ra cong board_o, noi LED tren kit
//   0x40-0x7C  DBG[0..15] (RW) 16 so de hien len LED 7 doan, chon bang dbg_sel
//   - COUNTER_EN = 1 : timer that (S2, 0x5000_0000)
//   - COUNTER_EN = 0 : stub, CYCLE luon doc ra 0
//   - Ghi vao offset khac bi bo qua nhung van tra B OKAY
// =============================================================================
module axi_timer_slave #(
    parameter COUNTER_EN = 1
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [31:0] s_awaddr,
    input  wire        s_awvalid,
    output wire        s_awready,
    input  wire [31:0] s_wdata,
    input  wire [3:0]  s_wstrb,
    input  wire        s_wvalid,
    output wire        s_wready,
    output wire [1:0]  s_bresp,
    output reg         s_bvalid,
    input  wire        s_bready,
    input  wire [31:0] s_araddr,
    input  wire        s_arvalid,
    output wire        s_arready,
    output reg  [31:0] s_rdata,
    output wire [1:0]  s_rresp,
    output reg         s_rvalid,
    input  wire        s_rready,
    // Ra kit
    output wire [1:0]  board_o,
    input  wire [3:0]  dbg_sel,
    output wire [31:0] dbg_val
);
    reg [31:0] cycle_cnt;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)          cycle_cnt <= 32'd0;
        else if (COUNTER_EN) cycle_cnt <= cycle_cnt + 32'd1;
    end

    // Thanh ghi bao ket qua
    reg [1:0]  board;
    reg [31:0] dbg [0:15];
    assign board_o = board;
    assign dbg_val = dbg[dbg_sel];

    // Ghi: nhan AW + W (cung luc hoac lech nhau), giu lai phan den truoc, tra B
    reg  aw_got, w_got;
    reg  [9:0]  aw_idx_q;
    reg  [31:0] w_data_q;
    reg  [3:0]  w_strb_q;
    wire aw_hs = s_awvalid && s_awready;
    wire w_hs  = s_wvalid  && s_wready;
    assign s_awready = !aw_got && !s_bvalid;
    assign s_wready  = !w_got  && !s_bvalid;
    assign s_bresp   = 2'b00;

    wire        wr_go   = (aw_got || aw_hs) && (w_got || w_hs) && !s_bvalid;
    wire [9:0]  wr_idx  = aw_got ? aw_idx_q : s_awaddr[11:2];
    wire [31:0] wr_data = w_got  ? w_data_q : s_wdata;
    wire [3:0]  wr_strb = w_got  ? w_strb_q : s_wstrb;

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_got <= 1'b0; w_got <= 1'b0; s_bvalid <= 1'b0;
            aw_idx_q <= 10'd0; w_data_q <= 32'h0; w_strb_q <= 4'h0;
            board <= 2'd0;
            for (i = 0; i < 16; i = i + 1) dbg[i] <= 32'h0;
        end else if (wr_go) begin
            aw_got <= 1'b0; w_got <= 1'b0; s_bvalid <= 1'b1;
            if (wr_idx == 10'd4 && wr_strb[0]) board <= wr_data[1:0];
            if (wr_idx[9:4] == 6'd1)
                for (i = 0; i < 4; i = i + 1)
                    if (wr_strb[i]) dbg[wr_idx[3:0]][8*i +: 8] <= wr_data[8*i +: 8];
        end else begin
            if (aw_hs) begin aw_got <= 1'b1; aw_idx_q <= s_awaddr[11:2]; end
            if (w_hs)  begin w_got  <= 1'b1; w_data_q <= s_wdata; w_strb_q <= s_wstrb; end
            if (s_bvalid && s_bready) s_bvalid <= 1'b0;
        end
    end

    // Doc: tre 1 cycle
    assign s_arready = !s_rvalid;
    assign s_rresp   = 2'b00;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s_rvalid <= 1'b0; s_rdata <= 32'h0;
        end else if (s_arvalid && s_arready) begin
            s_rvalid <= 1'b1;
            s_rdata  <= (s_araddr[11:2] == 10'd0)   ? cycle_cnt :
                        (s_araddr[11:2] == 10'd4)   ? {30'd0, board} :
                        (s_araddr[11:6] == 6'd1)    ? dbg[s_araddr[5:2]] : 32'h0;
        end else if (s_rvalid && s_rready) begin
            s_rvalid <= 1'b0;
        end
    end
endmodule
