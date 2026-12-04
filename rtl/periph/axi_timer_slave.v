`timescale 1ns/1ps
// =============================================================================
// axi_timer_slave : bo dem cycle 32-bit, doc tai offset 0x0
//   - COUNTER_EN = 1 : timer that (S2, 0x5000_0000)
//   - COUNTER_EN = 0 : stub luon doc ra 0 (giu cho S1/S3 truoc khi co DMA/accelerator)
//   - Ghi bi bo qua nhung van tra B OKAY, neu khong bus se treo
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
    input  wire        s_rready
);
    reg [31:0] cycle_cnt;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)          cycle_cnt <= 32'd0;
        else if (COUNTER_EN) cycle_cnt <= cycle_cnt + 32'd1;
    end

    // Ghi: nhan AW + W (cung luc hoac lech nhau), bo du lieu, tra B
    reg  aw_got, w_got;
    wire aw_hs = s_awvalid && s_awready;
    wire w_hs  = s_wvalid  && s_wready;
    assign s_awready = !aw_got && !s_bvalid;
    assign s_wready  = !w_got  && !s_bvalid;
    assign s_bresp   = 2'b00;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_got <= 1'b0; w_got <= 1'b0; s_bvalid <= 1'b0;
        end else if ((aw_got || aw_hs) && (w_got || w_hs) && !s_bvalid) begin
            aw_got <= 1'b0; w_got <= 1'b0; s_bvalid <= 1'b1;
        end else begin
            if (aw_hs) aw_got <= 1'b1;
            if (w_hs)  w_got  <= 1'b1;
            if (s_bvalid && s_bready) s_bvalid <= 1'b0;
        end
    end

    // Doc: tre 1 cycle, offset 0x0 = cycle_cnt, offset khac = 0
    assign s_arready = !s_rvalid;
    assign s_rresp   = 2'b00;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s_rvalid <= 1'b0; s_rdata <= 32'h0;
        end else if (s_arvalid && s_arready) begin
            s_rvalid <= 1'b1;
            s_rdata  <= (s_araddr[11:2] == 10'd0) ? cycle_cnt : 32'h0;
        end else if (s_rvalid && s_rready) begin
            s_rvalid <= 1'b0;
        end
    end
endmodule
