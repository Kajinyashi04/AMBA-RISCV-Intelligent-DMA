`timescale 1ns/1ps
// =============================================================================
// axi_lite_master_bfm : master gia lap cho testbench (khong synthesize)
//   Goi task theo duong dan phan cap, vd: bfm0.write(addr, data, strb, resp);
//   Do tre cua tung kenh chinh qua cac bien aw_dly / w_dly / b_dly / r_dly
//   (dat truoc moi lan goi; dung $urandom_range vi Questa Starter khong co randomize()).
// =============================================================================
module axi_lite_master_bfm (
    input  wire        clk,
    output reg  [31:0] awaddr,
    output reg         awvalid,
    input  wire        awready,
    output reg  [31:0] wdata,
    output reg  [3:0]  wstrb,
    output reg         wvalid,
    input  wire        wready,
    input  wire [1:0]  bresp,
    input  wire        bvalid,
    output reg         bready,
    output reg  [31:0] araddr,
    output reg         arvalid,
    input  wire        arready,
    input  wire [31:0] rdata,
    input  wire [1:0]  rresp,
    input  wire        rvalid,
    output reg         rready
);
    integer aw_dly = 0, w_dly = 0, b_dly = 0, r_dly = 0;

    initial begin
        awaddr = 0; awvalid = 0; wdata = 0; wstrb = 0; wvalid = 0; bready = 0;
        araddr = 0; arvalid = 0; rready = 0;
    end

    // Ghi: AW va W chay song song, moi kenh co do tre rieng
    task write(input [31:0] addr, input [31:0] data, input [3:0] strb, output [1:0] resp);
        integer k;
        begin
            fork
                begin
                    for (k = 0; k < aw_dly; k = k + 1) @(posedge clk);
                    awaddr <= addr; awvalid <= 1'b1;
                    @(posedge clk); while (!awready) @(posedge clk);
                    awvalid <= 1'b0;
                end
                begin
                    for (k = 0; k < w_dly; k = k + 1) @(posedge clk);
                    wdata <= data; wstrb <= strb; wvalid <= 1'b1;
                    @(posedge clk); while (!wready) @(posedge clk);
                    wvalid <= 1'b0;
                end
            join
            for (k = 0; k < b_dly; k = k + 1) @(posedge clk);
            bready <= 1'b1;
            @(posedge clk); while (!bvalid) @(posedge clk);
            resp = bresp;
            bready <= 1'b0;
        end
    endtask

    task read(input [31:0] addr, output [31:0] data, output [1:0] resp);
        integer k;
        begin
            araddr <= addr; arvalid <= 1'b1;
            @(posedge clk); while (!arready) @(posedge clk);
            arvalid <= 1'b0;
            for (k = 0; k < r_dly; k = k + 1) @(posedge clk);
            rready <= 1'b1;
            @(posedge clk); while (!rvalid) @(posedge clk);
            data = rdata; resp = rresp;
            rready <= 1'b0;
        end
    endtask
endmodule
