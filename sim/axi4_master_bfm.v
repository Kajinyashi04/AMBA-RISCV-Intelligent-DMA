`timescale 1ns/1ps
// =============================================================================
// axi4_master_bfm : master AXI4 gia lap cho testbench (khong synthesize)
//   - write / read: 1 beat (AxLEN = 0), giong axi_lite_master_bfm
//   - write_burst(addr, n, resp): ghi n beat (1..256) lay tu wbuf[0..n-1]
//   - read_burst (addr, n, resp): doc n beat vao rbuf[0..n-1]; resp = OR cac rresp;
//     last_err = 1 neu RLAST sai vi tri
//   Do tre: aw_dly / w_dly / b_dly / r_dly nhu BFM cu; w_gap / r_gap (0..100) la
//   xac suat (%) ngat valid W / ready R giua cac beat de thu back-pressure.
// =============================================================================
module axi4_master_bfm (
    input  wire        clk,
    output reg  [31:0] awaddr,
    output reg  [7:0]  awlen,
    output reg         awvalid,
    input  wire        awready,
    output reg  [31:0] wdata,
    output reg  [3:0]  wstrb,
    output reg         wlast,
    output reg         wvalid,
    input  wire        wready,
    input  wire [1:0]  bresp,
    input  wire        bvalid,
    output reg         bready,
    output reg  [31:0] araddr,
    output reg  [7:0]  arlen,
    output reg         arvalid,
    input  wire        arready,
    input  wire [31:0] rdata,
    input  wire [1:0]  rresp,
    input  wire        rlast,
    input  wire        rvalid,
    output reg         rready
);
    integer aw_dly = 0, w_dly = 0, b_dly = 0, r_dly = 0, w_gap = 0, r_gap = 0;
    reg [31:0] wbuf [0:255];
    reg [31:0] rbuf [0:255];
    reg        last_err;

    initial begin
        awaddr = 0; awlen = 0; awvalid = 0; wdata = 0; wstrb = 0; wlast = 0; wvalid = 0; bready = 0;
        araddr = 0; arlen = 0; arvalid = 0; rready = 0; last_err = 0;
    end

    task write_burst(input [31:0] addr, input integer n, output [1:0] resp);
        integer k, b;
        begin
            fork
                begin
                    for (k = 0; k < aw_dly; k = k + 1) @(posedge clk);
                    awaddr <= addr; awlen <= n - 1; awvalid <= 1'b1;
                    @(posedge clk); while (!awready) @(posedge clk);
                    awvalid <= 1'b0;
                end
                begin
                    for (k = 0; k < w_dly; k = k + 1) @(posedge clk);
                    for (b = 0; b < n; b = b + 1) begin
                        while ($urandom_range(0, 99) < w_gap) begin wvalid <= 1'b0; @(posedge clk); end
                        wdata <= wbuf[b]; wstrb <= 4'hF; wlast <= (b == n - 1); wvalid <= 1'b1;
                        @(posedge clk); while (!wready) @(posedge clk);
                    end
                    wvalid <= 1'b0; wlast <= 1'b0;
                end
            join
            for (k = 0; k < b_dly; k = k + 1) @(posedge clk);
            bready <= 1'b1;
            @(posedge clk); while (!bvalid) @(posedge clk);
            resp = bresp;
            bready <= 1'b0;
        end
    endtask

    task read_burst(input [31:0] addr, input integer n, output [1:0] resp);
        integer k, b;
        begin
            araddr <= addr; arlen <= n - 1; arvalid <= 1'b1;
            @(posedge clk); while (!arready) @(posedge clk);
            arvalid <= 1'b0;
            for (k = 0; k < r_dly; k = k + 1) @(posedge clk);
            resp = 2'b00; last_err = 0;
            for (b = 0; b < n; b = b + 1) begin
                while ($urandom_range(0, 99) < r_gap) begin rready <= 1'b0; @(posedge clk); end
                rready <= 1'b1;
                @(posedge clk); while (!rvalid) @(posedge clk);
                rbuf[b] = rdata; resp = resp | rresp;
                if (rlast !== (b == n - 1)) last_err = 1;
            end
            rready <= 1'b0;
        end
    endtask

    // 1 beat, voi wstrb tuy y
    task write(input [31:0] addr, input [31:0] data, input [3:0] strb, output [1:0] resp);
        integer k;
        begin
            fork
                begin
                    for (k = 0; k < aw_dly; k = k + 1) @(posedge clk);
                    awaddr <= addr; awlen <= 8'd0; awvalid <= 1'b1;
                    @(posedge clk); while (!awready) @(posedge clk);
                    awvalid <= 1'b0;
                end
                begin
                    for (k = 0; k < w_dly; k = k + 1) @(posedge clk);
                    wdata <= data; wstrb <= strb; wlast <= 1'b1; wvalid <= 1'b1;
                    @(posedge clk); while (!wready) @(posedge clk);
                    wvalid <= 1'b0; wlast <= 1'b0;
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
        begin
            read_burst(addr, 1, resp);
            data = rbuf[0];
        end
    endtask
endmodule
