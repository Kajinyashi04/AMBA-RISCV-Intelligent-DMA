`timescale 1ns/1ps
// =============================================================================
// axi_lite_checker : kiem tra quy tac 2 (valid giu nguyen, payload dung yen)
//   va quy tac 6 (valid = 0 trong reset) tren mot port AXI4-Lite.
//   Viet bang always thuong de chay duoc ca tren iverilog lan Questa Starter.
//   Moi vi pham in "[AXI-CHK <NAME>]" va tang bien errors.
// =============================================================================
module axi_lite_checker #(parameter NAME = "port") (
    input wire        clk, rst_n,
    input wire [31:0] awaddr,  input wire awvalid, input wire awready,
    input wire [31:0] wdata,   input wire [3:0] wstrb, input wire wvalid, input wire wready,
    input wire [1:0]  bresp,   input wire bvalid,  input wire bready,
    input wire [31:0] araddr,  input wire arvalid, input wire arready,
    input wire [31:0] rdata,   input wire [1:0] rresp, input wire rvalid, input wire rready
);
    integer errors = 0;

    reg        p_aw, p_w, p_b, p_ar, p_r;      // "dang cho" o cycle truoc
    reg [31:0] p_awaddr, p_wdata, p_araddr, p_rdata;
    reg [3:0]  p_wstrb;
    reg [1:0]  p_bresp, p_rresp;

    always @(posedge clk) begin
        if (!rst_n) begin
            if (awvalid | wvalid | bvalid | arvalid | rvalid) begin
                errors = errors + 1; $display("[AXI-CHK %s] valid != 0 trong reset", NAME);
            end
            p_aw <= 0; p_w <= 0; p_b <= 0; p_ar <= 0; p_r <= 0;
        end else begin
            if (p_aw && (!awvalid || awaddr !== p_awaddr)) begin
                errors = errors + 1; $display("[AXI-CHK %s] %0t: AW rut valid / doi awaddr truoc handshake", NAME, $time);
            end
            if (p_w && (!wvalid || wdata !== p_wdata || wstrb !== p_wstrb)) begin
                errors = errors + 1; $display("[AXI-CHK %s] %0t: W rut valid / doi wdata,wstrb truoc handshake", NAME, $time);
            end
            if (p_b && (!bvalid || bresp !== p_bresp)) begin
                errors = errors + 1; $display("[AXI-CHK %s] %0t: B rut valid / doi bresp truoc handshake", NAME, $time);
            end
            if (p_ar && (!arvalid || araddr !== p_araddr)) begin
                errors = errors + 1; $display("[AXI-CHK %s] %0t: AR rut valid / doi araddr truoc handshake", NAME, $time);
            end
            if (p_r && (!rvalid || rdata !== p_rdata || rresp !== p_rresp)) begin
                errors = errors + 1; $display("[AXI-CHK %s] %0t: R rut valid / doi rdata truoc handshake", NAME, $time);
            end
            p_aw <= awvalid && !awready;  p_awaddr <= awaddr;
            p_w  <= wvalid  && !wready;   p_wdata  <= wdata;  p_wstrb <= wstrb;
            p_b  <= bvalid  && !bready;   p_bresp  <= bresp;
            p_ar <= arvalid && !arready;  p_araddr <= araddr;
            p_r  <= rvalid  && !rready;   p_rdata  <= rdata;  p_rresp <= rresp;
        end
    end
endmodule
