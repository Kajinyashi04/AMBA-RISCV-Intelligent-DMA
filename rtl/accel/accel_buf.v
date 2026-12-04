`timescale 1ns/1ps
// =============================================================================
// accel_buf : bo dem anh 4096 x 128 bit (mot dong = mot pixel du 16 kenh)
//   Viet theo mau RAM 2 cong don gian de Quartus suy ra M9K:
//   - ghi dong bo (we, wa, wd)
//   - doc dong bo tre 1 cycle, co re lam clock enable cho thanh ghi doc
//     (re = 0 thi rd giu nguyen, dung cho back-pressure)
// =============================================================================
module accel_buf #(
    parameter DEPTH = 4096,
    parameter AW    = 12
) (
    input  wire          clk,
    input  wire          we,
    input  wire [AW-1:0] wa,
    input  wire [127:0]  wd,
    input  wire          re,
    input  wire [AW-1:0] ra,
    output reg  [127:0]  rd
);
    reg [127:0] mem [0:DEPTH-1];
    always @(posedge clk) begin
        if (we) mem[wa] <= wd;
        if (re) rd <= mem[ra];
    end
endmodule
