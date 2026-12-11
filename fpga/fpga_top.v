`timescale 1ns/1ps
// =============================================================================
// fpga_top : boc soc_top cho kit DE10-Standard (Cyclone V SX 5CSXFC6D6F31C6N)
//   - CLOCK_50 : thach anh 50 MHz
//   - KEY[0]   : reset (nhan = reset). Dong bo hoa: assert bat dong bo,
//                nha dong bo 2 tang de tranh metastability khi nha nut
//   - LEDR[0]  : DMA STATUS.DONE (sang khi lan DMA cuoi cua firmware xong)
//   - LEDR[1]  : bus_err (co transaction tra loi loi, dinh toi khi reset)
//   - LEDR[2]  : nhip tim ~1,5 Hz, cho biet clock dang chay
//   Chi dung phan FPGA; khoi HPS (ARM) cua chip khong dung, khong can cau hinh
//   RAM duoc nap san firmware qua tham so RAM_INIT (dat trong soc_fpga.qsf).
// =============================================================================
module fpga_top #(
    parameter RAM_INIT = "../sw_test/accel/accel_test.hex"
) (
    input  wire       CLOCK_50,
    input  wire [0:0] KEY,
    output wire [2:0] LEDR
);
    // Dong bo reset
    reg [1:0] rst_sync;
    always @(posedge CLOCK_50 or negedge KEY[0]) begin
        if (!KEY[0]) rst_sync <= 2'b00;
        else         rst_sync <= {rst_sync[0], 1'b1};
    end
    wire rst_n = rst_sync[1];

    soc_top #(.RAM_INIT(RAM_INIT)) u_soc (
        .clk        (CLOCK_50),
        .rst_n      (rst_n),
        .bus_err    (LEDR[1]),
        .debug_done (LEDR[0])
    );

    reg [24:0] beat;
    always @(posedge CLOCK_50 or negedge rst_n) begin
        if (!rst_n) beat <= 25'd0;
        else        beat <= beat + 25'd1;
    end
    assign LEDR[2] = beat[24];
endmodule
