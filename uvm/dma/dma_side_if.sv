`timescale 1ns/1ps
// dma_side_if : tin hieu phu cua DMA (hiprio_o = BUSY && PRIO, done_o = STATUS.DONE)
interface dma_side_if (input logic clk, input logic rst_n);
    logic hiprio, done;
endinterface
