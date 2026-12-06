`timescale 1ns/1ps
// =============================================================================
// tb_accel_soc : firmware sw_test/accel/accel_test.hex chay tren soc_top
//   Do 3 cau hinh (A: CPU tu tinh, B: accelerator + PIO, C: accelerator + DMA)
//   va so ket qua voi golden model (du lieu nhung san trong firmware).
//   Ket qua tai 0x1C000, so cycle tai 0x1C040, DONE tai 0x1C0FC.
// =============================================================================
module tb_accel_soc;
    reg clk = 0, rst_n = 0;
    wire bus_err, debug_done;
    soc_top uut (.clk(clk), .rst_n(rst_n), .bus_err(bus_err), .debug_done(debug_done));
    always #5 clk = ~clk;

    localparam RES = 32'h1C000 >> 2, PERF = 32'h1C040 >> 2, DONE = 32'h1C0FC >> 2;
    localparam MAXC = 4000000;
    reg [8*40-1:0] name [0:5];
    integer i, npass, nfail, cyc;
    real macs_small, macs_big, cpm, a_big;

    initial begin
        name[0] = "A: CPU tu tinh (anh 3x3)";
        name[1] = "B: PIO (anh 3x3)";
        name[2] = "C: DMA (anh 3x3)";
        name[3] = "B: PIO (anh 32x32)";
        name[4] = "C: DMA (anh 32x32)";
        name[5] = "C': DMA PRIO=0 (32x32)";
        for (i = 0; i < 32768; i = i + 1) uut.u_ram.mem[i] = 32'h0;
        $readmemh("sw_test/accel/accel_test.hex", uut.u_ram.mem);
        #20 rst_n = 1;
        cyc = 0;
        while (uut.u_ram.mem[DONE] !== 32'h00C0FFEE && cyc < MAXC) begin @(posedge clk); cyc = cyc + 1; end
        if (cyc >= MAXC) $display("!! TIMEOUT sau %0d cycle", cyc);
        else             $display("Chay xong sau %0d cycle", cyc);
        npass = 0; nfail = 0;
        for (i = 0; i < 6; i = i + 1)
            if (uut.u_ram.mem[RES + i] == 1) begin npass = npass + 1; $display("  C%0d  %-26s PASS  %0d cycle", i, name[i], uut.u_ram.mem[PERF + (i == 5 ? 12 : i)]); end
            else begin nfail = nfail + 1; $display("  C%0d  %-26s FAIL (%0d)", i, name[i], uut.u_ram.mem[RES + i]); end
        macs_small = 1.0 * 16 * 144;                  // 3x3 khong padding: 1 diem ra
        macs_big   = 32.0 * 32 * 16 * 144;
        cpm   = uut.u_ram.mem[PERF + 0] / macs_small;
        a_big = cpm * macs_big;
        $display("  Anh 32x32x16 (padding same, 2.36 trieu MAC):");
        $display("    A (ngoai suy %0.1f cycle/MAC) = %0.0f cycle", cpm, a_big);
        $display("    B = %0d cycle  (accelerator ban %0d, cho du lieu vao %0d)",
                 uut.u_ram.mem[PERF + 3], uut.u_ram.mem[PERF + 10], uut.u_ram.mem[PERF + 11]);
        $display("    C = %0d cycle  (accelerator ban %0d: tinh %0d, cho vao %0d, nghen ra %0d; DMA %0d)",
                 uut.u_ram.mem[PERF + 4], uut.u_ram.mem[PERF + 5], uut.u_ram.mem[PERF + 6],
                 uut.u_ram.mem[PERF + 7], uut.u_ram.mem[PERF + 8], uut.u_ram.mem[PERF + 9]);
        $display("    C' (DMA khong PRIO, CPU polling chia bus) = %0d cycle  (accelerator ban %0d, cho vao %0d)",
                 uut.u_ram.mem[PERF + 12], uut.u_ram.mem[PERF + 13], uut.u_ram.mem[PERF + 14]);
        $display("    Tang toc: A/C = %0.0fx, B/C = %0.1fx, utilization mang (C) = %0.1f%%",
                 a_big / uut.u_ram.mem[PERF + 4], 1.0 * uut.u_ram.mem[PERF + 3] / uut.u_ram.mem[PERF + 4],
                 100.0 * uut.u_ram.mem[PERF + 6] / uut.u_ram.mem[PERF + 5]);
        $display("== Tong: %0d PASS / %0d FAIL, bus_err (CPU) = %0d ==", npass, nfail, bus_err);
        $finish;
    end
endmodule
