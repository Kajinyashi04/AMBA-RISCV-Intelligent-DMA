`timescale 1ns/1ps
// Testbench chay ISA test (sw_test/isa_test.hex), doc ket qua tai 0xC00, in PASS/FAIL
// Mac dinh chay soc_top. Them +define+STEP2 de chay core + bridge + RAM (buoc 2).
`ifdef STEP2
  `define DUT soc_step2
`else
  `define DUT soc_top
`endif
module tb_isa;
    reg clk = 0, rst_n = 0;
    wire bus_err;
    `DUT uut (.clk(clk), .rst_n(rst_n), .bus_err(bus_err)`ifndef STEP2 , .debug_done()`endif);
    always #5 clk = ~clk;

    localparam RES = 32'hC00 >> 2;
    localparam DONE = 32'hCFC >> 2;
    reg [8*40-1:0] name [0:14];
    integer i, npass, nfail, cyc;

    initial begin
        name[0]="BLT 3<5 nhay";        name[1]="BLT 5<3 khong nhay";
        name[2]="BLT -1<1 nhay";       name[3]="BLTU 0xFFFFFFFF<1 khong";
        name[4]="BGE 5>=3 nhay";       name[5]="BGE -1>=1 khong nhay";
        name[6]="BGEU 0xFFFFFFFF>=1";  name[7]="LUI (s0 != 0)";
        name[8]="AUIPC";               name[9]="JALR (call/ret, &~1, rd=rs1)";
        name[10]="SB/LB/LBU";          name[11]="SH/LH/LHU";
        name[12]="Cycle counter";      name[13]="C: fib(10) de quy";
        name[14]="C: dot int8";
        for (i = 0; i < 32768; i = i + 1) uut.u_ram.mem[i] = 32'h0;
        $readmemh("sw_test/isa_test.hex", uut.u_ram.mem);
        #20 rst_n = 1;
        cyc = 0;
        while (uut.u_ram.mem[DONE] !== 32'h00C0FFEE && cyc < 200000) begin
            @(posedge clk); cyc = cyc + 1;
        end
        if (cyc >= 200000) $display("!! TIMEOUT sau %0d cycle (chuong trinh treo / khong ve den cuoi)", cyc);
        else               $display("Chay xong sau %0d cycle", cyc);
        npass = 0; nfail = 0;
        for (i = 0; i < 15; i = i + 1) begin
            case (uut.u_ram.mem[RES + i])
                32'd1: begin npass = npass + 1; $display("  T%0d  %-30s PASS", i, name[i]); end
                32'd2: begin nfail = nfail + 1; $display("  T%0d  %-30s FAIL", i, name[i]); end
                default: begin nfail = nfail + 1; $display("  T%0d  %-30s KHONG CHAY TOI", i, name[i]); end
            endcase
        end
        $display("== Tong: %0d PASS / %0d FAIL, bus_err = %0d ==", npass, nfail, bus_err);
        $finish;
    end
endmodule
