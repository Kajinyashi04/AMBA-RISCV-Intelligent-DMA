// accel_err_vseq.svh : class accel_err_vseq (include trong accel_pkg)
class accel_err_vseq extends accel_base_vseq;
    `uvm_object_utils(accel_err_vseq)
    function new(string name = "accel_err_vseq"); super.new(name); endfunction

    // Giao dich tho (khong qua RAL) de xem duoc resp
    task raw(axil_kind_e k, bit [7:0] off, bit [31:0] d, output bit [31:0] rd_d, output bit [1:0] resp);
        axil_single_seq s = axil_single_seq::type_id::create("s");
        s.kind = k; s.addr = 32'h6000_0000 | off; s.data = d;
        s.start(env.axil.sqr);
        rd_d = s.data; resp = s.resp;
    endtask

    task expect_resp(axil_kind_e k, bit [7:0] off, bit [1:0] exp, string what);
        bit [31:0] d; bit [1:0] r;
        raw(k, off, 32'h1234_5678, d, r);
        if (r != exp) `uvm_error("VSEQ", $sformatf("%s: resp = %0d, mong %0d", what, r, exp))
        else `uvm_info("VSEQ", $sformatf("%s: resp = %0d dung", what, r), UVM_LOW)
    endtask

    task body();
        conv_job j;
        uvm_reg_data_t v;
        uvm_status_e st;
        bit [31:0] d; bit [1:0] r;

        // 1. Truy cap khi ranh
        expect_resp(AXIL_WRITE, 8'h10, 2'b10, "ghi DATA_IN khi ranh");
        expect_resp(AXIL_READ,  8'h14, 2'b10, "doc DATA_OUT khi ranh");
        expect_resp(AXIL_READ,  8'h0C, 2'b00, "doc o du tru 0x0C");
        expect_resp(AXIL_READ,  8'h1C, 2'b00, "doc o trong 0x1C");
        expect_resp(AXIL_WRITE, 8'h0C, 2'b00, "ghi o du tru 0x0C");
        expect_resp(AXIL_WRITE, 8'h04, 2'b00, "ghi STATUS (chi doc)");
        expect_resp(AXIL_READ,  8'h10, 2'b00, "doc DATA_IN (chi ghi)");

        // 2. Job stream, doi cau hinh giua chung -> phai bi bo qua
        j = conv_job::type_id::create("j_busy");
        j.set_job(6, 7, 1, 0, MODE_STREAM);
        j.in_valid_pct = 30;
        env.sin.cfg.valid_pct = j.in_valid_pct;
        env.sout.cfg.ready_pct = 100;
        wr(regs.SHAPE, (j.w << 8) | j.h);
        wr(regs.CTRL, (j.pad << 2) | 1);
        begin
            axis_packet_seq p = axis_packet_seq::type_id::create("p");
            p.words = j.words;
            fork
                p.start(env.sin.sqr);
                begin
                    // Ghi luc ban: DUT bo qua, nen sua mirror cua RAL ve gia tri cu
                    wr(regs.SHAPE, 32'h0000_0505);
                    void'(regs.SHAPE.predict((j.w << 8) | j.h));
                    wr(regs.CTRL, 32'h0000_000B);           // START + SRC_PIO + RELU
                    void'(regs.CTRL.predict(j.pad << 2));
                    regs.SHAPE.mirror(st, UVM_CHECK);        // phai van la 7x6
                    regs.CTRL.mirror(st, UVM_CHECK);
                    expect_resp(AXIL_WRITE, 8'h10, 2'b10, "ghi DATA_IN luc job stream");
                    wait_done();
                end
            join
        end
        rd(regs.CYC_COMPUTE, v);

        // 3. Job PIO: ghi DATA_IN thua sau khi nap du anh -> SLVERR
        j = conv_job::type_id::create("j_pio");
        j.set_job(5, 5, 1, 1, MODE_PIO, DATA_EXTREME);
        wr(regs.SHAPE, (j.w << 8) | j.h);
        wr(regs.CTRL, (1 << 3) | (1 << 2) | (1 << 1) | 1);
        foreach (j.words[i]) wr(regs.DATA_IN, j.words[i]);
        expect_resp(AXIL_WRITE, 8'h10, 2'b10, "ghi DATA_IN thua sau khi nap du");
        rd(regs.FIFO, v);
        for (int i = 0; i < j.n_out(); i++) rd(regs.DATA_OUT, v);
        wait_done();
        rd(regs.CYC_COMPUTE, v);
        expect_resp(AXIL_READ, 8'h14, 2'b10, "doc DATA_OUT thua sau job");
        regs.CTRL.mirror(st, UVM_CHECK);
        regs.SHAPE.mirror(st, UVM_CHECK);
    endtask
endclass
