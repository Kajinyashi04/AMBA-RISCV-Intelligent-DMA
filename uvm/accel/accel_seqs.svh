// =============================================================================
// accel_seqs.svh : cac virtual sequence (chay tren null sequencer, dieu khien
// cac agent qua handle env). Moi truy cap thanh ghi di qua RAL tru test loi.
//   accel_base_vseq   : tien ich (doi DONE, chay mot job, doc ...)
//   accel_reg_vseq    : uvm_reg_hw_reset_seq + uvm_reg_bit_bash_seq
//   accel_job_vseq    : chay danh sach job (dinh truoc hoac ngau nhien)
//   accel_err_vseq    : truy cap sai luc / sai cho, ghi cau hinh luc ban
// =============================================================================
class accel_base_vseq extends uvm_sequence #(uvm_sequence_item);
    `uvm_object_utils(accel_base_vseq)
    accel_env       env;
    accel_reg_block regs;
    function new(string name = "accel_base_vseq"); super.new(name); endfunction

    task pre_body();
        if (env == null) `uvm_fatal("VSEQ", "chua gan env cho virtual sequence")
        regs = env.regs;
    endtask

    task chk(uvm_status_e st, string what);
        if (st != UVM_IS_OK) `uvm_error("VSEQ", {what, ": bus tra loi SLVERR"})
    endtask

    task wr(uvm_reg r, uvm_reg_data_t v);
        uvm_status_e st;
        r.write(st, v);
        chk(st, {"ghi ", r.get_name()});
    endtask

    task rd(uvm_reg r, output uvm_reg_data_t v);
        uvm_status_e st;
        r.read(st, v);
        chk(st, {"doc ", r.get_name()});
    endtask

    task wait_done(int unsigned max_polls = 200000);
        uvm_reg_data_t v;
        int unsigned n = 0;
        do begin
            rd(regs.STATUS, v);
            if (++n > max_polls) `uvm_fatal("VSEQ", "doi STATUS.DONE qua lau")
        end while (v[1] == 0);
        if (v[0] != 0 || v[5:2] != 7)
            `uvm_error("VSEQ", $sformatf("STATUS sau job = %0h, mong BUSY=0 DONE=1 PHASE=7", v))
    endtask

    task run_job(conv_job j);
        uvm_reg_data_t v;
        `uvm_info("VSEQ", {"job: ", j.convert2string()}, UVM_LOW)
        env.axil.cfg.max_dly      = j.axil_dly;
        env.sin.cfg.valid_pct     = j.in_valid_pct;
        env.sout.cfg.ready_pct    = j.out_ready_pct;
        wr(regs.SHAPE, (j.w << 8) | j.h);
        wr(regs.CTRL,  (j.relu << 3) | (j.pad << 2) | (j.mode << 1) | 1);
        if (j.mode == MODE_STREAM) begin
            axis_packet_seq p = axis_packet_seq::type_id::create("p");
            p.words = j.words;
            fork
                p.start(env.sin.sqr);
                wait_done();
            join
        end else begin
            foreach (j.words[i]) wr(regs.DATA_IN, j.words[i]);
            for (int i = 0; i < j.n_out(); i++) rd(regs.DATA_OUT, v);
            wait_done();
        end
        rd(regs.CYC_COMPUTE, v);           // scoreboard so voi Hout*Wout*9
        rd(regs.CYC_TOTAL, v);
        rd(regs.CYC_WAIT_IN, v);
        rd(regs.CYC_STALL_OUT, v);
        env.axil.cfg.max_dly = 0;
    endtask
endclass

class accel_reg_vseq extends accel_base_vseq;
    `uvm_object_utils(accel_reg_vseq)
    function new(string name = "accel_reg_vseq"); super.new(name); endfunction
    task body();
        uvm_reg_hw_reset_seq rst = uvm_reg_hw_reset_seq::type_id::create("rst");
        uvm_reg_bit_bash_seq bb  = uvm_reg_bit_bash_seq::type_id::create("bb");
        `uvm_info("VSEQ", "RAL: kiem tra gia tri reset cua moi thanh ghi", UVM_LOW)
        rst.model = regs;
        rst.start(null);
        `uvm_info("VSEQ", "RAL: bit-bash (ghi 1 / 0 tung bit, doc lai)", UVM_LOW)
        bb.model = regs;
        bb.start(null);
        regs.SHAPE.H.set(3); regs.SHAPE.W.set(3);
        begin uvm_status_e st; regs.SHAPE.update(st); end
    endtask
endclass

class accel_job_vseq extends accel_base_vseq;
    `uvm_object_utils(accel_job_vseq)
    conv_job     jobs[$];       // job dinh truoc; rong thi sinh ngau nhien
    int unsigned n_rand = 0;
    int unsigned max_pix = 4096;
    function new(string name = "accel_job_vseq"); super.new(name); endfunction
    task body();
        foreach (jobs[i]) run_job(jobs[i]);
        for (int i = 0; i < n_rand; i++) begin
            conv_job j = conv_job::type_id::create($sformatf("rj%0d", i));
            j.max_pix = max_pix;
            if (!j.do_rand()) `uvm_fatal("VSEQ", "randomize job that bai")
            run_job(j);
        end
    endtask
endclass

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
