// =============================================================================
// accel_base_vseq.svh : cac virtual sequence (chay tren null sequencer, dieu khien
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
