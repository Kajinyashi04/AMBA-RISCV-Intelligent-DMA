// =============================================================================
// dma_base_vseq.svh : virtual sequence cho DMA
//   dma_base_vseq : tien ich (lap trinh mot lan chay, doi DONE, ...)
//   dma_reg_vseq  : uvm_reg_hw_reset_seq + uvm_reg_bit_bash_seq
//   dma_job_vseq  : chay danh sach lan chay (dinh truoc hoac ngau nhien)
//   dma_err_vseq  : ghi cau hinh / START luc ban, o trong, bo nho tra SLVERR
// =============================================================================
class dma_base_vseq extends uvm_sequence #(uvm_sequence_item);
    `uvm_object_utils(dma_base_vseq)
    dma_env       env;
    dma_reg_block regs;
    function new(string name = "dma_base_vseq"); super.new(name); endfunction

    task pre_body();
        if (env == null) `uvm_fatal("VSEQ", "chua gan env cho virtual sequence")
        regs = env.regs;
    endtask

    task wr(uvm_reg r, uvm_reg_data_t v);
        uvm_status_e st;
        r.write(st, v);
        if (st != UVM_IS_OK) `uvm_error("VSEQ", {"ghi ", r.get_name(), " bi SLVERR"})
    endtask
    task rd(uvm_reg r, output uvm_reg_data_t v);
        uvm_status_e st;
        r.read(st, v);
        if (st != UVM_IS_OK) `uvm_error("VSEQ", {"doc ", r.get_name(), " bi SLVERR"})
    endtask

    // Doi STATUS.DONE (polling nhu firmware). Tra ve STATUS cuoi.
    task wait_done(output uvm_reg_data_t st, input int unsigned max_polls = 100000);
        int unsigned n = 0;
        do begin
            rd(regs.STATUS, st);
            if (++n > max_polls) `uvm_fatal("VSEQ", "doi STATUS.DONE qua lau")
        end while (st[1] == 0);
    endtask

    task setup_mem(dma_job j);
        axi4_slave_cfg c = env.mem.cfg;
        c.arready_pct = j.ready_pct; c.awready_pct = j.ready_pct; c.wready_pct = j.ready_pct;
        c.rvalid_pct = j.rvalid_pct; c.max_bdly = j.max_bdly;
        c.no_err();
        foreach (j.src_data[i]) env.mem.mem.write({j.src[31:2], 2'b00} + 4 * i, j.src_data[i]);
        if (j.err == ERR_READ)  begin c.rd_err_lo = j.err_addr(); c.rd_err_hi = j.err_addr() + 3; end
        if (j.err == ERR_WRITE) begin c.wr_err_lo = j.err_addr(); c.wr_err_hi = j.err_addr() + 3; end
        env.sin.cfg.valid_pct  = j.in_valid_pct;
        env.sout.cfg.ready_pct = j.out_ready_pct;
        env.axil.cfg.max_dly   = j.axil_dly;
    endtask

    task prog_regs(dma_job j);
        wr(regs.SRC, j.src);
        wr(regs.DST, j.dst);
        wr(regs.LEN, j.len);
        if (j.mode == DMA_STREAM) wr(regs.OUT_LEN, j.out_len);
    endtask

    task go(dma_job j);
        wr(regs.CTRL, (j.prio << 3) | (j.mode << 1) | 1);
    endtask

    task finish(dma_job j);
        uvm_reg_data_t st, v;
        wait_done(st);
        // Lan chay dung vi loi: bo phan stream vao con lai
        env.sin.cfg.flush = 1;
        repeat (3) @(posedge env.axil.vif.clk);
        env.sin.cfg.flush = 0;
        if (st[2] != (j.err != ERR_NONE))
            `uvm_error("VSEQ", $sformatf("STATUS.ERR = %0d, mong %0d (%s)", st[2], j.err != ERR_NONE, j.err.name()))
        rd(regs.CODE, v);
        rd(regs.CYCLES, v);
        env.mem.cfg.no_err();
        env.axil.cfg.max_dly = 0;
    endtask

    task run_job(dma_job j);
        `uvm_info("VSEQ", {"lan chay: ", j.convert2string()}, UVM_LOW)
        setup_mem(j);
        prog_regs(j);
        if (j.mode == DMA_STREAM) begin
            axis_packet_seq p = axis_packet_seq::type_id::create("p");
            p.words = j.in_words;
            go(j);
            fork
                if (p.words.size()) p.start(env.sin.sqr);
                finish(j);
            join
        end else begin
            go(j);
            finish(j);
        end
    endtask
endclass
