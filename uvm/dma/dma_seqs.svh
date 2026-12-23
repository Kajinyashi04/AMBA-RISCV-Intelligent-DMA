// =============================================================================
// dma_seqs.svh : virtual sequence cho DMA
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

class dma_reg_vseq extends dma_base_vseq;
    `uvm_object_utils(dma_reg_vseq)
    function new(string name = "dma_reg_vseq"); super.new(name); endfunction
    task body();
        uvm_reg_hw_reset_seq rst = uvm_reg_hw_reset_seq::type_id::create("rst");
        uvm_reg_bit_bash_seq bb  = uvm_reg_bit_bash_seq::type_id::create("bb");
        `uvm_info("VSEQ", "RAL: gia tri reset", UVM_LOW)
        rst.model = regs; rst.start(null);
        `uvm_info("VSEQ", "RAL: bit-bash", UVM_LOW)
        bb.model = regs; bb.start(null);
    endtask
endclass

class dma_job_vseq extends dma_base_vseq;
    `uvm_object_utils(dma_job_vseq)
    dma_job      jobs[$];
    int unsigned n_rand = 0;
    function new(string name = "dma_job_vseq"); super.new(name); endfunction
    task body();
        foreach (jobs[i]) run_job(jobs[i]);
        for (int i = 0; i < n_rand; i++) begin
            dma_job j = dma_job::type_id::create($sformatf("rj%0d", i));
            if (!j.do_rand()) `uvm_fatal("VSEQ", "randomize lan chay that bai")
            run_job(j);
        end
    endtask
endclass

class dma_err_vseq extends dma_base_vseq;
    `uvm_object_utils(dma_err_vseq)
    function new(string name = "dma_err_vseq"); super.new(name); endfunction

    task raw(axil_kind_e k, bit [7:0] off, bit [31:0] d, output bit [31:0] rd_d);
        axil_single_seq s = axil_single_seq::type_id::create("s");
        s.kind = k; s.addr = 32'h4000_0000 | off; s.data = d;
        s.start(env.axil.sqr);
        rd_d = s.data;
        if (s.resp != 0) `uvm_error("VSEQ", $sformatf("S1 @%02h tra SLVERR", off))
    endtask

    task body();
        dma_job j;
        uvm_reg_data_t v, st;
        uvm_status_e   s;
        bit [31:0]     d;

        // 1. O trong / thanh ghi chi doc (scoreboard kiem tra gia tri)
        raw(AXIL_READ, 8'h1C, 0, d);
        raw(AXIL_READ, 8'hFC, 0, d);
        raw(AXIL_WRITE, 8'h1C, 32'hFFFF_FFFF, d);
        raw(AXIL_WRITE, 8'h10, 32'hFFFF_FFFF, d);
        raw(AXIL_WRITE, 8'h18, 32'hFFFF_FFFF, d);
        rd(regs.CODE, v);                                   // chua chay lan nao: 0
        raw(AXIL_WRITE, 8'h0C, 32'h0000_0004, d);           // CTRL khong co START: khong chay

        // 2. Doi cau hinh va START lai trong luc chay: phai bi bo qua
        j = dma_job::type_id::create("j_busy");
        j.set_job(DMA_MEMCPY, 32'h0000_1F00, 32'h0000_8000, 32'd1024, 0, 1);
        j.ready_pct = 40;
        setup_mem(j);
        prog_regs(j);
        go(j);
        wr(regs.SRC, 32'h0000_0100);   void'(regs.SRC.predict(j.src));
        wr(regs.LEN, 32'd8);           void'(regs.LEN.predict(j.len));
        wr(regs.DST, 32'h0000_0200);   void'(regs.DST.predict(j.dst));
        wr(regs.OUT_LEN, 32'd16);      void'(regs.OUT_LEN.predict(0));
        wr(regs.CTRL, 32'h0000_0005);                       // START threshold: bo qua
        rd(regs.CODE, v);                                   // dang ban: 1
        regs.SRC.mirror(s, UVM_CHECK);
        regs.LEN.mirror(s, UVM_CHECK);
        finish(j);
        regs.DST.mirror(s, UVM_CHECK);

        // 3. LEN = 0 (khong burst nao) va LEN khong chia het cho 4
        j = dma_job::type_id::create("j_len0");
        j.set_job(DMA_MEMCPY, 32'h0000_0400, 32'h0000_0800, 32'd0);
        run_job(j);
        j = dma_job::type_id::create("j_len7");
        j.set_job(DMA_THRESH, 32'h0000_0403, 32'h0000_0802, 32'd7);
        run_job(j);

        // 4. SLVERR: doc o burst giua, ghi o burst giua, stream doc loi
        j = dma_job::type_id::create("j_rerr");
        j.set_job(DMA_MEMCPY, 32'h0000_2000, 32'h0000_6000, 32'd400, 0, 0, ERR_READ, 37);
        run_job(j);
        rd(regs.CODE, v);                                   // loi: 3
        j = dma_job::type_id::create("j_werr");
        j.set_job(DMA_THRESH, 32'h0000_2000, 32'h0000_6000, 32'd400, 0, 1, ERR_WRITE, 50);
        run_job(j);
        j = dma_job::type_id::create("j_serr");
        j.set_job(DMA_STREAM, 32'h0000_2000, 32'h0000_6000, 32'd256, 32'd256, 0, ERR_READ, 20);
        j.out_ready_pct = 30;
        run_job(j);

        // 5. Sau loi, lan chay binh thuong van dung (ERR duoc xoa khi START)
        j = dma_job::type_id::create("j_after");
        j.set_job(DMA_STREAM, 32'h0000_3FF0, 32'h0000_7FF8, 32'd200, 32'd120, 1);
        run_job(j);
        rd(regs.CODE, v);                                   // xong: 2
    endtask
endclass
