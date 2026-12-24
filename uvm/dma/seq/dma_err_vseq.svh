// dma_err_vseq.svh : class dma_err_vseq (include trong dma_pkg)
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
