// dma_smoke_test.svh : class dma_smoke_test (include trong dma_pkg)
class dma_smoke_test extends dma_base_test;
    `uvm_component_utils(dma_smoke_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    static function dma_job mk(dma_mode_e m, bit [31:0] s, bit [31:0] d, bit [31:0] l, bit [31:0] ol, bit p,
                               int unsigned rdy = 100, int unsigned rv = 100, int unsigned vin = 100,
                               int unsigned rout = 100);
        dma_job j = dma_job::type_id::create("j");
        j.set_job(m, s, d, l, ol, p);
        j.ready_pct = rdy; j.rvalid_pct = rv; j.in_valid_pct = vin; j.out_ready_pct = rout;
        j.max_bdly = (rdy < 100) ? 3 : 0;
        return j;
    endfunction
    function void add_smoke(dma_job_vseq s);
        s.jobs.push_back(mk(DMA_MEMCPY, 32'h0000_0000, 32'h0000_1000, 64, 0, 0));          // 1 burst 16
        s.jobs.push_back(mk(DMA_MEMCPY, 32'h0000_0FE0, 32'h0000_5FF0, 256, 0, 1, 60, 70)); // cat o moc 4 KB
        s.jobs.push_back(mk(DMA_THRESH, 32'h0000_2004, 32'h0000_9000, 100, 0, 0, 50, 50));
        s.jobs.push_back(mk(DMA_STREAM, 32'h0000_3000, 32'h0000_A000, 2432, 2432, 1, 100, 100, 80, 50)); // 1 anh 3x3
        s.jobs.push_back(mk(DMA_STREAM, 32'h0000_3000, 32'h0000_B000, 400, 64, 0, 70, 70, 40, 30));   // OUT < LEN
        s.jobs.push_back(mk(DMA_STREAM, 32'h0000_3000, 32'h0000_C000, 40, 400, 0, 70, 70, 100, 100)); // OUT > LEN
        s.jobs.push_back(mk(DMA_STREAM, 32'h0000_3000, 32'h0000_D000, 128, 0, 1));                    // OUT = 0
        s.jobs.push_back(mk(DMA_MEMCPY, 32'h0001_0000, 32'h0001_8000, 16384, 0, 1, 90, 90));
    endfunction
    task body();
        dma_job_vseq s = dma_job_vseq::type_id::create("s");
        s.env = env; add_smoke(s); s.start(null);
    endtask
endclass
