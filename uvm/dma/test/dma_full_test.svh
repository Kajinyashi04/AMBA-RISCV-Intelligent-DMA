// dma_full_test.svh : class dma_full_test (include trong dma_pkg)
class dma_full_test extends dma_smoke_test;
    `uvm_component_utils(dma_full_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task body();
        dma_reg_vseq r = dma_reg_vseq::type_id::create("r");
        dma_err_vseq e = dma_err_vseq::type_id::create("e");
        dma_job_vseq s = dma_job_vseq::type_id::create("s");
        int unsigned n = 100;
        void'($value$plusargs("NJOBS=%d", n));
        r.env = env; r.start(null);
        e.env = env; e.start(null);
        s.env = env; add_smoke(s); s.n_rand = n; s.start(null);
    endtask
endclass
