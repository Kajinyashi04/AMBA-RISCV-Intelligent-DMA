// dma_rand_test.svh : class dma_rand_test (include trong dma_pkg)
class dma_rand_test extends dma_base_test;
    `uvm_component_utils(dma_rand_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task body();
        dma_job_vseq s = dma_job_vseq::type_id::create("s");
        int unsigned n = 40;
        void'($value$plusargs("NJOBS=%d", n));
        s.env = env; s.n_rand = n; s.start(null);
    endtask
endclass
