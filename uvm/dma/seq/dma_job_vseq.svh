// dma_job_vseq.svh : class dma_job_vseq (include trong dma_pkg)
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
