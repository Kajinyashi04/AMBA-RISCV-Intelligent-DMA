// accel_job_vseq.svh : class accel_job_vseq (include trong accel_pkg)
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
