// accel_full_test.svh : class accel_full_test (include trong accel_pkg)
class accel_full_test extends accel_smoke_test;
    `uvm_component_utils(accel_full_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task body();
        accel_reg_vseq r = accel_reg_vseq::type_id::create("r");
        accel_err_vseq e = accel_err_vseq::type_id::create("e");
        accel_job_vseq s = accel_job_vseq::type_id::create("s");
        int unsigned n = 60;
        void'($value$plusargs("NJOBS=%d", n));
        r.env = env; r.start(null);
        e.env = env; e.start(null);
        s.env = env; add_smoke(s); s.n_rand = n;
        s.start(null);
    endtask
endclass
