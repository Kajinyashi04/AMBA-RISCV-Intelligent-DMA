// accel_rand_test.svh : class accel_rand_test (include trong accel_pkg)
class accel_rand_test extends accel_base_test;
    `uvm_component_utils(accel_rand_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task body();
        accel_job_vseq s = accel_job_vseq::type_id::create("s");
        int unsigned n = 40;
        void'($value$plusargs("NJOBS=%d", n));
        s.env = env; s.n_rand = n;
        s.start(null);
    endtask
endclass
