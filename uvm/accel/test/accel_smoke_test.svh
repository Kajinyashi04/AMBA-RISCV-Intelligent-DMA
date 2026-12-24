// accel_smoke_test.svh : class accel_smoke_test (include trong accel_pkg)
class accel_smoke_test extends accel_base_test;
    `uvm_component_utils(accel_smoke_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    static function conv_job mk(int h, int w, bit p, bit r, accel_mode_e m, accel_data_e k,
                                int unsigned vin = 100, int unsigned rout = 100, int unsigned dly = 0);
        conv_job j = conv_job::type_id::create($sformatf("j%0dx%0d", h, w));
        j.set_job(h, w, p, r, m, k);
        j.in_valid_pct = vin; j.out_ready_pct = rout; j.axil_dly = dly;
        return j;
    endfunction
    function void add_smoke(accel_job_vseq s);
        s.jobs.push_back(mk(3, 3, 0, 0, MODE_STREAM, DATA_RANDOM));
        s.jobs.push_back(mk(8, 8, 1, 1, MODE_STREAM, DATA_RANDOM, 80, 50, 2));
        s.jobs.push_back(mk(5, 9, 1, 0, MODE_STREAM, DATA_SHIFT, 60, 40));
        s.jobs.push_back(mk(6, 6, 1, 0, MODE_STREAM, DATA_EXTREME, 70, 20));
        s.jobs.push_back(mk(3, 4, 1, 0, MODE_STREAM, DATA_EDGE));
        s.jobs.push_back(mk(4, 5, 1, 1, MODE_PIO, DATA_RANDOM, 100, 100, 1));
    endfunction
    task body();
        accel_job_vseq s = accel_job_vseq::type_id::create("s");
        s.env = env;
        add_smoke(s);
        s.start(null);
    endtask
endclass
