// accel_vec_test.svh : class accel_vec_test (include trong accel_pkg)
class accel_vec_test extends accel_base_test;
    `uvm_component_utils(accel_vec_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    function void read_hex(string fn, ref bit [31:0] q[$]);
        int fd = $fopen(fn, "r");
        bit [31:0] v;
        if (fd == 0) `uvm_fatal("VEC", {"khong mo duoc ", fn})
        q.delete();
        while ($fscanf(fd, "%h", v) == 1) q.push_back(v);
        $fclose(fd);
    endfunction

    task body();
        string dir = "build/vec/x";
        int fd, h, w, pd, rl, nin, nout;
        conv_job j;
        bit [31:0] exp_py[$], exp_sv[$];
        accel_job_vseq s = accel_job_vseq::type_id::create("s");
        void'($value$plusargs("VEC=%s", dir));
        fd = $fopen({dir, "/cfg.txt"}, "r");
        if (fd == 0) `uvm_fatal("VEC", {"khong mo duoc ", dir, "/cfg.txt"})
        void'($fscanf(fd, "%d %d %d %d %d %d", h, w, pd, rl, nin, nout));
        $fclose(fd);
        j = conv_job::type_id::create("jvec");
        j.h = h; j.w = w; j.pad = pd; j.relu = rl; j.mode = MODE_STREAM;
        j.in_valid_pct = 70; j.out_ready_pct = 60; j.axil_dly = 1;
        read_hex({dir, "/in.hex"}, j.words);
        read_hex({dir, "/exp.hex"}, exp_py);
        accel_ref::conv(h, w, pd, rl, j.words, exp_sv);
        if (exp_sv.size() != exp_py.size() || exp_sv != exp_py)
            `uvm_error("VEC", $sformatf("ref SV khac golden Python (%0d / %0d word)", exp_sv.size(), exp_py.size()))
        else
            `uvm_info("VEC", $sformatf("ref SV = golden Python: %0d word ra giong het (%0dx%0d pad=%0d relu=%0d)",
                      exp_py.size(), h, w, pd, rl), UVM_NONE)
        s.env = env; s.jobs.push_back(j);
        s.start(null);
    endtask
endclass
