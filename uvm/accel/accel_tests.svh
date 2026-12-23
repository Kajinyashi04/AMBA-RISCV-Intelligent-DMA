// =============================================================================
// accel_tests.svh : cac test (chon bang +UVM_TESTNAME=<ten>)
//   accel_reg_test    RAL: reset + bit-bash
//   accel_smoke_test  6 job dinh truoc (stream / PIO, PAD, RELU, du lieu bien)
//   accel_err_test    truy cap sai luc, ghi cau hinh luc ban
//   accel_rand_test   +NJOBS=<n> job ngau nhien co rang buoc (mac dinh 40)
//   accel_vec_test    +VEC=<thu muc> chay vector tu model/conv_golden.py, so them
//                     voi exp.hex -> chung minh ref SV = golden Python
//   accel_full_test   reg + err + smoke + rand (dung de lay coverage)
//   +SEED khong can: dung seed cua trinh mo phong (Questa -sv_seed, Verilator +verilator+seed+)
// =============================================================================
class accel_base_test extends uvm_test;
    `uvm_component_utils(accel_base_test)
    accel_env env;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    function void build_phase(uvm_phase phase);
        env = accel_env::type_id::create("env", this);
    endfunction

    function void end_of_elaboration_phase(uvm_phase phase);
        uvm_top.set_timeout(2s, 0);
        if (uvm_report_enabled(UVM_HIGH)) uvm_top.print_topology();
    endfunction

    task run_phase(uvm_phase phase);
        phase.raise_objection(this);
        wait_reset();
        body();
        repeat (20) @(posedge env.axil.vif.clk);
        phase.drop_objection(this);
    endtask

    task wait_reset();
        while (env.axil.vif.rst_n !== 1'b1) @(posedge env.axil.vif.clk);
        repeat (2) @(posedge env.axil.vif.clk);
    endtask

    virtual task body(); endtask

    function void start_vseq_cfg(accel_base_vseq s); s.env = env; endfunction

    function void report_phase(uvm_phase phase);
        uvm_report_server rs = uvm_report_server::get_server();
        int n = rs.get_severity_count(UVM_ERROR) + rs.get_severity_count(UVM_FATAL);
        `uvm_info("TEST", $sformatf("==== %s: %s ====", get_type_name(), n == 0 ? "PASSED" : "FAILED"), UVM_NONE)
    endfunction
endclass

class accel_reg_test extends accel_base_test;
    `uvm_component_utils(accel_reg_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task body();
        accel_reg_vseq s = accel_reg_vseq::type_id::create("s");
        s.env = env; s.start(null);
    endtask
endclass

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

class accel_err_test extends accel_base_test;
    `uvm_component_utils(accel_err_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task body();
        accel_err_vseq s = accel_err_vseq::type_id::create("s");
        s.env = env; s.start(null);
    endtask
endclass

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
