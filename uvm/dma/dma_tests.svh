// =============================================================================
// dma_tests.svh : cac test DMA (+UVM_TESTNAME=<ten>)
//   dma_reg_test    RAL: reset + bit-bash
//   dma_smoke_test  8 lan chay dinh truoc: 3 che do, moc 4 KB, PRIO, LEN - OUT_LEN
//   dma_err_test    ghi luc ban, LEN = 0 / le, SLVERR doc / ghi, chay lai sau loi
//   dma_rand_test   +NJOBS=<n> lan chay ngau nhien co rang buoc (mac dinh 40)
//   dma_full_test   reg + err + smoke + rand (lay coverage)
// =============================================================================
class dma_base_test extends uvm_test;
    `uvm_component_utils(dma_base_test)
    dma_env env;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
        env = dma_env::type_id::create("env", this);
    endfunction
    function void end_of_elaboration_phase(uvm_phase phase);
        uvm_top.set_timeout(2s, 0);
    endfunction
    task run_phase(uvm_phase phase);
        phase.raise_objection(this);
        while (env.axil.vif.rst_n !== 1'b1) @(posedge env.axil.vif.clk);
        repeat (2) @(posedge env.axil.vif.clk);
        body();
        repeat (20) @(posedge env.axil.vif.clk);
        phase.drop_objection(this);
    endtask
    virtual task body(); endtask
    function void report_phase(uvm_phase phase);
        uvm_report_server rs = uvm_report_server::get_server();
        int n = rs.get_severity_count(UVM_ERROR) + rs.get_severity_count(UVM_FATAL);
        `uvm_info("TEST", $sformatf("==== %s: %s ====", get_type_name(), n == 0 ? "PASSED" : "FAILED"), UVM_NONE)
    endfunction
endclass

class dma_reg_test extends dma_base_test;
    `uvm_component_utils(dma_reg_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task body();
        dma_reg_vseq s = dma_reg_vseq::type_id::create("s");
        s.env = env; s.start(null);
    endtask
endclass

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

class dma_err_test extends dma_base_test;
    `uvm_component_utils(dma_err_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task body();
        dma_err_vseq s = dma_err_vseq::type_id::create("s");
        s.env = env; s.start(null);
    endtask
endclass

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
