// =============================================================================
// dma_base_test.svh : cac test DMA (+UVM_TESTNAME=<ten>)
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
