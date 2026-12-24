// =============================================================================
// accel_base_test.svh : cac test (chon bang +UVM_TESTNAME=<ten>)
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
