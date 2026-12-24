// accel_reg_test.svh : class accel_reg_test (include trong accel_pkg)
class accel_reg_test extends accel_base_test;
    `uvm_component_utils(accel_reg_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task body();
        accel_reg_vseq s = accel_reg_vseq::type_id::create("s");
        s.env = env; s.start(null);
    endtask
endclass
