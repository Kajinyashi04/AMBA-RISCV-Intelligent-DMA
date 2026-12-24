// accel_err_test.svh : class accel_err_test (include trong accel_pkg)
class accel_err_test extends accel_base_test;
    `uvm_component_utils(accel_err_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task body();
        accel_err_vseq s = accel_err_vseq::type_id::create("s");
        s.env = env; s.start(null);
    endtask
endclass
