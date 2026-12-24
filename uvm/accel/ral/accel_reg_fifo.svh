// accel_reg_fifo.svh : class accel_reg_fifo (include trong accel_pkg)
class accel_reg_fifo extends uvm_reg;
    `uvm_object_utils(accel_reg_fifo)
    uvm_reg_field IN_RDY, OUT_VLD;
    function new(string name = "FIFO"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    virtual function void build();
        IN_RDY  = uvm_reg_field::type_id::create("IN_RDY");
        OUT_VLD = uvm_reg_field::type_id::create("OUT_VLD");
        IN_RDY .configure(this, 1, 0, "RO", 1, 0, 1, 0, 0);
        OUT_VLD.configure(this, 1, 1, "RO", 1, 0, 1, 0, 0);
    endfunction
endclass
