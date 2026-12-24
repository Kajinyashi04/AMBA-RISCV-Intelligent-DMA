// accel_reg_shape.svh : class accel_reg_shape (include trong accel_pkg)
class accel_reg_shape extends uvm_reg;
    `uvm_object_utils(accel_reg_shape)
    rand uvm_reg_field H, W;
    function new(string name = "SHAPE"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    virtual function void build();
        H = uvm_reg_field::type_id::create("H");
        W = uvm_reg_field::type_id::create("W");
        H.configure(this, 7, 0, "RW", 0, 3, 1, 1, 0);
        W.configure(this, 7, 8, "RW", 0, 3, 1, 1, 0);
    endfunction
endclass
