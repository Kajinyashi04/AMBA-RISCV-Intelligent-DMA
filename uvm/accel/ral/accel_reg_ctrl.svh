// accel_reg_ctrl.svh : class accel_reg_ctrl (include trong accel_pkg)
class accel_reg_ctrl extends uvm_reg;
    `uvm_object_utils(accel_reg_ctrl)
    rand uvm_reg_field START, SRC_PIO, PAD, RELU;
    function new(string name = "CTRL"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    virtual function void build();
        START   = uvm_reg_field::type_id::create("START");
        SRC_PIO = uvm_reg_field::type_id::create("SRC_PIO");
        PAD     = uvm_reg_field::type_id::create("PAD");
        RELU    = uvm_reg_field::type_id::create("RELU");
        //                 parent size lsb access volatile reset has_reset rand indiv
        START  .configure(this, 1, 0, "WO", 0, 0, 1, 0, 0);
        SRC_PIO.configure(this, 1, 1, "RW", 0, 0, 1, 1, 0);
        PAD    .configure(this, 1, 2, "RW", 0, 0, 1, 1, 0);
        RELU   .configure(this, 1, 3, "RW", 0, 0, 1, 1, 0);
        START.set_compare(UVM_NO_CHECK);       // doc luon ra 0
    endfunction
endclass
