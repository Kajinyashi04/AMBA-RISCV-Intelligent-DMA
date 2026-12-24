// dma_reg_ctrl.svh : class dma_reg_ctrl (include trong dma_pkg)
class dma_reg_ctrl extends uvm_reg;
    `uvm_object_utils(dma_reg_ctrl)
    uvm_reg_field START, MODE, PRIO;
    function new(string name = "CTRL"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    virtual function void build();
        START = uvm_reg_field::type_id::create("START");
        MODE  = uvm_reg_field::type_id::create("MODE");
        PRIO  = uvm_reg_field::type_id::create("PRIO");
        START.configure(this, 1, 0, "WO", 0, 0, 1, 0, 0);
        MODE .configure(this, 2, 1, "WO", 0, 0, 1, 0, 0);
        PRIO .configure(this, 1, 3, "WO", 0, 0, 1, 0, 0);
    endfunction
endclass
