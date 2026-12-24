// dma_reg_status.svh : class dma_reg_status (include trong dma_pkg)
class dma_reg_status extends uvm_reg;
    `uvm_object_utils(dma_reg_status)
    uvm_reg_field BUSY, DONE, ERR;
    function new(string name = "STATUS"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    virtual function void build();
        BUSY = uvm_reg_field::type_id::create("BUSY");
        DONE = uvm_reg_field::type_id::create("DONE");
        ERR  = uvm_reg_field::type_id::create("ERR");
        BUSY.configure(this, 1, 0, "RO", 1, 0, 1, 0, 0);
        DONE.configure(this, 1, 1, "RO", 1, 0, 1, 0, 0);
        ERR .configure(this, 1, 2, "RO", 1, 0, 1, 0, 0);
    endfunction
endclass
