// dma_reg_code.svh : class dma_reg_code (include trong dma_pkg)
class dma_reg_code extends uvm_reg;
    `uvm_object_utils(dma_reg_code)
    uvm_reg_field CODE;
    function new(string name = "CODE"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    virtual function void build();
        CODE = uvm_reg_field::type_id::create("CODE");
        CODE.configure(this, 2, 0, "RO", 1, 0, 1, 0, 0);
    endfunction
endclass
