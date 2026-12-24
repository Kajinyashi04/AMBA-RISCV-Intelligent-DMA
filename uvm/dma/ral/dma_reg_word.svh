// dma_reg_word.svh : class dma_reg_word (include trong dma_pkg)
class dma_reg_word extends uvm_reg;
    `uvm_object_utils(dma_reg_word)
    uvm_reg_field VAL;
    string acc = "RW";
    bit    vol = 0;
    function new(string name = "WORD"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    virtual function void build();
        VAL = uvm_reg_field::type_id::create("VAL");
        VAL.configure(this, 32, 0, acc, vol, 0, 1, acc == "RW", 0);
    endfunction
endclass
