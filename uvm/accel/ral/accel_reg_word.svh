// accel_reg_word.svh : class accel_reg_word (include trong accel_pkg)
// Thanh ghi 32 bit mot field (DATA_IN, DATA_OUT, CYC_*)
class accel_reg_word extends uvm_reg;
    `uvm_object_utils(accel_reg_word)
    uvm_reg_field VAL;
    string acc = "RO";
    bit    vol = 1;
    function new(string name = "WORD"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    virtual function void build();
        VAL = uvm_reg_field::type_id::create("VAL");
        VAL.configure(this, 32, 0, acc, vol, 0, 1, 0, 0);
    endfunction
endclass
