// accel_reg_vseq.svh : class accel_reg_vseq (include trong accel_pkg)
class accel_reg_vseq extends accel_base_vseq;
    `uvm_object_utils(accel_reg_vseq)
    function new(string name = "accel_reg_vseq"); super.new(name); endfunction
    task body();
        uvm_reg_hw_reset_seq rst = uvm_reg_hw_reset_seq::type_id::create("rst");
        uvm_reg_bit_bash_seq bb  = uvm_reg_bit_bash_seq::type_id::create("bb");
        `uvm_info("VSEQ", "RAL: kiem tra gia tri reset cua moi thanh ghi", UVM_LOW)
        rst.model = regs;
        rst.start(null);
        `uvm_info("VSEQ", "RAL: bit-bash (ghi 1 / 0 tung bit, doc lai)", UVM_LOW)
        bb.model = regs;
        bb.start(null);
        regs.SHAPE.H.set(3); regs.SHAPE.W.set(3);
        begin uvm_status_e st; regs.SHAPE.update(st); end
    endtask
endclass
