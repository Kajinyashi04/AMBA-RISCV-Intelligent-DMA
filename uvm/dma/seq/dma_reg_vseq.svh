// dma_reg_vseq.svh : class dma_reg_vseq (include trong dma_pkg)
class dma_reg_vseq extends dma_base_vseq;
    `uvm_object_utils(dma_reg_vseq)
    function new(string name = "dma_reg_vseq"); super.new(name); endfunction
    task body();
        uvm_reg_hw_reset_seq rst = uvm_reg_hw_reset_seq::type_id::create("rst");
        uvm_reg_bit_bash_seq bb  = uvm_reg_bit_bash_seq::type_id::create("bb");
        `uvm_info("VSEQ", "RAL: gia tri reset", UVM_LOW)
        rst.model = regs; rst.start(null);
        `uvm_info("VSEQ", "RAL: bit-bash", UVM_LOW)
        bb.model = regs; bb.start(null);
    endtask
endclass
