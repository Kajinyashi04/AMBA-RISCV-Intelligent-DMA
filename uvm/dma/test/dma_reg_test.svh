// dma_reg_test.svh : class dma_reg_test (include trong dma_pkg)
class dma_reg_test extends dma_base_test;
    `uvm_component_utils(dma_reg_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task body();
        dma_reg_vseq s = dma_reg_vseq::type_id::create("s");
        s.env = env; s.start(null);
    endtask
endclass
