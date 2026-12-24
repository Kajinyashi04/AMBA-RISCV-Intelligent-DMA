// dma_err_test.svh : class dma_err_test (include trong dma_pkg)
class dma_err_test extends dma_base_test;
    `uvm_component_utils(dma_err_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task body();
        dma_err_vseq s = dma_err_vseq::type_id::create("s");
        s.env = env; s.start(null);
    endtask
endclass
