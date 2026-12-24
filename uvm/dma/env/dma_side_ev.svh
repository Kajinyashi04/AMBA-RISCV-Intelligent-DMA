// dma_side_ev.svh : class dma_side_ev (include trong dma_pkg)
class dma_side_ev extends uvm_object;
    time         t_done;          // canh clock ma done_o len 1
    int unsigned hi_total;        // tong so cycle hiprio_o = 1 tu dau mo phong
    `uvm_object_utils(dma_side_ev)
    function new(string name = "dma_side_ev"); super.new(name); endfunction
endclass
