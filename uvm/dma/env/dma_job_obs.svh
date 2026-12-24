// dma_job_obs.svh : class dma_job_obs (include trong dma_pkg)
class dma_job_obs extends uvm_object;
    int unsigned mode, prio, n_rd, n_wr, err;     // err: 0 khong, 1 doc, 2 ghi
    bit          misalign, rd_4k, wr_4k;
    bit          thr_128, thr_129;              // nguon co byte dung nguong 128 / 129
    int unsigned r_gap, w_stall, in_gap, out_stall, n_cycles;
    `uvm_object_utils(dma_job_obs)
    function new(string name = "dma_job_obs"); super.new(name); endfunction
endclass
