// axi4_slave_cfg.svh : class axi4_slave_cfg (include trong axi4_slave_pkg)
class axi4_slave_cfg extends uvm_object;
    int unsigned arready_pct = 100, awready_pct = 100, wready_pct = 100, rvalid_pct = 100;
    int unsigned max_bdly = 0;
    bit [31:0]   rd_err_lo = 1, rd_err_hi = 0;     // lo > hi: khong co vung loi
    bit [31:0]   wr_err_lo = 1, wr_err_hi = 0;
    `uvm_object_utils(axi4_slave_cfg)
    function new(string name = "axi4_slave_cfg"); super.new(name); endfunction
    function bit rd_err(bit [31:0] a); return a >= rd_err_lo && a <= rd_err_hi; endfunction
    function bit wr_err(bit [31:0] a); return a >= wr_err_lo && a <= wr_err_hi; endfunction
    function void no_err(); rd_err_lo = 1; rd_err_hi = 0; wr_err_lo = 1; wr_err_hi = 0; endfunction
endclass
