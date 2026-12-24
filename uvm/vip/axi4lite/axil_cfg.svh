// axil_cfg.svh : class axil_cfg (include trong axil_agent_pkg)
class axil_cfg extends uvm_object;
    int unsigned max_dly = 0;    // tre toi da (cycle) truoc AW / W / bready / rready
    `uvm_object_utils(axil_cfg)
    function new(string name = "axil_cfg"); super.new(name); endfunction
endclass
