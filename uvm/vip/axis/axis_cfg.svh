// axis_cfg.svh : class axis_cfg (include trong axis_agent_pkg)
class axis_cfg extends uvm_object;
    int unsigned valid_pct = 100;
    int unsigned ready_pct = 100;
    bit          flush = 0;
    `uvm_object_utils(axis_cfg)
    function new(string name = "axis_cfg"); super.new(name); endfunction
endclass
