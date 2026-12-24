// axi4_slave_agent.svh : class axi4_slave_agent (include trong axi4_slave_pkg)
class axi4_slave_agent extends uvm_agent;
    axi4_slave_driver drv;
    axi4_monitor      mon;
    axi4_slave_cfg    cfg;
    axi4_mem          mem;
    virtual axi4_if   vif;
    `uvm_component_utils(axi4_slave_agent)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
        if (!uvm_config_db #(virtual axi4_if)::get(this, "", "vif", vif))
            `uvm_fatal("NOVIF", "axi4_slave_agent: chua dat vif")
        if (cfg == null) cfg = axi4_slave_cfg::type_id::create("cfg");
        if (mem == null) mem = axi4_mem::type_id::create("mem");
        drv = axi4_slave_driver::type_id::create("drv", this);
        mon = axi4_monitor::type_id::create("mon", this);
    endfunction
    function void connect_phase(uvm_phase phase);
        drv.vif = vif; drv.cfg = cfg; drv.mem = mem;
        mon.vif = vif;
    endfunction
endclass
