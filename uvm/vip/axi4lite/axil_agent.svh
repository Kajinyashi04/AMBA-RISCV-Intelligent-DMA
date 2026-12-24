// axil_agent.svh : class axil_agent (include trong axil_agent_pkg)
class axil_agent extends uvm_agent;
    axil_driver    drv;
    axil_monitor   mon;
    axil_sequencer sqr;
    axil_cfg       cfg;
    virtual axil_if vif;
    `uvm_component_utils(axil_agent)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    function void build_phase(uvm_phase phase);
        if (!uvm_config_db #(virtual axil_if)::get(this, "", "vif", vif))
            `uvm_fatal("NOVIF", "axil_agent: chua dat vif")
        if (!uvm_config_db #(axil_cfg)::get(this, "", "cfg", cfg)) cfg = axil_cfg::type_id::create("cfg");
        mon = axil_monitor::type_id::create("mon", this);
        drv = axil_driver::type_id::create("drv", this);
        sqr = axil_sequencer::type_id::create("sqr", this);
    endfunction

    function void connect_phase(uvm_phase phase);
        mon.vif = vif;
        drv.vif = vif;
        drv.cfg = cfg;
        drv.seq_item_port.connect(sqr.seq_item_export);
    endfunction
endclass
