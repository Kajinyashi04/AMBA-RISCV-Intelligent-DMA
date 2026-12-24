// axis_agent.svh : class axis_agent (include trong axis_agent_pkg)
class axis_agent extends uvm_agent;
    bit                is_master = 1;
    axis_master_driver mdrv;
    axis_slave_driver  sdrv;
    axis_sequencer     sqr;
    axis_monitor       mon;
    axis_cfg           cfg;
    virtual axis_if    vif;
    `uvm_component_utils(axis_agent)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    function void build_phase(uvm_phase phase);
        if (!uvm_config_db #(virtual axis_if)::get(this, "", "vif", vif))
            `uvm_fatal("NOVIF", "axis_agent: chua dat vif")
        if (!uvm_config_db #(axis_cfg)::get(this, "", "cfg", cfg)) cfg = axis_cfg::type_id::create("cfg");
        void'(uvm_config_db #(bit)::get(this, "", "is_master", is_master));
        mon = axis_monitor::type_id::create("mon", this);
        if (is_master) begin
            mdrv = axis_master_driver::type_id::create("mdrv", this);
            sqr  = axis_sequencer::type_id::create("sqr", this);
        end else
            sdrv = axis_slave_driver::type_id::create("sdrv", this);
    endfunction

    function void connect_phase(uvm_phase phase);
        mon.vif = vif;
        if (is_master) begin
            mdrv.vif = vif; mdrv.cfg = cfg;
            mdrv.seq_item_port.connect(sqr.seq_item_export);
        end else begin
            sdrv.vif = vif; sdrv.cfg = cfg;
        end
    endfunction
endclass
