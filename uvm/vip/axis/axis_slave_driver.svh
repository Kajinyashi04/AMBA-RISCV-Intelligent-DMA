// axis_slave_driver.svh : class axis_slave_driver (include trong axis_agent_pkg)
class axis_slave_driver extends uvm_component;
    virtual axis_if vif;
    axis_cfg        cfg;
    `uvm_component_utils(axis_slave_driver)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task run_phase(uvm_phase phase);
        vif.tready <= 0;
        forever begin
            @(posedge vif.clk);
            vif.tready <= vif.rst_n && ($urandom_range(99, 0) < cfg.ready_pct);
        end
    endtask
endclass
