// axis_master_driver.svh : class axis_master_driver (include trong axis_agent_pkg)
class axis_master_driver extends uvm_driver #(axis_item);
    virtual axis_if vif;
    axis_cfg        cfg;
    `uvm_component_utils(axis_master_driver)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    task run_phase(uvm_phase phase);
        vif.tvalid <= 0; vif.tdata <= 0;
        @(posedge vif.clk);
        while (!vif.rst_n) @(posedge vif.clk);
        forever begin
            seq_item_port.get_next_item(req);
            foreach (req.data[i]) begin
                if (cfg.flush) break;
                while ($urandom_range(99, 0) >= cfg.valid_pct && !cfg.flush) begin
                    vif.tvalid <= 0;
                    @(posedge vif.clk);
                end
                if (cfg.flush) break;
                vif.tdata <= req.data[i]; vif.tvalid <= 1;
                do @(posedge vif.clk); while (!vif.tready && !cfg.flush);
            end
            vif.tvalid <= 0;
            seq_item_port.item_done();
        end
    endtask
endclass
