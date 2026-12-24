// axis_monitor.svh : class axis_monitor (include trong axis_agent_pkg)
class axis_monitor extends uvm_monitor;
    virtual axis_if vif;
    uvm_analysis_port #(axis_item) ap;
    int unsigned n_words;
    `uvm_component_utils(axis_monitor)
    function new(string name, uvm_component parent);
        super.new(name, parent);
        ap = new("ap", this);
    endfunction
    task run_phase(uvm_phase phase);
        int unsigned stall = 0, gap = 0;
        axis_item t;
        forever begin
            @(posedge vif.clk);
            if (!vif.rst_n) begin stall = 0; gap = 0; continue; end
            if (vif.tvalid && vif.tready) begin
                t = axis_item::type_id::create("w");
                t.data.push_back(vif.tdata);
                t.stall = stall; t.gap = gap;
                stall = 0; gap = 0;
                n_words++;
                ap.write(t);
            end else if (vif.tvalid) stall++;
            else if (vif.tready) gap++;
        end
    endtask
endclass
