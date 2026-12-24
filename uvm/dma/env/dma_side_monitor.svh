// dma_side_monitor.svh : class dma_side_monitor (include trong dma_pkg)
class dma_side_monitor extends uvm_monitor;
    `uvm_component_utils(dma_side_monitor)
    virtual dma_side_if vif;
    uvm_analysis_port #(dma_side_ev) ap;
    int unsigned hi_total;
    time         period = 10ns;
    function new(string name, uvm_component parent); super.new(name, parent); ap = new("ap", this); endfunction
    task run_phase(uvm_phase phase);
        bit done_q = 0;
        forever begin
            @(posedge vif.clk);
            if (!vif.rst_n) begin done_q = 0; continue; end
            if (vif.hiprio) hi_total++;
            if (vif.done && !done_q) begin
                dma_side_ev e = dma_side_ev::type_id::create("e");
                e.t_done = $time - period;        // done doi o canh truoc canh dang lay mau
                e.hi_total = hi_total;
                ap.write(e);
            end
            done_q = vif.done;
        end
    endtask
endclass
