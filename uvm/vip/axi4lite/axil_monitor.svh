// axil_monitor.svh : class axil_monitor (include trong axil_agent_pkg)
class axil_monitor extends uvm_monitor;
    virtual axil_if vif;
    uvm_analysis_port #(axil_item) ap;
    int unsigned n_wr, n_rd;
    `uvm_component_utils(axil_monitor)
    function new(string name, uvm_component parent);
        super.new(name, parent);
        ap = new("ap", this);
    endfunction

    task run_phase(uvm_phase phase);
        bit [31:0] aw_a, w_d, ar_a;
        bit [3:0]  w_s;
        time       aw_t, w_t, ar_t;
        axil_item  t;
        forever begin
            @(posedge vif.clk);
            if (!vif.rst_n) continue;
            if (vif.awvalid && vif.awready) begin aw_a = vif.awaddr; aw_t = $time; end
            if (vif.wvalid && vif.wready) begin w_d = vif.wdata; w_s = vif.wstrb; w_t = $time; end
            if (vif.arvalid && vif.arready) begin ar_a = vif.araddr; ar_t = $time; end
            if (vif.bvalid && vif.bready) begin
                t = axil_item::type_id::create("wr");
                t.kind = AXIL_WRITE; t.addr = aw_a; t.data = w_d; t.strb = w_s; t.resp = vif.bresp;
                t.t_req = (aw_t > w_t) ? aw_t : w_t;
                n_wr++;
                ap.write(t);
            end
            if (vif.rvalid && vif.rready) begin
                t = axil_item::type_id::create("rd");
                t.kind = AXIL_READ; t.addr = ar_a; t.data = vif.rdata; t.resp = vif.rresp;
                t.t_req = ar_t;
                n_rd++;
                ap.write(t);
            end
        end
    endtask
endclass
