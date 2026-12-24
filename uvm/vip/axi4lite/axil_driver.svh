// axil_driver.svh : class axil_driver (include trong axil_agent_pkg)
class axil_driver extends uvm_driver #(axil_item);
    virtual axil_if vif;
    axil_cfg        cfg;
    `uvm_component_utils(axil_driver)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    function int unsigned dly();
        return (cfg == null || cfg.max_dly == 0) ? 0 : $urandom_range(cfg.max_dly, 0);
    endfunction

    task run_phase(uvm_phase phase);
        vif.awvalid <= 0; vif.wvalid <= 0; vif.bready <= 0;
        vif.arvalid <= 0; vif.rready <= 0;
        vif.awaddr <= 0; vif.wdata <= 0; vif.wstrb <= 0; vif.araddr <= 0;
        @(posedge vif.clk);
        while (!vif.rst_n) @(posedge vif.clk);
        forever begin
            seq_item_port.get_next_item(req);
            if (req.kind == AXIL_WRITE) do_write(req); else do_read(req);
            seq_item_port.item_done();
        end
    endtask

    task do_write(axil_item t);
        int unsigned d_aw = dly(), d_w = dly(), d_b = dly();
        fork
            begin
                repeat (d_aw) @(posedge vif.clk);
                vif.awaddr <= t.addr; vif.awvalid <= 1;
                do @(posedge vif.clk); while (!vif.awready);
                vif.awvalid <= 0;
            end
            begin
                repeat (d_w) @(posedge vif.clk);
                vif.wdata <= t.data; vif.wstrb <= t.strb; vif.wvalid <= 1;
                do @(posedge vif.clk); while (!vif.wready);
                vif.wvalid <= 0;
            end
        join
        repeat (d_b) @(posedge vif.clk);
        vif.bready <= 1;
        do @(posedge vif.clk); while (!vif.bvalid);
        t.resp = vif.bresp;
        vif.bready <= 0;
    endtask

    task do_read(axil_item t);
        int unsigned d_ar = dly(), d_r = dly();
        repeat (d_ar) @(posedge vif.clk);
        vif.araddr <= t.addr; vif.arvalid <= 1;
        do @(posedge vif.clk); while (!vif.arready);
        vif.arvalid <= 0;
        repeat (d_r) @(posedge vif.clk);
        vif.rready <= 1;
        do @(posedge vif.clk); while (!vif.rvalid);
        t.data = vif.rdata; t.resp = vif.rresp;
        vif.rready <= 0;
    endtask
endclass
