// axi4_slave_driver.svh : class axi4_slave_driver (include trong axi4_slave_pkg)
class axi4_slave_driver extends uvm_component;
    virtual axi4_if vif;
    axi4_slave_cfg  cfg;
    axi4_mem        mem;
    wbeat_t         wq[$];
    `uvm_component_utils(axi4_slave_driver)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    function bit coin(int unsigned pct); return $urandom_range(99, 0) < pct; endfunction

    task run_phase(uvm_phase phase);
        vif.arready <= 0; vif.awready <= 0; vif.wready <= 0;
        vif.rvalid <= 0; vif.rlast <= 0; vif.rdata <= 0; vif.rresp <= 0;
        vif.bvalid <= 0; vif.bresp <= 0;
        @(posedge vif.clk);
        while (!vif.rst_n) @(posedge vif.clk);
        fork
            read_thread();
            w_thread();
            aw_thread();
        join
    endtask

    task read_thread();
        bit [31:0] a;
        bit [7:0]  n;
        forever begin
            // AR: arready ngau nhien moi cycle (co the bat truoc khi co arvalid)
            vif.arready <= coin(cfg.arready_pct);
            @(posedge vif.clk);
            if (!(vif.arvalid && vif.arready)) continue;
            a = vif.araddr; n = vif.arlen;
            vif.arready <= 0;
            for (int i = 0; i <= n; i++) begin
                while (!coin(cfg.rvalid_pct)) begin vif.rvalid <= 0; @(posedge vif.clk); end
                vif.rvalid <= 1;
                vif.rdata  <= mem.read(a + 4 * i);
                vif.rresp  <= cfg.rd_err(a + 4 * i) ? 2'b10 : 2'b00;
                vif.rlast  <= (i == n);
                do @(posedge vif.clk); while (!vif.rready);
            end
            vif.rvalid <= 0; vif.rlast <= 0;
        end
    endtask

    task w_thread();
        forever begin
            vif.wready <= (wq.size() < 16) && coin(cfg.wready_pct);
            @(posedge vif.clk);
            if (vif.wvalid && vif.wready) begin
                wbeat_t b;
                b.d = vif.wdata; b.s = vif.wstrb; b.last = vif.wlast;
                wq.push_back(b);
            end
        end
    endtask

    task aw_thread();
        bit [31:0] a;
        bit [7:0]  n;
        bit        err;
        forever begin
            vif.awready <= coin(cfg.awready_pct);
            @(posedge vif.clk);
            if (!(vif.awvalid && vif.awready)) continue;
            a = vif.awaddr; n = vif.awlen; err = 0;
            vif.awready <= 0;
            for (int i = 0; i <= n; i++) begin
                wbeat_t b;
                while (wq.size() == 0) @(posedge vif.clk);
                b = wq.pop_front();
                if (cfg.wr_err(a + 4 * i)) err = 1;
                else mem.write(a + 4 * i, b.d, b.s);
            end
            repeat ($urandom_range(cfg.max_bdly, 0)) @(posedge vif.clk);
            vif.bvalid <= 1; vif.bresp <= err ? 2'b10 : 2'b00;
            do @(posedge vif.clk); while (!vif.bready);
            vif.bvalid <= 0;
        end
    endtask
endclass
