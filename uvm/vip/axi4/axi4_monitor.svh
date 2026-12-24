// axi4_monitor.svh : class axi4_monitor (include trong axi4_slave_pkg)
class axi4_monitor extends uvm_monitor;
    virtual axi4_if vif;
    uvm_analysis_port #(axi4_burst) ap;
    int unsigned n_rd_bursts, n_wr_bursts, n_errs;
    int unsigned r_gap, w_stall;     // cycle slave chua co rvalid / chua co wready (trong burst)
    `uvm_component_utils(axi4_monitor)
    function new(string name, uvm_component parent);
        super.new(name, parent);
        ap = new("ap", this);
    endfunction

    function void perr(string m);
        n_errs++;
        `uvm_error("AXI4MON", m)
    endfunction

    task run_phase(uvm_phase phase);
        axi4_burst rq[$], awq[$], wdone[$];
        wbeat_t    wb[$];
        int unsigned ar_st = 0, aw_st = 0;
        forever begin
            @(posedge vif.clk);
            if (!vif.rst_n) continue;
            // ---- AR / R ----
            if (vif.arvalid && !vif.arready) ar_st++;
            if (vif.arvalid && vif.arready) begin
                axi4_burst b = axi4_burst::type_id::create("rd");
                b.kind = AXI4_READ; b.addr = vif.araddr; b.len = vif.arlen; b.stall = ar_st;
                ar_st = 0;
                rq.push_back(b);
            end
            if (rq.size() && !vif.rvalid) r_gap++;
            if (vif.rvalid && vif.rready) begin
                if (rq.size() == 0) perr("beat R khi khong co burst doc nao");
                else begin
                    axi4_burst b = rq[0];
                    b.data.push_back(vif.rdata); b.resp.push_back(vif.rresp);
                    if (vif.rlast != (b.data.size() == b.len + 1))
                        perr($sformatf("rlast sai o beat %0d / %0d (burst @%08h)", b.data.size(), b.len + 1, b.addr));
                    if (b.data.size() == b.len + 1) begin
                        void'(rq.pop_front());
                        n_rd_bursts++;
                        ap.write(b);
                    end
                end
            end
            // ---- AW / W / B ----
            if (vif.awvalid && !vif.awready) aw_st++;
            if (vif.wvalid && !vif.wready) w_stall++;
            if (vif.awvalid && vif.awready) begin
                axi4_burst b = axi4_burst::type_id::create("wr");
                b.kind = AXI4_WRITE; b.addr = vif.awaddr; b.len = vif.awlen; b.stall = aw_st;
                aw_st = 0;
                awq.push_back(b);
            end
            if (vif.wvalid && vif.wready) begin
                wbeat_t x;
                x.d = vif.wdata; x.s = vif.wstrb; x.last = vif.wlast;
                wb.push_back(x);
            end
            // Ghep beat W vao burst AW dau hang
            while (awq.size() && wb.size()) begin
                axi4_burst b = awq[0];
                wbeat_t x = wb.pop_front();
                b.data.push_back(x.d); b.strb.push_back(x.s);
                if (x.last != (b.data.size() == b.len + 1))
                    perr($sformatf("wlast sai o beat %0d / %0d (burst @%08h)", b.data.size(), b.len + 1, b.addr));
                if (b.data.size() == b.len + 1) begin
                    void'(awq.pop_front());
                    wdone.push_back(b);
                end
            end
            if (vif.bvalid && vif.bready) begin
                if (wdone.size() == 0) perr("B khi chua du beat W cua burst nao");
                else begin
                    axi4_burst b = wdone.pop_front();
                    b.resp.push_back(vif.bresp);
                    n_wr_bursts++;
                    ap.write(b);
                end
            end
        end
    endtask
endclass
