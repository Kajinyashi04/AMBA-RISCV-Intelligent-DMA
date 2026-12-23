// =============================================================================
// axi4_slave_pkg : agent UVM dong vai bo nho AXI4 slave (cho DMA, va sau nay
// cho cac master AXI4 khac)
//   axi4_mem          bo nho thua (mang ket hop theo word). O chua ghi doc ra
//                     mau co dinh theo dia chi, nen scoreboard doan truoc duoc.
//   axi4_slave_cfg    xac suat arready / awready / wready / rvalid moi cycle (%),
//                     tre toi da truoc bvalid, vung dia chi tra SLVERR (doc / ghi)
//   axi4_slave_driver phan ung (khong can sequence): AR -> cac beat R tu bo nho
//                     (rlast o beat cuoi); W nhan doc lap voi AW (W co the den
//                     truoc AW), AW lay du beat W -> ghi bo nho -> B
//   axi4_monitor      gom tung burst (dia chi, len, du lieu, resp) gui qua `ap`,
//                     kiem tra wlast / rlast dung vi tri, so cycle bi ep
// =============================================================================
`include "uvm_macros.svh"

package axi4_slave_pkg;
    import uvm_pkg::*;

    class axi4_mem extends uvm_object;
        bit [31:0] m[bit [29:0]];
        `uvm_object_utils(axi4_mem)
        function new(string name = "axi4_mem"); super.new(name); endfunction
        static function bit [31:0] dflt(bit [31:0] a);
            return {a[15:0] ^ 16'h5A5A, ~a[15:2], 2'b01};
        endfunction
        function bit [31:0] read(bit [31:0] a);
            return m.exists(a[31:2]) ? m[a[31:2]] : dflt({a[31:2], 2'b00});
        endfunction
        function void write(bit [31:0] a, bit [31:0] d, bit [3:0] strb = 4'hF);
            bit [31:0] v = read(a);
            for (int b = 0; b < 4; b++) if (strb[b]) v[8*b +: 8] = d[8*b +: 8];
            m[a[31:2]] = v;
        endfunction
    endclass

    class axi4_slave_cfg extends uvm_object;
        int unsigned arready_pct = 100, awready_pct = 100, wready_pct = 100, rvalid_pct = 100;
        int unsigned max_bdly = 0;
        bit [31:0]   rd_err_lo = 1, rd_err_hi = 0;     // lo > hi: khong co vung loi
        bit [31:0]   wr_err_lo = 1, wr_err_hi = 0;
        `uvm_object_utils(axi4_slave_cfg)
        function new(string name = "axi4_slave_cfg"); super.new(name); endfunction
        function bit rd_err(bit [31:0] a); return a >= rd_err_lo && a <= rd_err_hi; endfunction
        function bit wr_err(bit [31:0] a); return a >= wr_err_lo && a <= wr_err_hi; endfunction
        function void no_err(); rd_err_lo = 1; rd_err_hi = 0; wr_err_lo = 1; wr_err_hi = 0; endfunction
    endclass

    typedef enum bit { AXI4_READ = 1'b0, AXI4_WRITE = 1'b1 } axi4_kind_e;

    class axi4_burst extends uvm_sequence_item;
        axi4_kind_e  kind;
        bit [31:0]   addr;
        bit [7:0]    len;               // so beat - 1
        bit [31:0]   data[$];
        bit [3:0]    strb[$];
        bit [1:0]    resp[$];           // doc: moi beat; ghi: 1 phan tu (bresp)
        int unsigned stall;             // cycle valid ma chua ready (master bi slave ep)
        `uvm_object_utils(axi4_burst)
        function new(string name = "axi4_burst"); super.new(name); endfunction
        function bit any_err();
            foreach (resp[i]) if (resp[i] != 2'b00) return 1;
            return 0;
        endfunction
        virtual function string convert2string();
            string k = (kind == AXI4_WRITE) ? "WR" : "RD";
            string e = any_err() ? " SLVERR" : "";
            return $sformatf("%s @%08h len=%0d beats=%0d%s", k, addr, len + 1, data.size(), e);
        endfunction
    endclass

    typedef struct { bit [31:0] d; bit [3:0] s; bit last; } wbeat_t;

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

    class axi4_slave_agent extends uvm_agent;
        axi4_slave_driver drv;
        axi4_monitor      mon;
        axi4_slave_cfg    cfg;
        axi4_mem          mem;
        virtual axi4_if   vif;
        `uvm_component_utils(axi4_slave_agent)
        function new(string name, uvm_component parent); super.new(name, parent); endfunction
        function void build_phase(uvm_phase phase);
            if (!uvm_config_db #(virtual axi4_if)::get(this, "", "vif", vif))
                `uvm_fatal("NOVIF", "axi4_slave_agent: chua dat vif")
            if (cfg == null) cfg = axi4_slave_cfg::type_id::create("cfg");
            if (mem == null) mem = axi4_mem::type_id::create("mem");
            drv = axi4_slave_driver::type_id::create("drv", this);
            mon = axi4_monitor::type_id::create("mon", this);
        endfunction
        function void connect_phase(uvm_phase phase);
            drv.vif = vif; drv.cfg = cfg; drv.mem = mem;
            mon.vif = vif;
        endfunction
    endclass
endpackage
