// =============================================================================
// axil_agent_pkg : agent UVM cho AXI4-Lite master (dung lai cho DMA sau nay)
//   axil_item       mot giao dich doc hoac ghi
//   axil_cfg        do tre ngau nhien toi da cua moi kenh (0 = khong tre)
//   axil_driver     lai AW / W doc lap (thu tu ngau nhien), cho B / R voi
//                   bready / rready tre ngau nhien
//   axil_monitor    bat giao dich tren bus, gui qua analysis port `ap`
//   axil_agent      gom 3 thanh phan tren + sequencer
//   axil_reg_adapter  noi RAL (uvm_reg) voi agent
// =============================================================================
`include "uvm_macros.svh"

package axil_agent_pkg;
    import uvm_pkg::*;

    typedef enum bit { AXIL_READ = 1'b0, AXIL_WRITE = 1'b1 } axil_kind_e;

    class axil_item extends uvm_sequence_item;
        axil_kind_e  kind;
        bit [31:0]   addr;
        bit [31:0]   data;           // wdata (ghi) hoac rdata (doc)
        bit [3:0]    strb = 4'hF;
        bit [1:0]    resp;           // driver / monitor dien vao
        time         t_req;          // monitor: luc slave nhan yeu cau (ghi: luc ca AW lan W
                                     // da bat tay; doc: luc AR bat tay)
        `uvm_object_utils(axil_item)
        function new(string name = "axil_item"); super.new(name); endfunction
        virtual function string convert2string();
            return $sformatf("%s @%08h data=%08h strb=%h resp=%0d",
                             kind == AXIL_WRITE ? "WR" : "RD", addr, data, strb, resp);
        endfunction
        virtual function void do_copy(uvm_object rhs);
            axil_item t;
            super.do_copy(rhs);
            $cast(t, rhs);
            kind = t.kind; addr = t.addr; data = t.data; strb = t.strb; resp = t.resp; t_req = t.t_req;
        endfunction
    endclass

    class axil_cfg extends uvm_object;
        int unsigned max_dly = 0;    // tre toi da (cycle) truoc AW / W / bready / rready
        `uvm_object_utils(axil_cfg)
        function new(string name = "axil_cfg"); super.new(name); endfunction
    endclass

    typedef uvm_sequencer #(axil_item) axil_sequencer;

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

    class axil_agent extends uvm_agent;
        axil_driver    drv;
        axil_monitor   mon;
        axil_sequencer sqr;
        axil_cfg       cfg;
        virtual axil_if vif;
        `uvm_component_utils(axil_agent)
        function new(string name, uvm_component parent); super.new(name, parent); endfunction

        function void build_phase(uvm_phase phase);
            if (!uvm_config_db #(virtual axil_if)::get(this, "", "vif", vif))
                `uvm_fatal("NOVIF", "axil_agent: chua dat vif")
            if (!uvm_config_db #(axil_cfg)::get(this, "", "cfg", cfg)) cfg = axil_cfg::type_id::create("cfg");
            mon = axil_monitor::type_id::create("mon", this);
            drv = axil_driver::type_id::create("drv", this);
            sqr = axil_sequencer::type_id::create("sqr", this);
        endfunction

        function void connect_phase(uvm_phase phase);
            mon.vif = vif;
            drv.vif = vif;
            drv.cfg = cfg;
            drv.seq_item_port.connect(sqr.seq_item_export);
        endfunction
    endclass

    // Sequence gui mot giao dich (dung cho test loi, khong qua RAL)
    class axil_single_seq extends uvm_sequence #(axil_item);
        axil_kind_e kind;
        bit [31:0]  addr, data;
        bit [1:0]   resp;
        `uvm_object_utils(axil_single_seq)
        function new(string name = "axil_single_seq"); super.new(name); endfunction
        task body();
            axil_item t = axil_item::type_id::create("t");
            start_item(t);
            t.kind = kind; t.addr = addr; t.data = data; t.strb = 4'hF;
            finish_item(t);
            data = t.data; resp = t.resp;
        endtask
    endclass

    class axil_reg_adapter extends uvm_reg_adapter;
        `uvm_object_utils(axil_reg_adapter)
        function new(string name = "axil_reg_adapter");
            super.new(name);
            supports_byte_enable = 1;
            provides_responses   = 0;
        endfunction

        virtual function uvm_sequence_item reg2bus(const ref uvm_reg_bus_op rw);
            axil_item t = axil_item::type_id::create("t");
            t.kind = (rw.kind == UVM_WRITE) ? AXIL_WRITE : AXIL_READ;
            t.addr = rw.addr;
            t.data = rw.data;
            t.strb = (rw.byte_en == 0) ? 4'hF : rw.byte_en[3:0];
            return t;
        endfunction

        virtual function void bus2reg(uvm_sequence_item bus_item, ref uvm_reg_bus_op rw);
            axil_item t;
            if (!$cast(t, bus_item)) begin
                `uvm_fatal("ADAPT", "bus2reg: khong phai axil_item")
                return;
            end
            rw.kind    = (t.kind == AXIL_WRITE) ? UVM_WRITE : UVM_READ;
            rw.addr    = t.addr;
            rw.data    = t.data;
            rw.byte_en = t.strb;
            rw.status  = (t.resp == 2'b00) ? UVM_IS_OK : UVM_NOT_OK;
        endfunction
    endclass
endpackage
