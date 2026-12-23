// =============================================================================
// axis_agent_pkg : agent UVM cho AXI-Stream 32 bit
//   axis_item     mot goi (danh sach word). Monitor gui moi word la mot item
//                 rieng, kem so cycle phai cho truoc khi bat tay (stall).
//   axis_cfg      valid_pct: xac suat master dat tvalid moi cycle (%)
//                 ready_pct: xac suat slave dat tready moi cycle (%)
//                 flush    : 1 = master bo phan goi con lai (DUT da dung, vd DMA bao loi)
//   Agent master: driver + sequencer, day word vao DUT (vd s_axis cua accelerator)
//   Agent slave : driver tu dat tready ngau nhien, khong can sequence
// =============================================================================
`include "uvm_macros.svh"

package axis_agent_pkg;
    import uvm_pkg::*;

    class axis_item extends uvm_sequence_item;
        bit [31:0]   data[$];
        int unsigned stall;          // monitor: so cycle tvalid co ma chua bat tay (word dau)
        int unsigned gap;            // monitor: so cycle tready co ma tvalid chua co
        `uvm_object_utils(axis_item)
        function new(string name = "axis_item"); super.new(name); endfunction
        virtual function string convert2string();
            return $sformatf("%0d word, word0=%08h", data.size(), data.size() ? data[0] : 0);
        endfunction
    endclass

    class axis_cfg extends uvm_object;
        int unsigned valid_pct = 100;
        int unsigned ready_pct = 100;
        bit          flush = 0;
        `uvm_object_utils(axis_cfg)
        function new(string name = "axis_cfg"); super.new(name); endfunction
    endclass

    typedef uvm_sequencer #(axis_item) axis_sequencer;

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

    class axis_agent extends uvm_agent;
        bit                is_master = 1;
        axis_master_driver mdrv;
        axis_slave_driver  sdrv;
        axis_sequencer     sqr;
        axis_monitor       mon;
        axis_cfg           cfg;
        virtual axis_if    vif;
        `uvm_component_utils(axis_agent)
        function new(string name, uvm_component parent); super.new(name, parent); endfunction

        function void build_phase(uvm_phase phase);
            if (!uvm_config_db #(virtual axis_if)::get(this, "", "vif", vif))
                `uvm_fatal("NOVIF", "axis_agent: chua dat vif")
            if (!uvm_config_db #(axis_cfg)::get(this, "", "cfg", cfg)) cfg = axis_cfg::type_id::create("cfg");
            void'(uvm_config_db #(bit)::get(this, "", "is_master", is_master));
            mon = axis_monitor::type_id::create("mon", this);
            if (is_master) begin
                mdrv = axis_master_driver::type_id::create("mdrv", this);
                sqr  = axis_sequencer::type_id::create("sqr", this);
            end else
                sdrv = axis_slave_driver::type_id::create("sdrv", this);
        endfunction

        function void connect_phase(uvm_phase phase);
            mon.vif = vif;
            if (is_master) begin
                mdrv.vif = vif; mdrv.cfg = cfg;
                mdrv.seq_item_port.connect(sqr.seq_item_export);
            end else begin
                sdrv.vif = vif; sdrv.cfg = cfg;
            end
        endfunction
    endclass

    class axis_packet_seq extends uvm_sequence #(axis_item);
        bit [31:0] words[$];
        `uvm_object_utils(axis_packet_seq)
        function new(string name = "axis_packet_seq"); super.new(name); endfunction
        task body();
            axis_item t = axis_item::type_id::create("pkt");
            start_item(t);
            t.data = words;
            finish_item(t);
        endtask
    endclass
endpackage
