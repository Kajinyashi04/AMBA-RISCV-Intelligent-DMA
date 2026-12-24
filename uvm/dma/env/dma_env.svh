// =============================================================================
// dma_env.svh : moi truong UVM cua DMA
//
//      axil agent (master) --AXI4-Lite--> S1 thanh ghi  <--- regs (RAL)
//      sin  agent (master) --s_axis-----> DMA  (vai accelerator gui ket qua ve)
//      sout agent (slave)  <--m_axis----- DMA  (vai accelerator nhan du lieu)
//      mem  agent (slave, bo nho) <--AXI4 burst-- cong master M1 cua DMA
//      side monitor: hiprio_o, done_o
//      moi monitor --> scoreboard --> coverage
// =============================================================================
class dma_env extends uvm_env;
    `uvm_component_utils(dma_env)

    axil_agent       axil;
    axis_agent       sin, sout;
    axi4_slave_agent mem;
    dma_side_monitor side;
    dma_reg_block    regs;
    axil_reg_adapter adapter;
    uvm_reg_predictor #(axil_item) pred;
    dma_scoreboard   sb;
    dma_cov          cov;

    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    function void build_phase(uvm_phase phase);
        uvm_config_db #(bit)::set(this, "sin",  "is_master", 1);
        uvm_config_db #(bit)::set(this, "sout", "is_master", 0);
        axil = axil_agent::type_id::create("axil", this);
        sin  = axis_agent::type_id::create("sin", this);
        sout = axis_agent::type_id::create("sout", this);
        mem  = axi4_slave_agent::type_id::create("mem", this);
        side = dma_side_monitor::type_id::create("side", this);
        sb   = dma_scoreboard::type_id::create("sb", this);
        cov  = dma_cov::type_id::create("cov", this);
        pred = uvm_reg_predictor #(axil_item)::type_id::create("pred", this);
        adapter = axil_reg_adapter::type_id::create("adapter");
        regs = dma_reg_block::type_id::create("regs");
        regs.configure(null, "");
        regs.build();
    endfunction

    function void connect_phase(uvm_phase phase);
        if (!uvm_config_db #(virtual dma_side_if)::get(this, "side", "vif", side.vif))
            `uvm_fatal("NOVIF", "dma_env: chua dat vif cho side")
        regs.default_map.set_sequencer(axil.sqr, adapter);
        regs.default_map.set_auto_predict(0);
        pred.map = regs.default_map;
        pred.adapter = adapter;
        axil.mon.ap.connect(pred.bus_in);
        axil.mon.ap.connect(sb.axil_imp);
        mem.mon.ap.connect(sb.mem_imp);
        sin.mon.ap.connect(sb.sin_imp);
        sout.mon.ap.connect(sb.sout_imp);
        side.ap.connect(sb.side_imp);
        sb.cov = cov;
        sb.mem = mem.mem;
        sb.mem_mon = mem.mon;
    endfunction
endclass
