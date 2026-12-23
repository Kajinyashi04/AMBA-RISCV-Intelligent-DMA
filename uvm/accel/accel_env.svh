// =============================================================================
// accel_env.svh : moi truong UVM cua accelerator
//
//            +------------- accel_env ---------------------------------+
//            |  axil (master) --AXI4-Lite--> DUT S3 <--- regs (RAL)    |
//            |  sin  (master) --s_axis-----> DUT                       |
//            |  sout (slave)  <--m_axis----- DUT                       |
//            |  monitor x3 --> scoreboard (accel_ref) --> coverage     |
//            |  monitor axil --> uvm_reg_predictor --> regs mirror     |
//            +---------------------------------------------------------+
// =============================================================================
class accel_env extends uvm_env;
    `uvm_component_utils(accel_env)

    axil_agent       axil;
    axis_agent       sin, sout;
    accel_reg_block  regs;
    axil_reg_adapter adapter;
    uvm_reg_predictor #(axil_item) pred;
    accel_scoreboard sb;
    accel_cov        cov;

    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    function void build_phase(uvm_phase phase);
        uvm_config_db #(bit)::set(this, "sin",  "is_master", 1);
        uvm_config_db #(bit)::set(this, "sout", "is_master", 0);
        axil = axil_agent::type_id::create("axil", this);
        sin  = axis_agent::type_id::create("sin", this);
        sout = axis_agent::type_id::create("sout", this);
        sb   = accel_scoreboard::type_id::create("sb", this);
        cov  = accel_cov::type_id::create("cov", this);
        pred = uvm_reg_predictor #(axil_item)::type_id::create("pred", this);
        adapter = axil_reg_adapter::type_id::create("adapter");
        regs = accel_reg_block::type_id::create("regs");
        regs.configure(null, "");
        regs.build();
    endfunction

    function void connect_phase(uvm_phase phase);
        regs.default_map.set_sequencer(axil.sqr, adapter);
        regs.default_map.set_auto_predict(0);
        pred.map     = regs.default_map;
        pred.adapter = adapter;
        axil.mon.ap.connect(pred.bus_in);
        axil.mon.ap.connect(sb.axil_imp);
        sin.mon.ap.connect(sb.sin_imp);
        sout.mon.ap.connect(sb.sout_imp);
        sb.cov = cov;
    endfunction
endclass
