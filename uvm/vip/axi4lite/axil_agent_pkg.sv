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

    `include "axil_item.svh"

    `include "axil_cfg.svh"

    typedef uvm_sequencer #(axil_item) axil_sequencer;

    `include "axil_driver.svh"

    `include "axil_monitor.svh"

    `include "axil_agent.svh"

    `include "axil_single_seq.svh"

    `include "axil_reg_adapter.svh"
endpackage
