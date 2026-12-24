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

    `include "axis_item.svh"

    `include "axis_cfg.svh"

    typedef uvm_sequencer #(axis_item) axis_sequencer;

    `include "axis_master_driver.svh"

    `include "axis_slave_driver.svh"

    `include "axis_monitor.svh"

    `include "axis_agent.svh"

    `include "axis_packet_seq.svh"
endpackage
