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

    `include "axi4_mem.svh"

    `include "axi4_slave_cfg.svh"

    typedef enum bit { AXI4_READ = 1'b0, AXI4_WRITE = 1'b1 } axi4_kind_e;

    `include "axi4_burst.svh"

    typedef struct { bit [31:0] d; bit [3:0] s; bit last; } wbeat_t;

    `include "axi4_slave_driver.svh"

    `include "axi4_monitor.svh"

    `include "axi4_slave_agent.svh"
endpackage
