// =============================================================================
// dma_pkg : moi truong UVM cho DMA (slave S1 + master AXI4 burst + 2 stream)
// =============================================================================
`include "uvm_macros.svh"

package dma_pkg;
    import uvm_pkg::*;
    import axil_agent_pkg::*;
    import axis_agent_pkg::*;
    import axi4_slave_pkg::*;
    import man_cov_pkg::*;

    `include "dma_regs.svh"
    `include "dma_job.svh"
    `include "dma_cov.svh"
    `include "dma_scoreboard.svh"
    `include "dma_env.svh"
    `include "dma_seqs.svh"
    `include "dma_tests.svh"
endpackage
