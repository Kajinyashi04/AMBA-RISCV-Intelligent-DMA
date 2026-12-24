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

    `include "dma_defs.svh"
    `include "ral/dma_reg_word.svh"
    `include "ral/dma_reg_ctrl.svh"
    `include "ral/dma_reg_code.svh"
    `include "ral/dma_reg_status.svh"
    `include "ral/dma_reg_block.svh"
    `include "seq/dma_job.svh"
    `include "env/dma_job_obs.svh"
    `include "env/dma_cov.svh"
    `include "env/dma_side_ev.svh"
    `include "env/dma_side_monitor.svh"
    `include "env/dma_scoreboard.svh"
    `include "env/dma_env.svh"
    `include "seq/dma_base_vseq.svh"
    `include "seq/dma_reg_vseq.svh"
    `include "seq/dma_job_vseq.svh"
    `include "seq/dma_err_vseq.svh"
    `include "test/dma_base_test.svh"
    `include "test/dma_reg_test.svh"
    `include "test/dma_smoke_test.svh"
    `include "test/dma_err_test.svh"
    `include "test/dma_rand_test.svh"
    `include "test/dma_full_test.svh"
endpackage
