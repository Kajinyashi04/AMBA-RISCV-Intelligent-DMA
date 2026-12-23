// =============================================================================
// accel_pkg : moi truong UVM cho accelerator conv 16x16 (slave S3 + stream)
// =============================================================================
`include "uvm_macros.svh"

package accel_pkg;
    import uvm_pkg::*;
    import axil_agent_pkg::*;
    import axis_agent_pkg::*;
    import man_cov_pkg::*;

    `include "accel_regs.svh"
    `include "accel_job.svh"
    `include "accel_cov.svh"
    `include "accel_scoreboard.svh"
    `include "accel_env.svh"
    `include "accel_seqs.svh"
    `include "accel_tests.svh"
endpackage
