// =============================================================================
// accel_pkg : moi truong UVM cho accelerator conv 16x16 (slave S3 + stream)
// =============================================================================
`include "uvm_macros.svh"

package accel_pkg;
    import uvm_pkg::*;
    import axil_agent_pkg::*;
    import axis_agent_pkg::*;
    import man_cov_pkg::*;

    `include "accel_defs.svh"
    `include "ral/accel_reg_ctrl.svh"
    `include "ral/accel_reg_status.svh"
    `include "ral/accel_reg_shape.svh"
    `include "ral/accel_reg_word.svh"
    `include "ral/accel_reg_fifo.svh"
    `include "ral/accel_reg_block.svh"
    `include "seq/conv_job.svh"
    `include "env/accel_ref.svh"
    `include "env/accel_job_obs.svh"
    `include "env/accel_cov.svh"
    `include "env/accel_scoreboard.svh"
    `include "env/accel_env.svh"
    `include "seq/accel_base_vseq.svh"
    `include "seq/accel_reg_vseq.svh"
    `include "seq/accel_job_vseq.svh"
    `include "seq/accel_err_vseq.svh"
    `include "test/accel_base_test.svh"
    `include "test/accel_reg_test.svh"
    `include "test/accel_smoke_test.svh"
    `include "test/accel_err_test.svh"
    `include "test/accel_rand_test.svh"
    `include "test/accel_vec_test.svh"
    `include "test/accel_full_test.svh"
endpackage
