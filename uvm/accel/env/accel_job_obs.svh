// accel_job_obs.svh : class accel_job_obs (include trong accel_pkg)
// Ket qua quan sat cua mot job (scoreboard gui sang)
class accel_job_obs extends uvm_object;
    int unsigned h, w;
    bit          pad, relu, pio;
    int unsigned in_cycles, in_gap;      // stream vao: tong cycle / cycle TB chua co tvalid
    int unsigned out_cycles, out_stall;  // stream ra : tong cycle / cycle TB chua cho tready
    bit          img_zero, w_extreme;
    int          qs[16];
    int unsigned n_sat_hi, n_sat_lo, n_zero, n_bytes;
    `uvm_object_utils(accel_job_obs)
    function new(string name = "accel_job_obs"); super.new(name); endfunction
endclass
