// accel_defs.svh : kieu du lieu va macro dung chung cua moi truong accel

// ---- tu accel_job.svh ----

typedef enum bit { MODE_STREAM = 1'b0, MODE_PIO = 1'b1 } accel_mode_e;
typedef enum bit [1:0] {
    DATA_RANDOM  = 2'd0,    // X, W ngau nhien; S 27..31 (it bao hoa)
    DATA_EXTREME = 2'd1,    // X, W chi -128 / 127 (thu tran, bao hoa)
    DATA_EDGE    = 2'd2,    // anh = 0, bias quanh nguong bao hoa / lam tron
    DATA_SHIFT   = 2'd3     // S ngau nhien 0..31 (moi kieu dich, nhieu bao hoa)
} accel_data_e;

// ---- tu accel_cov.svh ----

typedef enum int {
    EV_CTRL_W, EV_CTRL_R, EV_STATUS_R, EV_SHAPE_W, EV_SHAPE_R, EV_DIN_W, EV_DOUT_R, EV_FIFO_R,
    EV_CYC_C_R, EV_CYC_W_R, EV_CYC_S_R, EV_CYC_T_R, EV_RO_W, EV_UNMAPPED_R, EV_UNMAPPED_W,
    EV_DIN_IDLE_ERR,      // ghi DATA_IN khi khong o PIO / khong nhan -> SLVERR
    EV_DOUT_IDLE_ERR,     // doc DATA_OUT khi khong co gi -> SLVERR
    EV_CTRL_BUSY_IGN,     // ghi CTRL luc dang ban -> bi bo qua
    EV_SHAPE_BUSY_IGN,    // ghi SHAPE luc dang ban -> bi bo qua
    EV_DIN_FULL_ERR,      // ghi DATA_IN thua khi anh da nap du -> SLVERR
    EV_NUM
} accel_ev_e;

// ---- tu accel_scoreboard.svh ----

`uvm_analysis_imp_decl(_axil)
`uvm_analysis_imp_decl(_sin)
`uvm_analysis_imp_decl(_sout)
