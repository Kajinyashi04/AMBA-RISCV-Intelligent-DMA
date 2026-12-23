// =============================================================================
// accel_cov.svh : functional coverage cua accelerator
//   Lay mau tu nhung gi scoreboard QUAN SAT duoc tren bus (khong tu y dinh cua test):
//     cg_job   : kich thuoc anh, PAD, RELU, che do, back-pressure, dac diem du lieu
//     cg_quant : gia tri S cua tung kenh, bao hoa, ReLU cat ve 0
//     cg_reg   : truy cap tung thanh ghi (doc / ghi), ca truong hop loi
//   Ban day du dung covergroup. Khi bien dich voi +define+NO_SVVERIF (Questa
//   Starter khong co license covergroup) thi dem bin bang mang (man_cp), cung
//   danh sach bin, de van in duoc % coverage.
// =============================================================================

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

// Bo dem bin don gian cho che do khong co covergroup
class man_cp;
    string name;
    int unsigned hits[];
    function new(string n, int nb); name = n; hits = new[nb]; endfunction
    function void sample(int b); if (b >= 0 && b < hits.size()) hits[b]++; endfunction
    function real pct();
        int c = 0;
        foreach (hits[i]) if (hits[i] > 0) c++;
        return 100.0 * c / hits.size();
    endfunction
endclass

class accel_cov extends uvm_component;
    `uvm_component_utils(accel_cov)

    // Gia tri da quy ve chi so bin (dung chung cho covergroup va man_cp)
    int b_h, b_w, b_pad, b_relu, b_mode, b_in, b_out, b_data;
    int b_s, b_ev;
    bit sat_hi, sat_lo, rz;
    int unsigned n_jobs;

    static function int dim_bin(int unsigned d);
        if (d == 3) return 0;
        if (d <= 8) return 1;
        if (d <= 16) return 2;
        if (d <= 32) return 3;
        return 4;
    endfunction
    static function int bp_bin(int unsigned idle, int unsigned total);
        if (idle == 0 || total == 0) return 0;      // khong ep
        if (idle * 2 < total) return 1;             // ep nhe (< 50% cycle)
        return 2;                                   // ep nang
    endfunction

`ifndef NO_SVVERIF
    covergroup cg_job;
        option.per_instance = 1;
        cp_h    : coverpoint b_h  { bins d3 = {0}; bins d4_8 = {1}; bins d9_16 = {2}; bins d17_32 = {3}; bins d33_64 = {4}; }
        cp_w    : coverpoint b_w  { bins d3 = {0}; bins d4_8 = {1}; bins d9_16 = {2}; bins d17_32 = {3}; bins d33_64 = {4}; }
        cp_pad  : coverpoint b_pad  { bins off = {0}; bins on = {1}; }
        cp_relu : coverpoint b_relu { bins off = {0}; bins on = {1}; }
        cp_mode : coverpoint b_mode { bins stream = {0}; bins pio = {1}; }
        cp_data : coverpoint b_data { bins random = {0}; bins extreme = {1}; bins zero_img = {2}; }
        x_hw            : cross cp_h, cp_w;
        x_mode_pad_relu : cross cp_mode, cp_pad, cp_relu;
    endgroup

    covergroup cg_bp;      // chi lay mau voi job stream
        option.per_instance = 1;
        cp_in  : coverpoint b_in  { bins none = {0}; bins light = {1}; bins heavy = {2}; }
        cp_out : coverpoint b_out { bins none = {0}; bins light = {1}; bins heavy = {2}; }
        x_in_out : cross cp_in, cp_out;
    endgroup

    covergroup cg_quant;
        option.per_instance = 1;
        cp_s      : coverpoint b_s { bins s0 = {0}; bins s1_15 = {[1:15]}; bins s16_26 = {[16:26]}; bins s27_31 = {[27:31]}; }
        cp_sat_hi : coverpoint sat_hi { bins hit = {1}; }
        cp_sat_lo : coverpoint sat_lo { bins hit = {1}; }
        cp_relu0  : coverpoint rz     { bins hit = {1}; }
    endgroup

    covergroup cg_reg;
        option.per_instance = 1;
        cp_ev : coverpoint b_ev {
            bins ctrl_w = {EV_CTRL_W};   bins ctrl_r = {EV_CTRL_R};   bins status_r = {EV_STATUS_R};
            bins shape_w = {EV_SHAPE_W}; bins shape_r = {EV_SHAPE_R}; bins din_w = {EV_DIN_W};
            bins dout_r = {EV_DOUT_R};   bins fifo_r = {EV_FIFO_R};   bins cyc_c_r = {EV_CYC_C_R};
            bins cyc_w_r = {EV_CYC_W_R}; bins cyc_s_r = {EV_CYC_S_R}; bins cyc_t_r = {EV_CYC_T_R};
            bins ro_w = {EV_RO_W};       bins unmapped_r = {EV_UNMAPPED_R}; bins unmapped_w = {EV_UNMAPPED_W};
            bins din_idle_err = {EV_DIN_IDLE_ERR};   bins dout_idle_err = {EV_DOUT_IDLE_ERR};
            bins ctrl_busy_ign = {EV_CTRL_BUSY_IGN}; bins shape_busy_ign = {EV_SHAPE_BUSY_IGN};
            bins din_full_err = {EV_DIN_FULL_ERR};
        }
    endgroup
`else
    man_cp m_h, m_w, m_pad, m_relu, m_mode, m_data, m_hw, m_mpr, m_in, m_out, m_io,
           m_s, m_sat_hi, m_sat_lo, m_rz, m_ev;
`endif

    function new(string name, uvm_component parent);
        super.new(name, parent);
`ifndef NO_SVVERIF
        cg_job = new(); cg_bp = new(); cg_quant = new(); cg_reg = new();
`else
        m_h = new("cp_h", 5); m_w = new("cp_w", 5); m_pad = new("cp_pad", 2); m_relu = new("cp_relu", 2);
        m_mode = new("cp_mode", 2); m_data = new("cp_data", 3); m_hw = new("x_hw", 25);
        m_mpr = new("x_mode_pad_relu", 8); m_in = new("cp_in", 3); m_out = new("cp_out", 3);
        m_io = new("x_in_out", 9); m_s = new("cp_s", 4); m_sat_hi = new("cp_sat_hi", 1);
        m_sat_lo = new("cp_sat_lo", 1); m_rz = new("cp_relu0", 1); m_ev = new("cp_ev", EV_NUM);
`endif
    endfunction

    function void sample_job(accel_job_obs o);
        n_jobs++;
        b_h = dim_bin(o.h); b_w = dim_bin(o.w);
        b_pad = o.pad; b_relu = o.relu; b_mode = o.pio;
        b_data = o.img_zero ? 2 : (o.w_extreme ? 1 : 0);
        b_in  = bp_bin(o.in_gap, o.in_cycles);
        b_out = bp_bin(o.out_stall, o.out_cycles);
        sat_hi = o.n_sat_hi > 0; sat_lo = o.n_sat_lo > 0; rz = o.relu && o.n_zero > 0;
`ifndef NO_SVVERIF
        cg_job.sample();
        if (!o.pio) cg_bp.sample();
        foreach (o.qs[c]) begin b_s = o.qs[c]; cg_quant.sample(); end
`else
        m_h.sample(b_h); m_w.sample(b_w); m_pad.sample(b_pad); m_relu.sample(b_relu);
        m_mode.sample(b_mode); m_data.sample(b_data); m_hw.sample(b_h * 5 + b_w);
        m_mpr.sample(b_mode * 4 + b_pad * 2 + b_relu);
        if (!o.pio) begin m_in.sample(b_in); m_out.sample(b_out); m_io.sample(b_in * 3 + b_out); end
        foreach (o.qs[c]) m_s.sample(o.qs[c] == 0 ? 0 : o.qs[c] <= 15 ? 1 : o.qs[c] <= 26 ? 2 : 3);
        if (sat_hi) m_sat_hi.sample(0);
        if (sat_lo) m_sat_lo.sample(0);
        if (rz) m_rz.sample(0);
`endif
    endfunction

    function void sample_ev(accel_ev_e e);
        b_ev = e;
`ifndef NO_SVVERIF
        cg_reg.sample();
`else
        m_ev.sample(e);
`endif
    endfunction

    function void report_phase(uvm_phase phase);
        string s;
`ifndef NO_SVVERIF
        s = $sformatf("\n  cg_job   %6.2f%%  (H, W, PAD, RELU, che do, du lieu, H x W, che do x PAD x RELU)", cg_job.get_inst_coverage());
        s = {s, $sformatf("\n  cg_bp    %6.2f%%  (back-pressure vao x ra, job stream)", cg_bp.get_inst_coverage())};
        s = {s, $sformatf("\n  cg_quant %6.2f%%  (S, bao hoa +127 / -128, ReLU = 0)", cg_quant.get_inst_coverage())};
        s = {s, $sformatf("\n  cg_reg   %6.2f%%  (truy cap thanh ghi + truong hop loi)", cg_reg.get_inst_coverage())};
`else
        man_cp all[$];
        all = '{m_h, m_w, m_pad, m_relu, m_mode, m_data, m_hw, m_mpr, m_in, m_out, m_io,
                m_s, m_sat_hi, m_sat_lo, m_rz, m_ev};
        s = "\n  (NO_SVVERIF: dem bin bang tay)";
        foreach (all[i]) s = {s, $sformatf("\n  %-16s %6.2f%%", all[i].name, all[i].pct())};
`endif
        `uvm_info("COV", $sformatf("Functional coverage sau %0d job:%s", n_jobs, s), UVM_NONE)
    endfunction
endclass
