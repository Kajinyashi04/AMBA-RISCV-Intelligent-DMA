// =============================================================================
// dma_cov.svh : functional coverage cua DMA (lay mau tu scoreboard)
//   cg_job   : che do x PRIO, do dai doc / ghi, lech dia chi, cat burst o moc 4 KB,
//              loi (doc / ghi), quan he LEN - OUT_LEN o stream
//   cg_burst : moi burst: doc / ghi x ly do do dai (du 16 / phan cuoi / moc 4 KB)
//   cg_bp    : ep tu bo nho (R, W) va tu stream (vao, ra)
//   cg_reg   : truy cap tung thanh ghi, ma CODE, ghi luc ban bi bo qua
//   +define+NO_SVVERIF: dem bin bang mang (man_cp), cung danh sach bin.
// =============================================================================

class dma_job_obs extends uvm_object;
    int unsigned mode, prio, n_rd, n_wr, err;     // err: 0 khong, 1 doc, 2 ghi
    bit          misalign, rd_4k, wr_4k;
    bit          thr_128, thr_129;              // nguon co byte dung nguong 128 / 129
    int unsigned r_gap, w_stall, in_gap, out_stall, n_cycles;
    `uvm_object_utils(dma_job_obs)
    function new(string name = "dma_job_obs"); super.new(name); endfunction
endclass

typedef enum int {
    DEV_SRC_W, DEV_SRC_R, DEV_DST_W, DEV_DST_R, DEV_LEN_W, DEV_LEN_R, DEV_OLEN_W, DEV_OLEN_R,
    DEV_CTRL_START, DEV_CTRL_NOSTART, DEV_CODE_0, DEV_CODE_1, DEV_CODE_2, DEV_CODE_3,
    DEV_STATUS_R, DEV_CYC_R, DEV_RO_W, DEV_UNMAPPED_R, DEV_UNMAPPED_W,
    DEV_CFG_BUSY_IGN,      // ghi SRC / DST / LEN / OUT_LEN luc ban -> bo qua
    DEV_START_BUSY_IGN,    // ghi START luc ban -> bo qua
    DEV_NUM
} dma_ev_e;

class dma_cov extends uvm_component;
    `uvm_component_utils(dma_cov)
    int b_mode, b_prio, b_nrd, b_nwr, b_mis, b_rd4k, b_wr4k, b_err, b_rel, b_thr;
    int b_bkind, b_breason, b_r, b_w, b_in, b_out, b_ev;
    int unsigned n_jobs;

    static function int len_bin(int unsigned n);      // n = so word
        if (n == 0) return 0;
        if (n == 1) return 1;
        if (n < 16) return 2;
        if (n == 16) return 3;
        if (n <= 256) return 4;
        if (n <= 1024) return 5;
        return 6;
    endfunction
    static function int bp_bin(int unsigned idle, int unsigned total);
        if (idle == 0 || total == 0) return 0;
        if (idle * 4 < total) return 1;               // ep nhe (< 25% cycle)
        return 2;
    endfunction

`ifndef NO_SVVERIF
    covergroup cg_job;
        option.per_instance = 1;
        cp_mode : coverpoint b_mode { bins memcpy = {0}; bins thresh = {1}; bins stream = {2}; }
        cp_prio : coverpoint b_prio { bins off = {0}; bins on = {1}; }
        cp_nrd  : coverpoint b_nrd { bins w0 = {0}; bins w1 = {1}; bins w2_15 = {2}; bins w16 = {3};
                                     bins w17_256 = {4}; bins w257_1k = {5}; bins big = {6}; }
        cp_nwr  : coverpoint b_nwr { bins w0 = {0}; bins w1 = {1}; bins w2_15 = {2}; bins w16 = {3};
                                     bins w17_256 = {4}; bins w257_1k = {5}; bins big = {6}; }
        cp_mis  : coverpoint b_mis  { bins aligned = {0}; bins low_bits = {1}; }
        cp_rd4k : coverpoint b_rd4k { bins cut = {1}; }
        cp_wr4k : coverpoint b_wr4k { bins cut = {1}; }
        cp_err  : coverpoint b_err  { bins none = {0}; bins rd = {1}; bins wr = {2}; }
        cp_rel  : coverpoint b_rel  { bins out_lt = {0}; bins out_eq = {1}; bins out_gt = {2}; bins out_0 = {3}; }
        cp_thr  : coverpoint b_thr iff (b_mode == 1) { bins has_128 = {1, 3}; bins has_129 = {2, 3}; }
        x_mode_prio : cross cp_mode, cp_prio;
        x_mode_err  : cross cp_mode, cp_err;
    endgroup
    covergroup cg_burst;
        option.per_instance = 1;
        cp_kind   : coverpoint b_bkind   { bins rd = {0}; bins wr = {1}; }
        cp_reason : coverpoint b_breason { bins full16 = {0}; bins tail = {1}; bins at_4k = {2}; }
        x_kind_reason : cross cp_kind, cp_reason;
    endgroup
    covergroup cg_bp;
        option.per_instance = 1;
        cp_r   : coverpoint b_r   { bins none = {0}; bins light = {1}; bins heavy = {2}; }
        cp_w   : coverpoint b_w   { bins none = {0}; bins light = {1}; bins heavy = {2}; }
        cp_in  : coverpoint b_in  { bins none = {0}; bins light = {1}; bins heavy = {2}; }
        cp_out : coverpoint b_out { bins none = {0}; bins light = {1}; bins heavy = {2}; }
    endgroup
    covergroup cg_reg;
        option.per_instance = 1;
        cp_ev : coverpoint b_ev {
            bins src_w = {DEV_SRC_W}; bins src_r = {DEV_SRC_R}; bins dst_w = {DEV_DST_W}; bins dst_r = {DEV_DST_R};
            bins len_w = {DEV_LEN_W}; bins len_r = {DEV_LEN_R}; bins olen_w = {DEV_OLEN_W}; bins olen_r = {DEV_OLEN_R};
            bins ctrl_start = {DEV_CTRL_START}; bins ctrl_nostart = {DEV_CTRL_NOSTART};
            bins code_idle = {DEV_CODE_0}; bins code_busy = {DEV_CODE_1}; bins code_done = {DEV_CODE_2};
            bins code_err = {DEV_CODE_3}; bins status_r = {DEV_STATUS_R}; bins cycles_r = {DEV_CYC_R};
            bins ro_w = {DEV_RO_W}; bins unmapped_r = {DEV_UNMAPPED_R}; bins unmapped_w = {DEV_UNMAPPED_W};
            bins cfg_busy_ign = {DEV_CFG_BUSY_IGN}; bins start_busy_ign = {DEV_START_BUSY_IGN};
        }
    endgroup
`else
    man_cp m_thr, m_mode, m_prio, m_nrd, m_nwr, m_mis, m_rd4k, m_wr4k, m_err, m_rel, m_mp, m_me,
           m_bkind, m_breason, m_kr, m_r, m_w, m_in, m_out, m_ev;
`endif

    function new(string name, uvm_component parent);
        super.new(name, parent);
`ifndef NO_SVVERIF
        cg_job = new(); cg_burst = new(); cg_bp = new(); cg_reg = new();
`else
        m_thr = new("cp_thr", 2);
        m_mode = new("cp_mode", 3); m_prio = new("cp_prio", 2); m_nrd = new("cp_nrd", 7);
        m_nwr = new("cp_nwr", 7); m_mis = new("cp_mis", 2); m_rd4k = new("cp_rd4k", 1);
        m_wr4k = new("cp_wr4k", 1); m_err = new("cp_err", 3); m_rel = new("cp_rel", 4);
        m_mp = new("x_mode_prio", 6); m_me = new("x_mode_err", 9); m_bkind = new("cp_kind", 2);
        m_breason = new("cp_reason", 3); m_kr = new("x_kind_reason", 6); m_r = new("cp_r", 3);
        m_w = new("cp_w", 3); m_in = new("cp_in", 3); m_out = new("cp_out", 3); m_ev = new("cp_ev", DEV_NUM);
`endif
    endfunction

    function void sample_job(dma_job_obs o);
        n_jobs++;
        b_mode = o.mode; b_prio = o.prio; b_nrd = len_bin(o.n_rd); b_nwr = len_bin(o.n_wr);
        b_mis = o.misalign; b_rd4k = o.rd_4k; b_wr4k = o.wr_4k; b_err = o.err;
        b_thr = o.thr_128 + 2 * o.thr_129;
        b_rel = (o.n_wr == 0) ? 3 : (o.n_wr < o.n_rd) ? 0 : (o.n_wr == o.n_rd) ? 1 : 2;
        b_r = bp_bin(o.r_gap, o.n_cycles); b_w = bp_bin(o.w_stall, o.n_cycles);
        b_in = bp_bin(o.in_gap, o.n_cycles); b_out = bp_bin(o.out_stall, o.n_cycles);
`ifndef NO_SVVERIF
        cg_job.sample();
        if (o.err == 0 && o.n_cycles > 0) cg_bp.sample();
`else
        m_mode.sample(b_mode); m_prio.sample(b_prio); m_nrd.sample(b_nrd); m_nwr.sample(b_nwr);
        m_mis.sample(b_mis); if (b_rd4k) m_rd4k.sample(0); if (b_wr4k) m_wr4k.sample(0);
        m_err.sample(b_err); if (b_mode == 2) m_rel.sample(b_rel);
        if (b_mode == 1) begin if (o.thr_128) m_thr.sample(0); if (o.thr_129) m_thr.sample(1); end
        m_mp.sample(b_mode * 2 + b_prio); m_me.sample(b_mode * 3 + b_err);
        if (o.err == 0 && o.n_cycles > 0) begin
            m_r.sample(b_r); m_w.sample(b_w);
            if (b_mode == 2) begin m_in.sample(b_in); m_out.sample(b_out); end
        end
`endif
    endfunction

    // reason: 0 du 16 beat, 1 phan cuoi (con it hon 16 word), 2 cat o moc 4 KB
    function void sample_burst(bit is_wr, int reason);
        b_bkind = is_wr; b_breason = reason;
`ifndef NO_SVVERIF
        cg_burst.sample();
`else
        m_bkind.sample(is_wr); m_breason.sample(reason); m_kr.sample(is_wr * 3 + reason);
`endif
    endfunction

    function void sample_ev(dma_ev_e e);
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
        s = $sformatf("\n  cg_job   %6.2f%%  (che do x PRIO, do dai, lech dia chi, moc 4 KB, loi, LEN - OUT_LEN, nguong)", cg_job.get_inst_coverage());
        s = {s, $sformatf("\n  cg_burst %6.2f%%  (doc / ghi x du 16 / phan cuoi / moc 4 KB)", cg_burst.get_inst_coverage())};
        s = {s, $sformatf("\n  cg_bp    %6.2f%%  (ep R, W, stream vao, stream ra)", cg_bp.get_inst_coverage())};
        s = {s, $sformatf("\n  cg_reg   %6.2f%%  (truy cap thanh ghi, ma CODE, ghi luc ban)", cg_reg.get_inst_coverage())};
`else
        man_cp all[$];
        all = '{m_thr, m_mode, m_prio, m_nrd, m_nwr, m_mis, m_rd4k, m_wr4k, m_err, m_rel, m_mp, m_me,
                m_bkind, m_breason, m_kr, m_r, m_w, m_in, m_out, m_ev};
        s = "\n  (NO_SVVERIF: dem bin bang tay)";
        foreach (all[i]) s = {s, $sformatf("\n  %-16s %6.2f%%", all[i].name, all[i].pct())};
`endif
        `uvm_info("COV", $sformatf("Functional coverage sau %0d job:%s", n_jobs, s), UVM_NONE)
    endfunction
endclass
