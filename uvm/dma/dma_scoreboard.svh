// =============================================================================
// dma_scoreboard.svh : scoreboard cua DMA
//   Dung lai tung lan chay chi tu bus:
//     - ghi SRC / DST / LEN / OUT_LEN khi ranh, ghi CTRL.START -> bat dau
//       (chup lai vung nguon trong bo nho luc bat dau)
//     - moi burst doc / ghi tren cong master AXI4, moi word stream vao / ra
//     - done_o len 1 -> ket thuc
//   Kiem tra:
//     - dia chi + do dai tung burst dung dac ta: burst sau bat dau o cuoi burst
//       truoc, do dai = min(16, so word con lai, so word toi moc 4 KB)
//     - du lieu ghi = nguon (memcpy), nguong > 128 (threshold), stream vao (stream);
//       stream ra = nguon theo dung thu tu
//     - het lan chay: du burst, du word, bo nho dich dung; co SLVERR thi DMA
//       dung ngay sau burst do, khong phat them burst nao
//     - STATUS / CODE / CYCLES doc sau khi xong; CYCLES = so cycle tu START toi
//       DONE; hiprio_o = BUSY && PRIO dung tung cycle
//     - ghi cau hinh / START luc ban bi bo qua; o trong doc ra 0
//   Monitor bus thanh ghi gui giao dich luc co B (tre hon luc DMA bat dau vai
//   cycle), nen cac su kien phia DMA den truoc khi biet START duoc giu lai trong
//   hang doi `pend` roi xu ly ngay sau START.
// =============================================================================

`uvm_analysis_imp_decl(_axil)
`uvm_analysis_imp_decl(_mem)
`uvm_analysis_imp_decl(_sin)
`uvm_analysis_imp_decl(_sout)
`uvm_analysis_imp_decl(_side)

class dma_side_ev extends uvm_object;
    time         t_done;          // canh clock ma done_o len 1
    int unsigned hi_total;        // tong so cycle hiprio_o = 1 tu dau mo phong
    `uvm_object_utils(dma_side_ev)
    function new(string name = "dma_side_ev"); super.new(name); endfunction
endclass

class dma_side_monitor extends uvm_monitor;
    `uvm_component_utils(dma_side_monitor)
    virtual dma_side_if vif;
    uvm_analysis_port #(dma_side_ev) ap;
    int unsigned hi_total;
    time         period = 10ns;
    function new(string name, uvm_component parent); super.new(name, parent); ap = new("ap", this); endfunction
    task run_phase(uvm_phase phase);
        bit done_q = 0;
        forever begin
            @(posedge vif.clk);
            if (!vif.rst_n) begin done_q = 0; continue; end
            if (vif.hiprio) hi_total++;
            if (vif.done && !done_q) begin
                dma_side_ev e = dma_side_ev::type_id::create("e");
                e.t_done = $time - period;        // done doi o canh truoc canh dang lay mau
                e.hi_total = hi_total;
                ap.write(e);
            end
            done_q = vif.done;
        end
    endtask
endclass

class dma_scoreboard extends uvm_scoreboard;
    `uvm_component_utils(dma_scoreboard)

    uvm_analysis_imp_axil #(axil_item,   dma_scoreboard) axil_imp;
    uvm_analysis_imp_mem  #(axi4_burst,  dma_scoreboard) mem_imp;
    uvm_analysis_imp_sin  #(axis_item,   dma_scoreboard) sin_imp;     // TB -> DMA s_axis
    uvm_analysis_imp_sout #(axis_item,   dma_scoreboard) sout_imp;    // DMA m_axis -> TB
    uvm_analysis_imp_side #(dma_side_ev, dma_scoreboard) side_imp;
    dma_cov      cov;
    axi4_mem     mem;
    axi4_monitor mem_mon;
    time         period = 10ns;

    // Thanh ghi nhu DUT dang giu
    bit [31:0] r_src, r_dst, r_len, r_olen;

    // Lan chay hien tai / gan nhat
    bit          started, active, done_seen, j_err;
    int unsigned j_id, j_mode, j_prio, n_rd, n_wr;
    bit [31:0]   src_a, dst_a, rd_next, wr_next;
    int unsigned rd_left, wr_left, n_out, hi_start;
    time         t_start, t_done;
    bit [31:0]   snap[$], sin_q[$];
    int unsigned bad_job;
    dma_job_obs  obs;
    int unsigned rg0, ws0, cycles_exp;

    uvm_object   pend[$];

    int unsigned n_jobs_ok, n_jobs_bad, n_bursts, n_words, n_checks, n_errs;

    function new(string name, uvm_component parent);
        super.new(name, parent);
        axil_imp = new("axil_imp", this); mem_imp = new("mem_imp", this);
        sin_imp = new("sin_imp", this); sout_imp = new("sout_imp", this); side_imp = new("side_imp", this);
    endfunction

    function void err(string m);
        n_errs++; bad_job++;
        `uvm_error("SB", m)
    endfunction
    function void ev(dma_ev_e e); if (cov != null) cov.sample_ev(e); endfunction

    static function bit [31:0] thresh(bit [31:0] d);
        for (int b = 0; b < 4; b++) d[8*b +: 8] = (d[8*b +: 8] > 8'd128) ? 8'hFF : 8'h00;
        return d;
    endfunction
    static function int unsigned blen(int unsigned left, bit [31:0] a);
        int unsigned to4k = 1024 - a[11:2], m = 16;
        if (left < m) m = left;
        if (to4k < m) m = to4k;
        return m;
    endfunction
    function bit busy_at(time t);
        return started && t > t_start && (!done_seen || t <= t_done);
    endfunction
    function bit [31:0] exp_wr(int unsigned i);
        if (j_mode == 2) return (i < sin_q.size()) ? sin_q[i] : 32'hDEAD_BEEF;
        if (j_mode == 1) return thresh(snap[i]);
        return snap[i];
    endfunction

    // ------------------------------------------------------------------ START
    function void start_job(bit [31:0] ctrl, time t);
        started = 1; active = 1; done_seen = 0; j_err = 0; bad_job = 0;
        j_id++; t_start = t;
        j_mode = ctrl[2:1]; j_prio = ctrl[3];
        src_a = {r_src[31:2], 2'b00}; dst_a = {r_dst[31:2], 2'b00};
        n_rd = r_len >> 2;
        n_wr = (j_mode == 2) ? (r_olen >> 2) : n_rd;
        rd_next = src_a; wr_next = dst_a; rd_left = n_rd; wr_left = n_wr; n_out = 0;
        snap.delete(); sin_q.delete();
        for (int i = 0; i < n_rd; i++) snap.push_back(mem.read(src_a + 4 * i));
        obs = dma_job_obs::type_id::create("obs");
        foreach (snap[i])
            for (int b = 0; b < 4; b++) begin
                if (snap[i][8*b +: 8] == 8'd128) obs.thr_128 = 1;
                if (snap[i][8*b +: 8] == 8'd129) obs.thr_129 = 1;
            end
        obs.mode = j_mode; obs.prio = j_prio; obs.n_rd = n_rd; obs.n_wr = n_wr;
        obs.misalign = (r_src[1:0] != 0) || (r_dst[1:0] != 0) || (r_len[1:0] != 0);
        rg0 = mem_mon.r_gap; ws0 = mem_mon.w_stall;
        `uvm_info("SB", $sformatf("lan %0d bat dau: mode=%0d prio=%0d src=%08h dst=%08h %0d word doc, %0d word ghi",
                  j_id, j_mode, j_prio, src_a, dst_a, n_rd, n_wr), UVM_MEDIUM)
        while (pend.size()) begin
            uvm_object o = pend.pop_front();
            axi4_burst b; axis_item x; dma_side_ev e;
            if ($cast(b, o)) do_burst(b);
            else if ($cast(e, o)) do_done(e);
            else if ($cast(x, o)) begin
                if (x.get_name() == "sin") do_sin(x); else do_sout(x);
            end
        end
    endfunction

    // ------------------------------------------------------------------ bo nho
    function void write_mem(axi4_burst b);
        if (!active) begin pend.push_back(b); return; end
        do_burst(b);
    endfunction

    function void do_burst(axi4_burst b);
        bit wr = (b.kind == AXI4_WRITE);
        bit [31:0] exp_a = wr ? wr_next : rd_next;
        int unsigned left = wr ? wr_left : rd_left;
        int unsigned exp_n = blen(left, exp_a);
        int unsigned n = b.len + 1;
        n_bursts++; n_checks++;
        if (!active) begin err($sformatf("burst %s khi DMA khong chay", b.convert2string())); return; end
        if (j_err) begin err($sformatf("DMA van phat burst %s sau khi da gap SLVERR", b.convert2string())); return; end
        if (left == 0) begin err($sformatf("burst thua: %s", b.convert2string())); return; end
        if (b.addr != exp_a || n != exp_n)
            err($sformatf("burst %s, mong @%08h len=%0d (con %0d word, %0d word toi moc 4 KB)",
                          b.convert2string(), exp_a, exp_n, left, 1024 - exp_a[11:2]));
        if (b.addr[11:2] + n > 1024) err($sformatf("burst %s vuot moc 4 KB", b.convert2string()));
        if (cov != null) cov.sample_burst(wr, n == 16 ? 0 : (n == left ? 1 : 2));
        if (n < 16 && n < left) begin if (wr) obs.wr_4k = 1; else obs.rd_4k = 1; end
        if (wr) begin
            for (int i = 0; i < b.data.size(); i++) begin
                int unsigned k = (b.addr - dst_a) / 4 + i;
                n_words++;
                if (j_mode == 2 && k >= sin_q.size())
                    err($sformatf("ghi word %0d o @%08h truoc khi nhan no tu s_axis", k, b.addr + 4 * i));
                else if (b.data[i] !== exp_wr(k))
                    err($sformatf("ghi @%08h = %08h, mong %08h (word %0d)", b.addr + 4 * i, b.data[i], exp_wr(k), k));
                if (b.strb[i] != 4'hF) err($sformatf("wstrb = %h o @%08h, mong F", b.strb[i], b.addr + 4 * i));
            end
            wr_next = b.addr + 4 * n; wr_left = (n > left) ? 0 : left - n;
        end else begin
            rd_next = b.addr + 4 * n; rd_left = (n > left) ? 0 : left - n;
        end
        if (b.any_err()) begin
            j_err = 1; obs.err = wr ? 2 : 1;
            `uvm_info("SB", $sformatf("lan %0d: bo nho tra SLVERR o burst %s, DMA phai dung", j_id, b.convert2string()), UVM_MEDIUM)
        end
    endfunction

    // ------------------------------------------------------------------ stream
    function void write_sin(axis_item x);
        x.set_name("sin");
        if (!active) begin pend.push_back(x); return; end
        do_sin(x);
    endfunction
    function void do_sin(axis_item x);
        if (!active || j_mode != 2) begin err("s_axis bat tay khi DMA khong o che do stream"); return; end
        obs.in_gap += x.gap;
        sin_q.push_back(x.data[0]);
        if (sin_q.size() > n_wr) err("DMA nhan word s_axis thua (qua OUT_LEN)");
    endfunction

    function void write_sout(axis_item x);
        x.set_name("sout");
        if (!active) begin pend.push_back(x); return; end
        do_sout(x);
    endfunction
    function void do_sout(axis_item x);
        if (!active || j_mode != 2) begin err("m_axis co word khi DMA khong o che do stream"); return; end
        obs.out_stall += x.stall;
        n_checks++; n_words++;
        if (n_out >= n_rd) err($sformatf("m_axis ra word thua: %08h", x.data[0]));
        else if (x.data[0] !== snap[n_out])
            err($sformatf("m_axis word %0d = %08h, mong %08h (@%08h)", n_out, x.data[0], snap[n_out], src_a + 4 * n_out));
        n_out++;
    endfunction

    // ------------------------------------------------------------------ DONE
    function void write_side(dma_side_ev e);
        if (!active) begin pend.push_back(e); return; end
        do_done(e);
    endfunction
    function void do_done(dma_side_ev e);
        int unsigned hi;
        if (!active) begin err("done_o len 1 khi khong co lan chay nao"); return; end
        t_done = e.t_done; done_seen = 1; active = 0;
        cycles_exp = (t_done - t_start) / period;
        hi = e.hi_total - hi_start;
        n_checks += 3;
        if (!j_err) begin
            if (rd_left != 0 || wr_left != 0)
                err($sformatf("lan %0d bao DONE khi con %0d word chua doc, %0d word chua ghi", j_id, rd_left, wr_left));
            if (j_mode == 2 && n_out != n_rd)
                err($sformatf("lan %0d bao DONE khi m_axis moi ra %0d / %0d word", j_id, n_out, n_rd));
            for (int i = 0; i < n_wr; i++)
                if (mem.read(dst_a + 4 * i) !== exp_wr(i)) begin
                    err($sformatf("bo nho dich @%08h = %08h, mong %08h", dst_a + 4 * i, mem.read(dst_a + 4 * i), exp_wr(i)));
                    break;
                end
        end
        if (hi != (j_prio ? cycles_exp : 0))
            err($sformatf("hiprio_o len %0d cycle, mong %0d (PRIO=%0d, %0d cycle chay)", hi, j_prio ? cycles_exp : 0, j_prio, cycles_exp));
        hi_start = e.hi_total;
        obs.n_cycles = cycles_exp;
        obs.r_gap = mem_mon.r_gap - rg0; obs.w_stall = mem_mon.w_stall - ws0;
        if (bad_job == 0) n_jobs_ok++; else n_jobs_bad++;
        begin
            string tag = j_err ? " (dung vi SLVERR)" : "";
            string res = (bad_job == 0) ? "khop" : "SAI";
            `uvm_info("SB", $sformatf("lan %0d xong sau %0d cycle%s: %s", j_id, cycles_exp, tag, res), UVM_LOW)
        end
        if (cov != null) cov.sample_job(obs);
    endfunction

    // ------------------------------------------------------------------ thanh ghi
    function void write_axil(axil_item t);
        bit [7:0] off = t.addr[7:0];
        bit busy = busy_at(t.t_req);
        if (t.resp != 2'b00) err($sformatf("S1 tra SLVERR cho %s", t.convert2string()));
        if (t.kind == AXIL_WRITE) begin
            case (off)
                8'h00, 8'h04, 8'h08, 8'h14: begin
                    ev(off == 8'h00 ? DEV_SRC_W : off == 8'h04 ? DEV_DST_W : off == 8'h08 ? DEV_LEN_W : DEV_OLEN_W);
                    if (busy) ev(DEV_CFG_BUSY_IGN);
                    else case (off)
                        8'h00: r_src = t.data;
                        8'h04: r_dst = t.data;
                        8'h08: r_len = t.data;
                        8'h14: r_olen = t.data;
                    endcase
                end
                8'h0C: begin
                    if (!t.data[0]) ev(DEV_CTRL_NOSTART);
                    else if (busy) ev(DEV_START_BUSY_IGN);
                    else begin ev(DEV_CTRL_START); start_job(t.data, t.t_req); end
                end
                8'h10, 8'h18: ev(DEV_RO_W);
                default: ev(DEV_UNMAPPED_W);
            endcase
        end else begin
            bit after = done_seen && t.t_req > t_done;      // doc sau khi lan gan nhat xong
            bit [31:0] e;
            bit        chk = 1;
            case (off)
                8'h00: begin ev(DEV_SRC_R); e = r_src; end
                8'h04: begin ev(DEV_DST_R); e = r_dst; end
                8'h08: begin ev(DEV_LEN_R); e = r_len; end
                8'h14: begin ev(DEV_OLEN_R); e = r_olen; end
                8'h0C: begin
                    e = !started ? 0 : busy ? 1 : after ? (j_err ? 3 : 2) : 1;
                    chk = !started || busy || after;
                    ev(dma_ev_e'(DEV_CODE_0 + t.data[1:0]));
                end
                8'h10: begin
                    ev(DEV_STATUS_R);
                    e = !started ? 0 : after ? {29'd0, j_err, 2'b10} : 32'h1;
                    chk = !started || busy || after;
                end
                8'h18: begin ev(DEV_CYC_R); e = after ? cycles_exp : 0; chk = after; end
                default: begin ev(DEV_UNMAPPED_R); e = 0; end
            endcase
            if (chk) begin
                n_checks++;
                if (t.data !== e) err($sformatf("doc %02h = %08h, mong %08h", off, t.data, e));
            end
        end
    endfunction

    function void check_phase(uvm_phase phase);
        if (active) err($sformatf("het mo phong ma lan %0d chua xong (con %0d word doc, %0d word ghi)", j_id, rd_left, wr_left));
        if (pend.size()) err($sformatf("%0d su kien phia DMA xay ra khi khong co lan chay nao", pend.size()));
    endfunction

    function void report_phase(uvm_phase phase);
        `uvm_info("SB", $sformatf("Scoreboard: %0d lan chay khop, %0d sai; %0d burst, %0d word da so; %0d kiem tra, %0d loi",
                  n_jobs_ok, n_jobs_bad, n_bursts, n_words, n_checks, n_errs), UVM_NONE)
    endfunction
endclass
