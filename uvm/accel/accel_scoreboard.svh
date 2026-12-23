// =============================================================================
// accel_scoreboard.svh : scoreboard cua accelerator
//   Tu dung lai tung job CHI tu nhung gi thay tren bus (monitor), khong hoi test:
//     - ghi SHAPE / CTRL khi ranh  -> cau hinh; CTRL.START -> bat dau job
//     - word vao: stream s_axis (che do DMA) hoac ghi DATA_IN OKAY (che do PIO)
//     - word ra : stream m_axis hoac doc DATA_OUT OKAY
//   Khi du stream vao, goi accel_ref::conv de co stream ra mong doi va so tung word.
//   Kiem tra them:
//     - SLVERR dung luc (DATA_IN / DATA_OUT khi khong duoc phep), khong SLVERR sai luc
//     - ghi CTRL / SHAPE luc dang ban bi bo qua
//     - CYC_COMPUTE doc sau job = Hout * Wout * 9
//     - STATUS khong bao DONE khi chua ra du word
// =============================================================================

`uvm_analysis_imp_decl(_axil)
`uvm_analysis_imp_decl(_sin)
`uvm_analysis_imp_decl(_sout)

class accel_scoreboard extends uvm_scoreboard;
    `uvm_component_utils(accel_scoreboard)

    uvm_analysis_imp_axil #(axil_item, accel_scoreboard) axil_imp;
    uvm_analysis_imp_sin  #(axis_item, accel_scoreboard) sin_imp;
    uvm_analysis_imp_sout #(axis_item, accel_scoreboard) sout_imp;
    accel_cov cov;

    // Thanh ghi cau hinh nhu DUT dang giu
    bit [6:0] sh_h = 3, sh_w = 3;
    bit       c_pio, c_pad, c_relu;

    // Job dang chay
    bit          active, exp_ready;
    int unsigned j_h, j_w, j_nin, j_nout, j_id;
    bit          j_pio, j_pad, j_relu;
    bit [31:0]   in_q[$], exp_q[$], got_q[$];
    int unsigned n_cmp_job, n_bad_job;
    accel_job_obs obs;

    // Sau job: gia tri CYC_COMPUTE mong doi
    bit          last_valid;
    int unsigned last_cyc_compute;

    // Thong ke
    int unsigned n_jobs_ok, n_jobs_bad, n_words_cmp, n_words_bad, n_checks, n_errs;
    int unsigned n_ev[accel_ev_e];

    function new(string name, uvm_component parent);
        super.new(name, parent);
        axil_imp = new("axil_imp", this);
        sin_imp  = new("sin_imp", this);
        sout_imp = new("sout_imp", this);
    endfunction

    function void err(string msg);
        n_errs++;
        `uvm_error("SB", msg)
    endfunction

    function void ev(accel_ev_e e);
        n_ev[e]++;
        if (cov != null) cov.sample_ev(e);
    endfunction

    function void start_job();
        active = 1; exp_ready = 0;
        j_h = sh_h; j_w = sh_w; j_pio = c_pio; j_pad = c_pad; j_relu = c_relu;
        j_nin  = 608 + j_h * j_w * 4;
        j_nout = (j_pad ? j_h * j_w : (j_h - 2) * (j_w - 2)) * 4;
        in_q.delete(); exp_q.delete(); got_q.delete();
        n_cmp_job = 0; n_bad_job = 0; last_valid = 0;
        obs = accel_job_obs::type_id::create("obs");
        obs.h = j_h; obs.w = j_w; obs.pad = j_pad; obs.relu = j_relu; obs.pio = j_pio;
        j_id++;
        `uvm_info("SB", $sformatf("job %0d bat dau: %0dx%0d pad=%0d relu=%0d %s, cho %0d word vao, %0d word ra",
                  j_id, j_h, j_w, j_pad, j_relu, j_pio ? "PIO" : "STREAM", j_nin, j_nout), UVM_MEDIUM)
    endfunction

    function void push_in(bit [31:0] d);
        if (in_q.size() >= j_nin) begin err("job nhan word vao thua"); return; end
        in_q.push_back(d);
        if (in_q.size() == j_nin) begin
            accel_ref::conv(j_h, j_w, j_pad, j_relu, in_q, exp_q);
            exp_ready = 1;
            analyse_inputs();
            foreach (got_q[i]) cmp(i, got_q[i]);
            if (got_q.size() == j_nout) end_job();
        end
    endfunction

    function void push_out(bit [31:0] d);
        int unsigned i = got_q.size();
        if (i >= j_nout) begin err($sformatf("job %0d ra word thua: %08h", j_id, d)); return; end
        got_q.push_back(d);
        if (exp_ready) begin
            cmp(i, d);
            if (got_q.size() == j_nout) end_job();
        end
    endfunction

    function void cmp(int unsigned i, bit [31:0] d);
        n_words_cmp++; n_cmp_job++;
        if (d !== exp_q[i]) begin
            n_words_bad++; n_bad_job++;
            if (n_bad_job <= 5)
                err($sformatf("job %0d word ra %0d (pixel %0d, kenh %0d..%0d) = %08h, mong %08h",
                              j_id, i, i / 4, (i % 4) * 4, (i % 4) * 4 + 3, d, exp_q[i]));
        end
    endfunction

    function void analyse_inputs();
        obs.img_zero = 1; obs.w_extreme = 1;
        for (int i = 0; i < 576; i++)
            for (int b = 0; b < 4; b++) begin
                bit [7:0] v = in_q[i] >> (8 * b);
                if (v != 8'h80 && v != 8'h7F) obs.w_extreme = 0;
            end
        for (int i = 608; i < j_nin; i++) if (in_q[i] != 0) obs.img_zero = 0;
        for (int c = 0; c < 16; c++) obs.qs[c] = in_q[592 + c][20:16];
    endfunction

    function void end_job();
        foreach (exp_q[i])
            for (int b = 0; b < 4; b++) begin
                byte v = byte'(exp_q[i] >> (8 * b));
                obs.n_bytes++;
                if (v == 127) obs.n_sat_hi++;
                if (v == -128) obs.n_sat_lo++;
                if (v == 0) obs.n_zero++;
            end
        active = 0;
        last_valid = 1;
        last_cyc_compute = (j_pad ? j_h * j_w : (j_h - 2) * (j_w - 2)) * 9;
        if (n_bad_job == 0) n_jobs_ok++; else n_jobs_bad++;
        `uvm_info("SB", $sformatf("job %0d xong: %0dx%0d %s, %0d/%0d word ra khop", j_id, j_h, j_w,
                  j_pio ? "PIO" : "STREAM", n_cmp_job - n_bad_job, n_cmp_job), UVM_LOW)
        if (cov != null) cov.sample_job(obs);
    endfunction

    // ---------------------------------------------------------------- AXI4-Lite
    function void write_axil(axil_item t);
        bit [7:0] off = t.addr[7:0];
        bit ok = (t.resp == 2'b00);
        if (t.kind == AXIL_WRITE) begin
            case (off)
                8'h00: begin
                    ev(EV_CTRL_W);
                    if (!ok) err("ghi CTRL bi SLVERR");
                    else if (active) ev(EV_CTRL_BUSY_IGN);
                    else begin
                        c_pio = t.data[1]; c_pad = t.data[2]; c_relu = t.data[3];
                        if (t.data[0]) start_job();
                    end
                end
                8'h08: begin
                    ev(EV_SHAPE_W);
                    if (!ok) err("ghi SHAPE bi SLVERR");
                    else if (active) ev(EV_SHAPE_BUSY_IGN);
                    else begin sh_h = t.data[6:0]; sh_w = t.data[14:8]; end
                end
                8'h10: begin
                    bit accept = active && j_pio && in_q.size() < j_nin;
                    ev(EV_DIN_W);
                    n_checks++;
                    if (ok && accept) push_in(t.data);
                    else if (ok) err("ghi DATA_IN tra OKAY trong khi accelerator khong the nhan");
                    else if (accept) err("ghi DATA_IN bi SLVERR trong khi accelerator dang cho du lieu");
                    else if (active && j_pio) ev(EV_DIN_FULL_ERR);
                    else ev(EV_DIN_IDLE_ERR);
                end
                8'h04, 8'h14, 8'h18, 8'h20, 8'h24, 8'h28, 8'h2C: begin
                    ev(EV_RO_W);
                    if (!ok) err($sformatf("ghi thanh ghi chi doc %02h bi SLVERR", off));
                end
                default: begin
                    ev(EV_UNMAPPED_W);
                    if (!ok) err($sformatf("ghi dia chi trong %02h bi SLVERR", off));
                end
            endcase
        end else begin
            case (off)
                8'h00: begin
                    ev(EV_CTRL_R); n_checks++;
                    if (ok && t.data !== {28'd0, c_relu, c_pad, c_pio, 1'b0})
                        err($sformatf("doc CTRL = %08h, mong %08h", t.data, {28'd0, c_relu, c_pad, c_pio, 1'b0}));
                end
                8'h04: begin
                    ev(EV_STATUS_R);
                    if (t.data[1] && active) err("STATUS bao DONE khi chua ra du word");
                end
                8'h08: begin
                    ev(EV_SHAPE_R); n_checks++;
                    if (t.data !== {17'd0, sh_w, 1'b0, sh_h})
                        err($sformatf("doc SHAPE = %08h, mong %08h", t.data, {17'd0, sh_w, 1'b0, sh_h}));
                end
                8'h14: begin
                    ev(EV_DOUT_R);
                    if (ok) begin
                        if (active && j_pio) push_out(t.data);
                        else err("doc DATA_OUT tra OKAY khi khong co job PIO");
                    end else begin
                        ev(EV_DOUT_IDLE_ERR);
                        if (active && j_pio && in_q.size() == j_nin && got_q.size() < j_nout)
                            err("doc DATA_OUT bi SLVERR khi accelerator con dang tinh");
                    end
                end
                8'h18: ev(EV_FIFO_R);
                8'h20: begin
                    ev(EV_CYC_C_R);
                    if (last_valid && !active) begin
                        n_checks++;
                        if (t.data != last_cyc_compute)
                            err($sformatf("CYC_COMPUTE = %0d, mong Hout*Wout*9 = %0d", t.data, last_cyc_compute));
                    end
                end
                8'h24: ev(EV_CYC_W_R);
                8'h28: ev(EV_CYC_S_R);
                8'h2C: ev(EV_CYC_T_R);
                default: begin
                    ev(EV_UNMAPPED_R); n_checks++;
                    if (!ok || t.data != 0) err($sformatf("doc dia chi trong %02h = %08h resp %0d, mong 0 OKAY", off, t.data, t.resp));
                end
            endcase
            if (off != 8'h14 && off != 8'h10 && !ok) err($sformatf("doc %02h bi SLVERR", off));
        end
    endfunction

    // ---------------------------------------------------------------- Stream
    function void write_sin(axis_item t);
        if (!active || j_pio) begin err("s_axis bat tay khi accelerator khong o che do stream"); return; end
        obs.in_gap += t.gap; obs.in_cycles += t.gap + t.stall + 1;
        push_in(t.data[0]);
    endfunction

    function void write_sout(axis_item t);
        if (!active || j_pio) begin err("m_axis co word khi khong co job stream"); return; end
        obs.out_stall += t.stall; obs.out_cycles += t.stall + 1;
        push_out(t.data[0]);
    endfunction

    function void check_phase(uvm_phase phase);
        if (active) err($sformatf("het mo phong ma job %0d chua xong: %0d/%0d word vao, %0d/%0d word ra",
                                  j_id, in_q.size(), j_nin, got_q.size(), j_nout));
    endfunction

    function void report_phase(uvm_phase phase);
        `uvm_info("SB", $sformatf("Scoreboard: %0d job khop, %0d job sai; %0d word ra da so, %0d sai; %0d kiem tra thanh ghi / loi bus, %0d loi",
                  n_jobs_ok, n_jobs_bad, n_words_cmp, n_words_bad, n_checks, n_errs), UVM_NONE)
    endfunction
endclass
