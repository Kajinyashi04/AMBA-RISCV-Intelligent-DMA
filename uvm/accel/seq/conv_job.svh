// =============================================================================
// conv_job.svh : mot job conv cho accelerator, va mo hinh tham chieu (ref)
//
//   conv_job: cau hinh ngau nhien co rang buoc (H, W, PAD, RELU, che do
//   STREAM / PIO, loai du lieu, muc back-pressure), roi sinh stream vao:
//     576 word trong so, 16 bias, 16 requant (M bit 15:0, S bit 20:16),
//     H*W*4 word anh (HWC, byte thap truoc).
//   Rang buoc dung randomize(); khi bien dich voi +define+NO_SVVERIF (Questa
//   Starter khong co license randomize) thi dung manual_rand() voi $urandom.
//
//   accel_ref::conv: tinh dung bit nhu model/conv_golden.py.
// =============================================================================

class conv_job extends uvm_sequence_item;
    rand bit [6:0]     h, w;
    rand bit           pad, relu;
    rand accel_mode_e  mode;
    rand accel_data_e  kind;
    rand int unsigned  in_valid_pct;     // stream vao: % cycle co tvalid
    rand int unsigned  out_ready_pct;    // stream ra : % cycle co tready
    rand int unsigned  axil_dly;         // tre toi da moi kenh AXI4-Lite

    int unsigned max_pix     = 4096;     // H*W toi da (bo dem anh)
    int unsigned max_pio_pix = 100;      // PIO cham (moi word 1 giao dich bus) nen nho hon

    bit [31:0] words[$];                 // stream vao, sinh trong post_randomize()

    constraint c_shape {
        h inside {[3:64]};  w inside {[3:64]};
        h * w <= max_pix;
        (mode == MODE_PIO) -> (h * w <= max_pio_pix);
    }
    constraint c_dist {
        h dist { 3 := 10, [4:8] :/ 30, [9:16] :/ 30, [17:32] :/ 20, [33:64] :/ 10 };
        w dist { 3 := 10, [4:8] :/ 30, [9:16] :/ 30, [17:32] :/ 20, [33:64] :/ 10 };
        mode dist { MODE_STREAM := 3, MODE_PIO := 1 };
    }
    constraint c_bp {
        in_valid_pct  dist { 100 := 30, [50:99] :/ 40, [10:49] :/ 30 };
        out_ready_pct dist { 100 := 30, [50:99] :/ 40, [10:49] :/ 30 };
        axil_dly inside {[0:3]};
    }

    `uvm_object_utils(conv_job)
    function new(string name = "conv_job"); super.new(name); endfunction

    virtual function string convert2string();
        return $sformatf("%0dx%0d pad=%0d relu=%0d %s %s in_valid=%0d%% out_ready=%0d%% axil_dly=%0d",
                         h, w, pad, relu, mode.name(), kind.name(), in_valid_pct, out_ready_pct, axil_dly);
    endfunction

    function int unsigned n_in();  return 608 + h * w * 4; endfunction
    function int unsigned n_out(); return (pad ? h * w : (h - 2) * (w - 2)) * 4; endfunction

    function void post_randomize(); gen_data(); endfunction

    // Ngau nhien hoa ma khong can randomize() (cho Questa Starter)
    function int unsigned pick_dim();
        int unsigned r = $urandom_range(99, 0);
        if (r < 10) return 3;
        if (r < 40) return $urandom_range(8, 4);
        if (r < 70) return $urandom_range(16, 9);
        if (r < 90) return $urandom_range(32, 17);
        return $urandom_range(64, 33);
    endfunction
    function int unsigned pick_pct();
        int unsigned r = $urandom_range(99, 0);
        if (r < 30) return 100;
        if (r < 70) return $urandom_range(99, 50);
        return $urandom_range(49, 10);
    endfunction
    function void manual_rand();
        mode = ($urandom_range(3, 0) == 0) ? MODE_PIO : MODE_STREAM;
        do begin
            h = pick_dim(); w = pick_dim();
        end while (h * w > max_pix || (mode == MODE_PIO && h * w > max_pio_pix));
        pad  = $urandom_range(1, 0);
        relu = $urandom_range(1, 0);
        kind = accel_data_e'($urandom_range(3, 0));
        in_valid_pct  = pick_pct();
        out_ready_pct = pick_pct();
        axil_dly = $urandom_range(3, 0);
        gen_data();
    endfunction

    // Goi tu sequence: randomize() neu co, khong thi manual_rand()
    function bit do_rand();
`ifdef NO_SVVERIF
        manual_rand();
        return 1;
`else
        return this.randomize();
`endif
    endfunction

    // Job dinh truoc (test smoke / loi)
    function void set_job(int hh, int ww, bit p, bit r, accel_mode_e m, accel_data_e k = DATA_RANDOM);
        h = hh; w = ww; pad = p; relu = r; mode = m; kind = k;
        in_valid_pct = 100; out_ready_pct = 100; axil_dly = 0;
        gen_data();
    endfunction

    static function byte rnd8();
        return byte'($urandom_range(255, 0));
    endfunction

    function void gen_data();
        bit [7:0]  wb[2304];
        int        bias[16];
        int        qm[16], qs[16];
        bit [7:0]  px[4];
        static int edge_bias[16] = '{126, 127, 128, 129, -127, -128, -129, -130,
                                     253, 254, 255, 256, -255, -256, -257, -258};
        words.delete();
        foreach (wb[i]) wb[i] = (kind == DATA_EXTREME) ? ($urandom_range(1, 0) ? 8'h80 : 8'h7F) : rnd8();
        for (int c = 0; c < 16; c++) begin
            case (kind)
                DATA_EDGE: begin bias[c] = edge_bias[c]; qm[c] = 1; qs[c] = (c < 8) ? 0 : 1; end
                DATA_SHIFT: begin
                    bias[c] = int'($urandom_range(2 * (1 << 20) - 1, 0)) - (1 << 20);
                    qm[c] = $urandom_range(65535, 1); qs[c] = $urandom_range(31, 0);
                end
                default: begin
                    bias[c] = int'($urandom_range(2 * (1 << 20) - 1, 0)) - (1 << 20);
                    qm[c] = $urandom_range(65535, 1); qs[c] = $urandom_range(31, 27);
                end
            endcase
        end
        if (kind == DATA_RANDOM || kind == DATA_EXTREME) begin qm[0] = 1; qs[0] = 0; end
        for (int i = 0; i < 576; i++) words.push_back({wb[4*i+3], wb[4*i+2], wb[4*i+1], wb[4*i]});
        for (int c = 0; c < 16; c++) words.push_back(bias[c]);
        for (int c = 0; c < 16; c++) words.push_back({11'd0, qs[c][4:0], qm[c][15:0]});
        for (int i = 0; i < h * w * 4; i++) begin
            foreach (px[b])
                case (kind)
                    DATA_EDGE:    px[b] = 8'h00;
                    DATA_EXTREME: px[b] = $urandom_range(1, 0) ? 8'h80 : 8'h7F;
                    default:      px[b] = rnd8();
                endcase
            words.push_back({px[3], px[2], px[1], px[0]});
        end
    endfunction
endclass
