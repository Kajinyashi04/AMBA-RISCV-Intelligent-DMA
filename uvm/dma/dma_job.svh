// =============================================================================
// dma_job.svh : mot lan chay DMA
//   Cau hinh ngau nhien co rang buoc: che do (memcpy / threshold / stream), PRIO,
//   SRC, DST, LEN, OUT_LEN (stream), loi chen vao (doc / ghi tra SLVERR), muc
//   ep cua bo nho, cua stream, tre bus thanh ghi.
//   Vung nguon va dich khong chong nhau (neu chong, ket qua phu thuoc thu tu
//   doc / ghi ben trong DMA, khong phai dac ta).
//   Khong co license randomize (+define+NO_SVVERIF): manual_rand() voi $urandom.
// =============================================================================

typedef enum bit [1:0] { DMA_MEMCPY = 2'd0, DMA_THRESH = 2'd1, DMA_STREAM = 2'd2 } dma_mode_e;
typedef enum bit [1:0] { ERR_NONE = 2'd0, ERR_READ = 2'd1, ERR_WRITE = 2'd2 } dma_err_e;

class dma_job extends uvm_sequence_item;
    rand dma_mode_e   mode;
    rand bit          prio;
    rand bit [31:0]   src, dst, len, out_len;
    rand dma_err_e    err;
    rand int unsigned err_word;          // word thu may (trong vung doc / ghi) tra SLVERR
    rand int unsigned ready_pct;         // arready / awready / wready cua bo nho
    rand int unsigned rvalid_pct;        // rvalid cua bo nho
    rand int unsigned max_bdly;          // tre B toi da
    rand int unsigned in_valid_pct;      // stream vao DMA (s_axis)
    rand int unsigned out_ready_pct;     // stream ra tu DMA (m_axis)
    rand int unsigned axil_dly;

    bit [31:0] in_words[$];              // word day vao s_axis (stream), sinh trong post_randomize
    bit [31:0] src_data[$];              // noi dung vung nguon, nap vao bo nho truoc khi chay

    constraint c_mode { mode dist { DMA_MEMCPY := 4, DMA_THRESH := 2, DMA_STREAM := 4 }; }
    constraint c_len {
        len dist { 0 := 2, 4 := 3, [8:60] :/ 15, 64 := 5, [68:1020] :/ 30, [1024:4096] :/ 30, [4100:8192] :/ 15 };
        out_len dist { 0 := 2, 4 := 3, [8:60] :/ 15, 64 := 5, [68:1020] :/ 30, [1024:4096] :/ 30 };
        len[1:0] dist { 0 := 9, [1:3] :/ 1 };              // 2 bit thap bi bo qua
        out_len[1:0] == 0;
        (mode != DMA_STREAM) -> out_len == 0;
    }
    constraint c_addr {
        src < 32'h0002_0000; dst < 32'h0002_0000;          // trong RAM 128 KB
        src + len <= 32'h0002_0000;
        dst + ((mode == DMA_STREAM) ? out_len : len) <= 32'h0002_0000;
        src[1:0] dist { 0 := 9, [1:3] :/ 1 };
        dst[1:0] dist { 0 := 9, [1:3] :/ 1 };
        src[11:0] dist { [12'hFC0:12'hFFC] :/ 3, [0:12'hFBF] :/ 7 };     // hay sat moc 4 KB
        dst[11:0] dist { [12'hFC0:12'hFFC] :/ 3, [0:12'hFBF] :/ 7 };
        // khong chong nhau
        ({src[31:2], 2'b00} + len + 4 <= {dst[31:2], 2'b00}) ||
        ({dst[31:2], 2'b00} + ((mode == DMA_STREAM) ? out_len : len) + 4 <= {src[31:2], 2'b00});
    }
    constraint c_err {
        err dist { ERR_NONE := 8, ERR_READ := 1, ERR_WRITE := 1 };
        (err == ERR_READ)  -> (len >= 4);
        (err == ERR_WRITE) -> (((mode == DMA_STREAM) ? out_len : len) >= 4);
        err_word < 4096;
    }
    constraint c_bp {
        ready_pct     dist { 100 := 3, [50:99] :/ 4, [20:49] :/ 3 };
        rvalid_pct    dist { 100 := 3, [50:99] :/ 4, [20:49] :/ 3 };
        max_bdly inside {[0:4]};
        in_valid_pct  dist { 100 := 3, [50:99] :/ 4, [10:49] :/ 3 };
        out_ready_pct dist { 100 := 3, [50:99] :/ 4, [10:49] :/ 3 };
        axil_dly inside {[0:3]};
    }

    `uvm_object_utils(dma_job)
    function new(string name = "dma_job"); super.new(name); endfunction

    function int unsigned n_rd(); return len >> 2; endfunction
    function int unsigned n_wr(); return (mode == DMA_STREAM ? out_len : len) >> 2; endfunction

    virtual function string convert2string();
        return $sformatf("%s prio=%0d src=%08h dst=%08h len=%0d out_len=%0d err=%s mem_ready=%0d%% rvalid=%0d%% in=%0d%% out=%0d%%",
                         mode.name(), prio, src, dst, len, out_len, err.name(), ready_pct, rvalid_pct,
                         in_valid_pct, out_ready_pct);
    endfunction

    function void post_randomize(); gen_data(); endfunction

    // Byte nguon: hay roi vao nguong 127 / 128 / 129 cua che do threshold
    static function bit [7:0] src_byte();
        case ($urandom_range(7, 0))
            0: return 8'd127;
            1: return 8'd128;
            2: return 8'd129;
            3: return $urandom_range(1, 0) ? 8'h00 : 8'hFF;
            default: return $urandom_range(255, 0);
        endcase
    endfunction

    function void gen_data();
        in_words.delete();
        src_data.delete();
        if (mode == DMA_STREAM)
            for (int i = 0; i < (out_len >> 2); i++) in_words.push_back($urandom());
        for (int i = 0; i < (len >> 2); i++)
            src_data.push_back({src_byte(), src_byte(), src_byte(), src_byte()});
    endfunction

    // Dia chi (byte) cua word bi loi, dua vao cfg cua bo nho
    function bit [31:0] err_addr();
        if (err == ERR_READ)  return {src[31:2], 2'b00} + 4 * (err_word % n_rd());
        if (err == ERR_WRITE) return {dst[31:2], 2'b00} + 4 * (err_word % n_wr());
        return 0;
    endfunction

    // --- Ngau nhien hoa khong can randomize() ---
    static function int unsigned pick_len(bit allow_big);
        int unsigned r = $urandom_range(99, 0);
        if (r < 2)  return 0;
        if (r < 5)  return 4;
        if (r < 20) return 4 * $urandom_range(15, 2);
        if (r < 25) return 64;
        if (r < 55) return 4 * $urandom_range(255, 17);
        if (r < 85 || !allow_big) return 4 * $urandom_range(1024, 256);
        return 4 * $urandom_range(2048, 1025);
    endfunction
    static function int unsigned pick_pct(int unsigned lo);
        int unsigned r = $urandom_range(9, 0);
        if (r < 3) return 100;
        if (r < 7) return $urandom_range(99, 50);
        return $urandom_range(49, lo);
    endfunction
    static function bit [31:0] pick_addr();
        bit [31:0] a = $urandom_range(32'h1_FFFF, 0);
        if ($urandom_range(9, 0) < 3) a[11:0] = 12'hFC0 + 4 * $urandom_range(15, 0);
        if ($urandom_range(9, 0) != 0) a[1:0] = 0;
        return a;
    endfunction
    function void manual_rand();
        int unsigned r = $urandom_range(9, 0);
        bit [31:0] s, d, wl;
        mode = (r < 4) ? DMA_MEMCPY : (r < 6) ? DMA_THRESH : DMA_STREAM;
        prio = $urandom_range(1, 0);
        len = pick_len(1);
        if ($urandom_range(9, 0) == 0) len[1:0] = $urandom_range(3, 1);
        out_len = (mode == DMA_STREAM) ? pick_len(0) : 0;
        wl = (mode == DMA_STREAM) ? out_len : len;
        do begin
            src = pick_addr(); dst = pick_addr();
            s = {src[31:2], 2'b00}; d = {dst[31:2], 2'b00};
        end while (!((s + len + 4 <= d) || (d + wl + 4 <= s)) || s + len > 32'h2_0000 || d + wl > 32'h2_0000);
        r = $urandom_range(9, 0);
        err = (r < 8) ? ERR_NONE : (r == 8) ? ERR_READ : ERR_WRITE;
        if (err == ERR_READ && len < 4) err = ERR_NONE;
        if (err == ERR_WRITE && wl < 4) err = ERR_NONE;
        err_word = $urandom_range(4095, 0);
        ready_pct = pick_pct(20); rvalid_pct = pick_pct(20);
        max_bdly = $urandom_range(4, 0);
        in_valid_pct = pick_pct(10); out_ready_pct = pick_pct(10);
        axil_dly = $urandom_range(3, 0);
        gen_data();
    endfunction

    function bit do_rand();
`ifdef NO_SVVERIF
        manual_rand();
        return 1;
`else
        return this.randomize();
`endif
    endfunction

    function void set_job(dma_mode_e m, bit [31:0] s, bit [31:0] d, bit [31:0] l, bit [31:0] ol = 0,
                          bit p = 0, dma_err_e e = ERR_NONE, int unsigned ew = 0);
        mode = m; src = s; dst = d; len = l; out_len = ol; prio = p; err = e; err_word = ew;
        ready_pct = 100; rvalid_pct = 100; max_bdly = 0; in_valid_pct = 100; out_ready_pct = 100;
        axil_dly = 0;
        gen_data();
    endfunction
endclass
