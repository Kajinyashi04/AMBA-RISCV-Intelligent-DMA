`timescale 1ns/1ps
// =============================================================================
// accel_core : conv 3x3, 16 kenh vao -> 16 kenh ra, int8, tren mang 16x16 PE
//
//   Giao dien du lieu kieu AXI-Stream (valid/ready), 32 bit:
//     s_t*  : stream vao  = 576 word trong so, 16 bias, 16 requant, H*W*4 anh
//     m_t*  : stream ra   = Hout*Wout*4 word, HWC
//   Cau hinh duoc chot luc start: cfg_h, cfg_w (3..64, H*W <= 4096),
//   cfg_pad (1 = padding same), cfg_relu.
//
//   Nap anh chong len luc tinh: sau 576 + 16 + 16 word dau, core vao COMPUTE
//   ngay, va anh van tiep tuc vao bo dem (xload = 1). Bo sinh dia chi chi phat
//   mot tap khi pixel no can da nam trong bo dem (gaddr < n_ld); neu chua co,
//   no phat mot o trong (valid = 0) va dung lai cho, con phan sau cua duong ong
//   van chay tiep de day ket qua ra FIFO.
//
//   Duong ong pha COMPUTE (tat ca dung chung en = !fifo_full trong COMPUTE/DRAIN):
//     sinh dia chi (y, x, t) -> doc bo dem (1 cycle) -> mang 16x16 (31 cycle)
//     -> cong don 9 tap + bias -> requant 2 tang -> FIFO ra 16 x 128 bit
//     -> tach thanh 4 word ra m_tdata
//   Vi moi tang deu dung en, khong co du lieu "dang bay" nao roi vao FIFO khi
//   en = 0, nen chi can en = !fifo_full la FIFO khong bao gio tran.
// =============================================================================
module accel_core (
    input  wire         clk,
    input  wire         rst_n,

    input  wire         start,
    input  wire [6:0]   cfg_h,
    input  wire [6:0]   cfg_w,
    input  wire         cfg_pad,
    input  wire         cfg_relu,

    input  wire [31:0]  s_tdata,
    input  wire         s_tvalid,
    output wire         s_tready,

    output wire [31:0]  m_tdata,
    output wire         m_tvalid,
    input  wire         m_tready,

    output wire         busy,
    output reg          done,
    output wire [3:0]   phase,
    output reg  [31:0]  cyc_compute,
    output reg  [31:0]  cyc_wait_in,
    output reg  [31:0]  cyc_stall_out,
    output reg  [31:0]  cyc_total
);
    localparam PW = 20;

    localparam P_IDLE = 4'd0, P_LOAD_W = 4'd1, P_LOAD_B = 4'd2, P_LOAD_Q = 4'd3,
               P_COMPUTE = 4'd5, P_DRAIN = 4'd6, P_DONE = 4'd7;

    reg [3:0]  ph;
    assign phase = ph;
    assign busy  = (ph != P_IDLE) && (ph != P_DONE);

    // ---------------- Cau hinh chot luc start ----------------
    reg [6:0]  H, W, Ho, Wo;
    reg        pad, relu;
    reg [12:0] n_pix;                 // H*W
    reg [12:0] n_out;                 // Ho*Wo

    // ---------------- Pha nap ----------------
    reg [13:0] k;                     // dem word trong pha hien tai / cua anh
    reg        xload;                 // dang nap anh (chong len COMPUTE)
    reg [12:0] n_ld;                  // so pixel da ghi xong vao bo dem
    wire       in_hs   = s_tvalid && s_tready;
    wire       load_p  = (ph == P_LOAD_W) || (ph == P_LOAD_B) || (ph == P_LOAD_Q);
    wire       loading = load_p || xload;
    assign s_tready = loading;
    wire       x_we    = xload && in_hs && (k[1:0] == 2'd3);

    reg signed [31:0] bias [0:15];
    reg        [15:0] qm   [0:15];
    reg        [4:0]  qs   [0:15];
    reg        [95:0] xpack;          // 3 word dau cua mot pixel

    // ---------------- Back-pressure ----------------
    // en chi bat trong COMPUTE / DRAIN: ngoai hai pha nay duong ong rong, dong bang
    // no giam toggle (cong suat) va giup mo phong SoC nhanh hon nhieu
    wire fifo_full;
    wire en = (ph == P_COMPUTE || ph == P_DRAIN) && !fifo_full;

    // ---------------- Sinh dia chi ----------------
    reg        gen_on;                // dang phat (y, x, t)
    reg [6:0]  gy, gx;
    reg [1:0]  ky, kx;
    reg [3:0]  gt;
    wire signed [8:0] iy = $signed({2'b00, gy}) + $signed({7'b0, ky}) - (pad ? 9'sd1 : 9'sd0);
    wire signed [8:0] ix = $signed({2'b00, gx}) + $signed({7'b0, kx}) - (pad ? 9'sd1 : 9'sd0);
    wire inb = (iy >= 0) && (iy < $signed({2'b00, H})) && (ix >= 0) && (ix < $signed({2'b00, W}));
    wire [11:0] gaddr = iy[5:0] * W + ix[6:0];
    wire gen_last_pt  = (gt == 4'd8) && (gx == Wo - 1) && (gy == Ho - 1);
    // Tap nam ngoai anh (padding) khong can du lieu; tap trong anh can pixel da nap
    wire gen_ok       = !inb || ({1'b0, gaddr} < n_ld);
    wire gen_go       = gen_on && gen_ok;

    // Tang doc bo dem: metadata di kem du lieu doc (tre 1 cycle)
    reg        r_valid, r_zero, r_last;
    reg [3:0]  r_tap;
    wire [127:0] buf_rd;

    accel_buf u_buf (
        .clk(clk),
        .we(x_we),
        .wa(k[13:2]), .wd({s_tdata, xpack}),
        .re(en), .ra(gaddr), .rd(buf_rd));

    // ---------------- Mang 16x16 ----------------
    wire             a_valid, a_last;
    wire [16*PW-1:0] a_psum;
    accel_array #(.PW(PW)) u_arr (
        .clk(clk), .rst_n(rst_n), .en(en),
        .w_we(ph == P_LOAD_W && in_hs), .w_t(k[9:6]), .w_r(k[5:2]), .w_cg(k[1:0]), .w_data(s_tdata),
        .in_valid(r_valid), .in_last(r_last), .in_tap(r_tap),
        .in_vec(r_zero ? 128'd0 : buf_rd),
        .out_valid(a_valid), .out_last(a_last), .out_psum(a_psum));

    // ---------------- Cong don 9 tap + bias ----------------
    reg               acc_first;
    reg signed [31:0] acc   [0:15];
    reg signed [31:0] fin   [0:15];   // tong cuoi cua mot diem ra
    reg               fin_valid;
    integer c;

    // ---------------- Requant 2 tang ----------------
    reg signed [48:0] prod  [0:15];
    reg               p1_valid;
    reg        [127:0] p2_data;
    reg               p2_valid;

    function [7:0] rq(input signed [48:0] p, input [4:0] s);
        reg signed [48:0] q;
        begin
            q = (s == 0) ? p : ((p + (49'sd1 <<< (s - 1))) >>> s);
            if (q > 127)       rq = 8'h7F;
            else if (q < -128) rq = 8'h80;
            else               rq = q[7:0];
        end
    endfunction

    // ---------------- FIFO ra 16 x 128 bit ----------------
    reg [127:0] fifo [0:15];
    reg [3:0]   f_wp, f_rp;
    reg [4:0]   f_cnt;
    reg [1:0]   f_word;               // word dang ra cua entry dau
    assign fifo_full = (f_cnt == 5'd16);
    wire   f_push = en && p2_valid;
    wire   out_hs = m_tvalid && m_tready;
    wire   f_pop  = out_hs && (f_word == 2'd3);
    assign m_tvalid = (f_cnt != 5'd0);
    assign m_tdata  = fifo[f_rp][32*f_word +: 32];
    reg [12:0] n_sent;                // so diem ra da gui het 4 word

    // =========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ph <= P_IDLE; done <= 1'b0; k <= 14'd0;
            H <= 7'd3; W <= 7'd3; Ho <= 7'd1; Wo <= 7'd1; pad <= 1'b0; relu <= 1'b0;
            n_pix <= 13'd9; n_out <= 13'd1; xpack <= 96'd0; xload <= 1'b0; n_ld <= 13'd0;
            gen_on <= 1'b0; gy <= 7'd0; gx <= 7'd0; ky <= 2'd0; kx <= 2'd0; gt <= 4'd0;
            r_valid <= 1'b0; r_zero <= 1'b0; r_last <= 1'b0; r_tap <= 4'd0;
            acc_first <= 1'b1; fin_valid <= 1'b0; p1_valid <= 1'b0; p2_valid <= 1'b0; p2_data <= 128'd0;
            f_wp <= 4'd0; f_rp <= 4'd0; f_cnt <= 5'd0; f_word <= 2'd0; n_sent <= 13'd0;
            cyc_compute <= 32'd0; cyc_wait_in <= 32'd0; cyc_stall_out <= 32'd0; cyc_total <= 32'd0;
            for (c = 0; c < 16; c = c + 1) begin
                bias[c] <= 32'sd0; qm[c] <= 16'd0; qs[c] <= 5'd0;
                acc[c] <= 32'sd0; fin[c] <= 32'sd0; prod[c] <= 49'sd0;
            end
        end else begin
            // ---------------- FSM ----------------
            case (ph)
                P_IDLE, P_DONE: if (start) begin
                    ph <= P_LOAD_W; done <= 1'b0; k <= 14'd0;
                    H <= cfg_h; W <= cfg_w; pad <= cfg_pad; relu <= cfg_relu;
                    Ho <= cfg_pad ? cfg_h : cfg_h - 7'd2;
                    Wo <= cfg_pad ? cfg_w : cfg_w - 7'd2;
                    n_pix <= cfg_h * cfg_w;
                    n_out <= cfg_pad ? cfg_h * cfg_w : (cfg_h - 7'd2) * (cfg_w - 7'd2);
                    n_sent <= 13'd0; xload <= 1'b0; n_ld <= 13'd0;
                    cyc_compute <= 32'd0; cyc_wait_in <= 32'd0; cyc_stall_out <= 32'd0; cyc_total <= 32'd0;
                end
                P_LOAD_W: if (in_hs) begin
                    if (k == 14'd575) begin k <= 14'd0; ph <= P_LOAD_B; end else k <= k + 14'd1;
                end
                P_LOAD_B: if (in_hs) begin
                    bias[k[3:0]] <= s_tdata;
                    if (k == 14'd15) begin k <= 14'd0; ph <= P_LOAD_Q; end else k <= k + 14'd1;
                end
                P_LOAD_Q: if (in_hs) begin
                    qm[k[3:0]] <= s_tdata[15:0];
                    qs[k[3:0]] <= s_tdata[20:16];
                    if (k == 14'd15) begin
                        k <= 14'd0; ph <= P_COMPUTE; xload <= 1'b1;
                        gen_on <= 1'b1; gy <= 7'd0; gx <= 7'd0; ky <= 2'd0; kx <= 2'd0; gt <= 4'd0;
                    end else k <= k + 14'd1;
                end
                P_COMPUTE: if (en && gen_go && gen_last_pt) begin
                    gen_on <= 1'b0; ph <= P_DRAIN;
                end
                P_DRAIN: if (f_pop && n_sent == n_out - 13'd1) begin
                    ph <= P_DONE; done <= 1'b1;
                end
                default: ph <= P_IDLE;
            endcase

            // ---------------- Nap anh (chay song song voi COMPUTE) ----------------
            if (xload && in_hs) begin
                xpack <= {s_tdata, xpack[95:32]};
                if (k == {n_pix - 13'd1, 2'b11}) begin k <= 14'd0; xload <= 1'b0; end
                else k <= k + 14'd1;
            end
            if (x_we) n_ld <= n_ld + 13'd1;

            // ---------------- Bo dem hieu nang ----------------
            // wait_in: core muon du lieu vao nhung chua co (luc nap trong so, hoac
            //          bo sinh dia chi phai cho pixel chua nap)
            // compute: so cycle bo sinh dia chi phat duoc mot tap
            if (busy) cyc_total <= cyc_total + 32'd1;
            if ((load_p && !s_tvalid) || (en && gen_on && !gen_ok)) cyc_wait_in <= cyc_wait_in + 32'd1;
            if (en && gen_go) cyc_compute <= cyc_compute + 32'd1;
            if ((ph == P_COMPUTE || ph == P_DRAIN) && fifo_full) cyc_stall_out <= cyc_stall_out + 32'd1;

            // ---------------- Sinh dia chi (y, x, ky, kx) ----------------
            if (en) begin
                r_valid <= gen_go;
                r_zero  <= !inb;
                r_tap   <= gt;
                r_last  <= gen_go && (gt == 4'd8);
                if (gen_go && !gen_last_pt) begin
                    if (gt == 4'd8) begin
                        gt <= 4'd0; ky <= 2'd0; kx <= 2'd0;
                        if (gx == Wo - 1) begin gx <= 7'd0; gy <= gy + 7'd1; end
                        else gx <= gx + 7'd1;
                    end else begin
                        gt <= gt + 4'd1;
                        if (kx == 2'd2) begin kx <= 2'd0; ky <= ky + 2'd1; end
                        else kx <= kx + 2'd1;
                    end
                end
            end

            // ---------------- Cong don ----------------
            if (en) begin
                fin_valid <= a_valid && a_last;
                if (a_valid) begin
                    acc_first <= a_last;
                    for (c = 0; c < 16; c = c + 1) begin
                        acc[c] <= (acc_first ? bias[c] : acc[c]) + {{(32-PW){a_psum[PW*c+PW-1]}}, a_psum[PW*c +: PW]};
                        fin[c] <= (acc_first ? bias[c] : acc[c]) + {{(32-PW){a_psum[PW*c+PW-1]}}, a_psum[PW*c +: PW]};
                    end
                end
            end

            // ---------------- Requant ----------------
            if (en) begin
                p1_valid <= fin_valid;
                for (c = 0; c < 16; c = c + 1)
                    prod[c] <= ((relu && fin[c] < 0) ? 32'sd0 : fin[c]) * $signed({1'b0, qm[c]});
                p2_valid <= p1_valid;
                for (c = 0; c < 16; c = c + 1)
                    p2_data[8*c +: 8] <= rq(prod[c], qs[c]);
            end

            // ---------------- FIFO ra ----------------
            if (f_push) begin fifo[f_wp] <= p2_data; f_wp <= f_wp + 4'd1; end
            if (out_hs) f_word <= f_word + 2'd1;
            if (f_pop) begin f_rp <= f_rp + 4'd1; n_sent <= n_sent + 13'd1; end
            f_cnt <= f_cnt + (f_push ? 5'd1 : 5'd0) - (f_pop ? 5'd1 : 5'd0);
        end
    end
endmodule
