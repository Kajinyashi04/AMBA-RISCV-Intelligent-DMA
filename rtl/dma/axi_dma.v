`timescale 1ns/1ps
// =============================================================================
// axi_dma : DMA, slave AXI4-Lite (thanh ghi) + master AXI4 co burst INCR
//
//   Cong slave  (S1, base 0x4000_0000): thanh ghi cau hinh
//     0x00 SRC      RW  dia chi doc dau tien
//     0x04 DST      RW  dia chi ghi dau tien
//     0x08 LEN      RW  so byte doc tu SRC
//     0x0C CTRL     W   bit0 START, bit[2:1] MODE (0 memcpy, 1 threshold, 2 stream),
//                       bit3 PRIO (1 = DMA duoc uu tien hon CPU tren interconnect
//                       trong luc chay; 0 = chia bus luan phien)
//                   R   ma trang thai kieu cu: 0 ranh, 1 ban, 2 xong, 3 loi
//     0x10 STATUS   R   bit0 BUSY, bit1 DONE, bit2 ERR
//     0x14 OUT_LEN  RW  so byte ghi ra DST (chi dung o MODE = 2)
//     0x18 CYCLES   R   so cycle cua lan chay gan nhat
//
//   Cong master (M1, AXI4): burst INCR toi da 16 beat x 4 byte, khong vuot moc
//     4 KB, moi luc mot transaction. Dia chi SRC/DST nen nam trong RAM: burst
//     toi slave AXI4-Lite bi interconnect tra SLVERR -> DMA bao ERR.
//   Cong stream m_axis (ra accelerator) / s_axis (tu accelerator ve): dung o MODE = 2
//
//   Ben trong: 2 FIFO 32 word.
//     rf: R -> m_axis (chi o stream)
//     wf: s_axis -> W (stream) hoac R -> (thresh) -> W (memcpy / threshold)
//   Burst doc chi phat khi FIFO dich con du cho cho ca burst, burst ghi chi
//   phat khi wf da co du so word cua burst, nen R luon nhan duoc va W khong bao
//   gio phai ngat quang giua chung (khong giu bus de cho du lieu).
//   Ghi duoc uu tien khi ca hai cung phat duoc.
// =============================================================================
module axi_dma (
    input  wire        clk,
    input  wire        rst_n,

    // ---- Slave: thanh ghi ----
    input  wire [31:0] s_awaddr,
    input  wire        s_awvalid,
    output wire        s_awready,
    input  wire [31:0] s_wdata,
    input  wire [3:0]  s_wstrb,
    input  wire        s_wvalid,
    output wire        s_wready,
    output wire [1:0]  s_bresp,
    output reg         s_bvalid,
    input  wire        s_bready,
    input  wire [31:0] s_araddr,
    input  wire        s_arvalid,
    output wire        s_arready,
    output reg  [31:0] s_rdata,
    output wire [1:0]  s_rresp,
    output reg         s_rvalid,
    input  wire        s_rready,

    // ---- Master: truy cap bo nho ----
    output wire [31:0] m_awaddr,
    output wire [7:0]  m_awlen,
    output wire        m_awvalid,
    input  wire        m_awready,
    output wire [31:0] m_wdata,
    output wire [3:0]  m_wstrb,
    output wire        m_wlast,
    output wire        m_wvalid,
    input  wire        m_wready,
    input  wire [1:0]  m_bresp,
    input  wire        m_bvalid,
    output wire        m_bready,
    output wire [31:0] m_araddr,
    output wire [7:0]  m_arlen,
    output wire        m_arvalid,
    input  wire        m_arready,
    input  wire [31:0] m_rdata,
    input  wire [1:0]  m_rresp,
    input  wire        m_rlast,
    input  wire        m_rvalid,
    output wire        m_rready,

    // ---- Stream ra accelerator ----
    output wire [31:0] m_axis_tdata,
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,
    // ---- Stream tu accelerator ve ----
    input  wire [31:0] s_axis_tdata,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,

    output wire        hiprio_o,         // = BUSY && PRIO, noi vao m1_hiprio cua interconnect
    output wire        done_o            // = STATUS.DONE, cho LED / debug
);

    localparam MODE_MEMCPY = 2'd0,
               MODE_THRESH = 2'd1,
               MODE_STREAM = 2'd2;

    // ------------------------------------------------------------------
    // Thanh ghi
    // ------------------------------------------------------------------
    reg [31:0] reg_src, reg_dst, reg_len, reg_out_len, reg_cycles;
    reg [1:0]  mode;
    reg        prio;
    reg        busy, done, err;
    assign hiprio_o = busy && prio;

    // ------------------------------------------------------------------
    // Slave: ghi thanh ghi (AW + W cung luc hoac lech nhau)
    // ------------------------------------------------------------------
    reg        aw_got, w_got;
    reg [7:0]  aw_off;
    reg [31:0] w_data;
    wire aw_hs = s_awvalid && s_awready;
    wire w_hs  = s_wvalid  && s_wready;
    assign s_awready = !aw_got && !s_bvalid;
    assign s_wready  = !w_got  && !s_bvalid;
    assign s_bresp   = 2'b00;

    wire [7:0]  cur_off  = aw_got ? aw_off : s_awaddr[7:0];
    wire [31:0] cur_data = w_got  ? w_data : s_wdata;
    wire        reg_wr   = (aw_got || aw_hs) && (w_got || w_hs) && !s_bvalid;
    wire        start    = reg_wr && (cur_off == 8'h0C) && cur_data[0] && !busy;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_got <= 1'b0; w_got <= 1'b0; s_bvalid <= 1'b0;
            aw_off <= 8'h0; w_data <= 32'h0;
            reg_src <= 32'h0; reg_dst <= 32'h0; reg_len <= 32'h0; reg_out_len <= 32'h0;
        end else if (reg_wr) begin
            aw_got <= 1'b0; w_got <= 1'b0; s_bvalid <= 1'b1;
            if (!busy) begin            // khong doi cau hinh khi dang chay
                case (cur_off)
                    8'h00: reg_src     <= cur_data;
                    8'h04: reg_dst     <= cur_data;
                    8'h08: reg_len     <= cur_data;
                    8'h14: reg_out_len <= cur_data;
                    default: ;
                endcase
            end
        end else begin
            if (aw_hs) begin aw_got <= 1'b1; aw_off <= s_awaddr[7:0]; end
            if (w_hs)  begin w_got  <= 1'b1; w_data <= s_wdata; end
            if (s_bvalid && s_bready) s_bvalid <= 1'b0;
        end
    end

    // ------------------------------------------------------------------
    // Slave: doc thanh ghi (tre 1 cycle)
    // ------------------------------------------------------------------
    assign s_arready = !s_rvalid;
    assign s_rresp   = 2'b00;
    wire [1:0] legacy_code = err ? 2'd3 : busy ? 2'd1 : done ? 2'd2 : 2'd0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s_rvalid <= 1'b0; s_rdata <= 32'h0;
        end else if (s_arvalid && s_arready) begin
            s_rvalid <= 1'b1;
            case (s_araddr[7:0])
                8'h00: s_rdata <= reg_src;
                8'h04: s_rdata <= reg_dst;
                8'h08: s_rdata <= reg_len;
                8'h0C: s_rdata <= {30'h0, legacy_code};
                8'h10: s_rdata <= {29'h0, err, done, busy};
                8'h14: s_rdata <= reg_out_len;
                8'h18: s_rdata <= reg_cycles;
                default: s_rdata <= 32'h0;
            endcase
        end else if (s_rvalid && s_rready) begin
            s_rvalid <= 1'b0;
        end
    end

    // ------------------------------------------------------------------
    // Engine
    // ------------------------------------------------------------------
    function [31:0] thresh(input [31:0] d);
        thresh = { (d[31:24] > 8'd128) ? 8'hFF : 8'h00,
                   (d[23:16] > 8'd128) ? 8'hFF : 8'h00,
                   (d[15:8]  > 8'd128) ? 8'hFF : 8'h00,
                   (d[7:0]   > 8'd128) ? 8'hFF : 8'h00 };
    endfunction

    // Do dai burst (so beat): min(16, so word con lai, so word toi moc 4 KB)
    function [4:0] blen(input [29:0] left, input [9:0] widx);
        reg [30:0] m;
        reg [10:0] to4k;
        begin
            to4k = 11'd1024 - {1'b0, widx};
            m = 31'd16;
            if ({1'b0, left} < m)  m = {1'b0, left};
            if ({20'd0, to4k} < m) m = {20'd0, to4k};
            blen = m[4:0];
        end
    endfunction

    wire is_stream = (mode == MODE_STREAM);

    reg [31:0] rd_addr, wr_addr;        // dia chi burst ke tiep
    reg [29:0] rd_left, wr_left;        // so word chua phat dia chi

    // ---- FIFO rf (R -> m_axis) va wf (-> W), 32 word ----
    reg [31:0] rf [0:31];
    reg [31:0] wf [0:31];
    reg [4:0]  rf_wp, rf_rp, wf_wp, wf_rp;
    reg [5:0]  rf_cnt, wf_cnt;

    assign m_axis_tdata  = rf[rf_rp];
    assign m_axis_tvalid = busy && is_stream && (rf_cnt != 6'd0);
    wire   axis_out_hs   = m_axis_tvalid && m_axis_tready;
    assign s_axis_tready = busy && is_stream && (wf_cnt != 6'd32);
    wire   axis_in_hs    = s_axis_tvalid && s_axis_tready;

    // ---- Chon burst ke tiep ----
    wire [4:0] lrd     = blen(rd_left, rd_addr[11:2]);
    wire [4:0] lwr     = blen(wr_left, wr_addr[11:2]);
    wire [5:0] rd_free = is_stream ? (6'd32 - rf_cnt) : (6'd32 - wf_cnt);
    wire can_wr  = (wr_left != 30'd0) && (wf_cnt  >= {1'b0, lwr});
    wire can_rd  = (rd_left != 30'd0) && (rd_free >= {1'b0, lrd});
    // Xong khi moi word da ghi va FIFO doc da day het sang accelerator
    wire all_done = (wr_left == 30'd0) && (rd_left == 30'd0) && (rf_cnt == 6'd0);

    // ------------------------------------------------------------------
    // Cong master AXI4: moi luc mot burst.
    //   O M_IDLE, burst ke tiep duoc dua ra bus ngay trong cycle do (AW + beat W
    //   dau, hoac AR); cung voi interconnect noi thang o IDLE, giua hai burst
    //   chi mat 1 cycle. Dia chi va do dai lay thang tu wr_addr/lwr (rd_addr/lrd),
    //   hai gia tri nay chi doi khi handshake dia chi nen dung yen trong luc cho.
    // ------------------------------------------------------------------
    localparam M_IDLE = 3'd0, M_AR = 3'd1, M_R = 3'd2, M_W = 3'd3, M_B = 3'd4;
    reg [2:0] mst;
    reg       aw_pend;                  // AW chua duoc nhan
    reg [4:0] w_beats;                  // so beat W con phai gui
    reg [4:0] r_beats;                  // so beat R con phai nhan
    reg       r_err;                    // da co beat R loi trong burst nay

    wire idle_go = busy && (mst == M_IDLE) && !all_done;
    wire go_wr   = idle_go && can_wr;
    wire go_rd   = idle_go && !can_wr && can_rd;

    assign m_awaddr  = wr_addr;
    assign m_awlen   = {3'd0, lwr - 5'd1};
    assign m_awvalid = go_wr || ((mst == M_W) && aw_pend);
    assign m_wdata   = wf[wf_rp];
    assign m_wstrb   = 4'hF;
    assign m_wvalid  = go_wr || ((mst == M_W) && (w_beats != 5'd0));
    assign m_wlast   = (mst == M_IDLE) ? (lwr == 5'd1) : (w_beats == 5'd1);
    assign m_bready  = (mst == M_B);
    assign m_araddr  = rd_addr;
    assign m_arlen   = {3'd0, lrd - 5'd1};
    assign m_arvalid = go_rd || (mst == M_AR);
    assign m_rready  = (mst == M_R);

    wire maw_hs  = m_awvalid && m_awready;
    wire mw_hs   = m_wvalid  && m_wready;
    wire ar_hs  = m_arvalid && m_arready;
    wire r_hs   = m_rvalid  && m_rready;
    wire r_bad  = r_hs && (m_rresp != 2'b00);
    wire r_push = r_hs && !r_bad && !r_err;

    wire        rf_push = r_push && is_stream;
    wire        wf_push = is_stream ? axis_in_hs : r_push;
    wire [31:0] wf_din  = is_stream ? s_axis_tdata
                        : (mode == MODE_THRESH) ? thresh(m_rdata) : m_rdata;
    wire [4:0]  w_beats_n = w_beats - (mw_hs ? 5'd1 : 5'd0);

    assign done_o = done;

    // Mang FIFO: khong reset
    always @(posedge clk) begin
        if (rf_push) rf[rf_wp] <= m_rdata;
        if (wf_push) wf[wf_wp] <= wf_din;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mode <= MODE_MEMCPY; prio <= 1'b0; busy <= 1'b0; done <= 1'b0; err <= 1'b0;
            reg_cycles <= 32'h0;
            rd_addr <= 32'h0; wr_addr <= 32'h0; rd_left <= 30'h0; wr_left <= 30'h0;
            rf_wp <= 5'd0; rf_rp <= 5'd0; wf_wp <= 5'd0; wf_rp <= 5'd0;
            rf_cnt <= 6'd0; wf_cnt <= 6'd0;
            mst <= M_IDLE; aw_pend <= 1'b0; w_beats <= 5'd0; r_beats <= 5'd0; r_err <= 1'b0;
        end else if (start) begin
            mode       <= cur_data[2:1];
            prio       <= cur_data[3];
            busy       <= 1'b1;
            done       <= 1'b0;
            err        <= 1'b0;
            reg_cycles <= 32'h0;
            rd_addr    <= {reg_src[31:2], 2'b00};
            wr_addr    <= {reg_dst[31:2], 2'b00};
            rd_left    <= reg_len[31:2];
            wr_left    <= (cur_data[2:1] == MODE_STREAM) ? reg_out_len[31:2] : reg_len[31:2];
            rf_wp <= 5'd0; rf_rp <= 5'd0; wf_wp <= 5'd0; wf_rp <= 5'd0;
            rf_cnt <= 6'd0; wf_cnt <= 6'd0;
            mst        <= M_IDLE;
        end else if (busy) begin
            reg_cycles <= reg_cycles + 32'd1;

            // --- FIFO ---
            if (rf_push)     rf_wp <= rf_wp + 5'd1;
            if (axis_out_hs) rf_rp <= rf_rp + 5'd1;
            rf_cnt <= rf_cnt + (rf_push ? 6'd1 : 6'd0) - (axis_out_hs ? 6'd1 : 6'd0);
            if (wf_push)     wf_wp <= wf_wp + 5'd1;
            if (mw_hs)        wf_rp <= wf_rp + 5'd1;
            wf_cnt <= wf_cnt + (wf_push ? 6'd1 : 6'd0) - (mw_hs ? 6'd1 : 6'd0);

            // --- burst duoc nhan dia chi: tien con tro ---
            if (maw_hs) begin
                wr_addr <= wr_addr + {25'd0, lwr, 2'b00};
                wr_left <= wr_left - {25'd0, lwr};
            end
            if (ar_hs) begin
                rd_addr <= rd_addr + {25'd0, lrd, 2'b00};
                rd_left <= rd_left - {25'd0, lrd};
            end

            // --- cong master ---
            case (mst)
                M_IDLE: begin
                    if (all_done) begin
                        busy <= 1'b0; done <= 1'b1;
                    end else if (go_wr) begin
                        aw_pend <= !m_awready;
                        w_beats <= lwr - (mw_hs ? 5'd1 : 5'd0);
                        mst     <= (m_awready && mw_hs && lwr == 5'd1) ? M_B : M_W;
                    end else if (go_rd) begin
                        r_beats <= lrd;
                        r_err   <= 1'b0;
                        mst     <= m_arready ? M_R : M_AR;
                    end
                end
                M_W: begin
                    if (maw_hs) aw_pend <= 1'b0;
                    w_beats <= w_beats_n;
                    if ((!aw_pend || maw_hs) && w_beats_n == 5'd0) mst <= M_B;
                end
                M_B: if (m_bvalid) begin
                    if (m_bresp != 2'b00) begin busy <= 1'b0; done <= 1'b1; err <= 1'b1; end
                    mst <= M_IDLE;
                end
                M_AR: if (m_arready) mst <= M_R;
                M_R: if (r_hs) begin
                    r_beats <= r_beats - 5'd1;
                    if (r_bad) r_err <= 1'b1;
                    if (r_beats == 5'd1) begin      // beat cuoi: nhan het roi moi bao loi
                        if (r_err || r_bad) begin busy <= 1'b0; done <= 1'b1; err <= 1'b1; end
                        mst <= M_IDLE;
                    end
                end
                default: mst <= M_IDLE;
            endcase
        end
    end

endmodule
