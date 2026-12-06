`timescale 1ns/1ps
// =============================================================================
// axi_dma : DMA AXI4-Lite (thay dma_controller.v)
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
//   Cong master (M1): doc/ghi RAM, moi luc mot transaction
//   Cong stream m_axis (ra accelerator) / s_axis (tu accelerator ve): dung o MODE = 2
//
//   Ben trong: reader va writer tach roi, moi ben mot bo dem 1 word,
//   dung chung cong master. Writer duoc uu tien khi ca hai cung san sang.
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
    output wire        m_awvalid,
    input  wire        m_awready,
    output wire [31:0] m_wdata,
    output wire [3:0]  m_wstrb,
    output wire        m_wvalid,
    input  wire        m_wready,
    input  wire [1:0]  m_bresp,
    input  wire        m_bvalid,
    output wire        m_bready,
    output wire [31:0] m_araddr,
    output wire        m_arvalid,
    input  wire        m_arready,
    input  wire [31:0] m_rdata,
    input  wire [1:0]  m_rresp,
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
    // Engine: reader -> (stream: FIFO 2 word rq0/rq1 -> m_axis) / (noi bo: wr_buf) -> writer
    // ------------------------------------------------------------------
    reg [31:0] rd_addr, wr_addr;
    reg [29:0] rd_left, wr_left;        // so word con lai
    reg        wr_buf_v;
    reg [31:0] wr_buf;
    reg [31:0] rq0, rq1;                // FIFO doc 2 word (stream), rq0 = dau
    reg [1:0]  rq_cnt;

    function [31:0] thresh(input [31:0] d);
        thresh = { (d[31:24] > 8'd128) ? 8'hFF : 8'h00,
                   (d[23:16] > 8'd128) ? 8'hFF : 8'h00,
                   (d[15:8]  > 8'd128) ? 8'hFF : 8'h00,
                   (d[7:0]   > 8'd128) ? 8'hFF : 8'h00 };
    endfunction

    wire is_stream = (mode == MODE_STREAM);
    wire b_ok_s;                         // = b_ok (khai bao truoc vi dung o s_axis_tready)

    // Stream ra: FIFO doc -> m_axis (chi o MODE stream). 2 word de doc word sau
    // trong luc accelerator nhan word truoc, khong phai cho.
    assign m_axis_tdata  = rq0;
    assign m_axis_tvalid = busy && is_stream && (rq_cnt != 2'd0);
    wire   axis_out_hs   = m_axis_tvalid && m_axis_tready;
    // Stream vao: s_axis -> wr_buf
    assign s_axis_tready = busy && is_stream && (!wr_buf_v || b_ok_s);   // nhan luon khi B vua xong
    wire   axis_in_hs    = s_axis_tvalid && s_axis_tready;
    // memcpy / threshold: du lieu doc ghi thang vao wr_buf (qua thresh neu can),
    // khong qua rd_buf, nen sau R co the chuyen ngay sang ghi

    // ------------------------------------------------------------------
    // Cong master: moi luc mot transaction, writer uu tien.
    //   Khi mot transaction ket thuc (B hoac R ve), transaction tiep theo duoc
    //   chon ngay o canh clock do (khong qua M_IDLE), dua tren trang thai bo dem
    //   SAU canh clock. Cung voi interconnect noi thang o IDLE, moi transaction
    //   chi con 2 cycle (handshake dia chi + phan hoi).
    // ------------------------------------------------------------------
    localparam M_IDLE = 3'd0, M_AR = 3'd1, M_R = 3'd2, M_WR = 3'd3, M_B = 3'd4;
    reg [2:0] mst;
    reg       aw_pend, w_pend;

    assign m_awaddr  = wr_addr;
    assign m_wdata   = wr_buf;
    assign m_wstrb   = 4'hF;
    assign m_araddr  = rd_addr;
    assign m_awvalid = (mst == M_WR) && aw_pend;
    assign m_wvalid  = (mst == M_WR) && w_pend;
    assign m_bready  = (mst == M_B);
    assign m_arvalid = (mst == M_AR);
    assign m_rready  = (mst == M_R);

    // Ket thuc transaction o canh clock nay
    wire b_end = (mst == M_B) && m_bvalid;
    wire r_end = (mst == M_R) && m_rvalid;
    wire b_ok  = b_end && (m_bresp == 2'b00);
    assign b_ok_s = b_ok;
    wire r_ok  = r_end && (m_rresp == 2'b00);
    wire x_err = (b_end && m_bresp != 2'b00) || (r_end && m_rresp != 2'b00);

    // Trang thai bo dem / bo dem word sau canh clock nay
    wire [29:0] wr_left_n = wr_left - (b_ok ? 30'd1 : 30'd0);
    wire [29:0] rd_left_n = rd_left - (r_ok ? 30'd1 : 30'd0);
    wire wr_v_n = is_stream ? ((wr_buf_v && !b_ok) || axis_in_hs)
                            : ((wr_buf_v && !b_ok) || r_ok);
    wire [1:0] rq_cnt_n = rq_cnt + ((r_ok && is_stream) ? 2'd1 : 2'd0) - (axis_out_hs ? 2'd1 : 2'd0);
    wire rd_room_n = is_stream ? (rq_cnt_n != 2'd2) : !wr_v_n;   // cho chua word doc tiep

    wire go_wr = wr_v_n && (wr_left_n != 30'd0);
    wire go_rd = !go_wr && rd_room_n && (rd_left_n != 30'd0);
    wire [2:0] mst_next = go_wr ? M_WR : go_rd ? M_AR : M_IDLE;

    wire aw_left = aw_pend && !m_awready;
    wire w_left  = w_pend  && !m_wready;

    // Xong khi da ghi du va da gui het du lieu doc (khong con gi treo trong FIFO doc)
    wire all_done = (wr_left == 30'd0) && (rd_left == 30'd0) && (rq_cnt == 2'd0);

    assign done_o = done;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mode <= MODE_MEMCPY; prio <= 1'b0; busy <= 1'b0; done <= 1'b0; err <= 1'b0;
            reg_cycles <= 32'h0;
            rd_addr <= 32'h0; wr_addr <= 32'h0; rd_left <= 30'h0; wr_left <= 30'h0;
            wr_buf_v <= 1'b0; wr_buf <= 32'h0; rq0 <= 32'h0; rq1 <= 32'h0; rq_cnt <= 2'd0;
            mst <= M_IDLE; aw_pend <= 1'b0; w_pend <= 1'b0;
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
            rq_cnt     <= 2'd0;
            wr_buf_v   <= 1'b0;
            mst        <= M_IDLE;
        end else if (busy) begin
            reg_cycles <= reg_cycles + 32'd1;

            // --- FIFO doc (stream) ---
            rq_cnt <= rq_cnt_n;
            if (axis_out_hs) rq0 <= rq1;                                   // day len
            if (r_ok && is_stream) begin
                if (rq_cnt == 2'd0 || (rq_cnt == 2'd1 && axis_out_hs)) rq0 <= m_rdata;
                else                                                    rq1 <= m_rdata;
            end
            // --- stream ---
            if (axis_in_hs) begin wr_buf <= s_axis_tdata; wr_buf_v <= 1'b1; end

            // --- ket thuc transaction ---
            if (b_ok) begin
                wr_buf_v <= axis_in_hs;          // stream: word moi tu s_axis vao dung luc B xong
                wr_left  <= wr_left_n;
                wr_addr  <= wr_addr + 32'd4;
            end
            if (r_ok) begin
                if (is_stream) begin
                end else begin
                    wr_buf <= (mode == MODE_THRESH) ? thresh(m_rdata) : m_rdata;
                    wr_buf_v <= 1'b1;
                end
                rd_left <= rd_left_n;
                rd_addr <= rd_addr + 32'd4;
            end

            // --- cong master ---
            case (mst)
                M_IDLE: begin
                    if (all_done) begin
                        busy <= 1'b0; done <= 1'b1;
                    end else begin
                        mst <= mst_next;
                        if (go_wr) begin aw_pend <= 1'b1; w_pend <= 1'b1; end
                    end
                end
                M_WR: begin
                    aw_pend <= aw_left;
                    w_pend  <= w_left;
                    if (!aw_left && !w_left) mst <= M_B;
                end
                M_AR: if (m_arready) mst <= M_R;
                M_B, M_R: if (b_end || r_end) begin
                    if (x_err) begin
                        busy <= 1'b0; done <= 1'b1; err <= 1'b1; mst <= M_IDLE;
                    end else begin
                        mst <= mst_next;
                        if (go_wr) begin aw_pend <= 1'b1; w_pend <= 1'b1; end
                    end
                end
                default: mst <= M_IDLE;
            endcase
        end
    end

endmodule
