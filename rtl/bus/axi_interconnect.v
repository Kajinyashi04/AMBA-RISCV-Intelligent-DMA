`timescale 1ns/1ps
// =============================================================================
// axi_interconnect : 2 master x 4 slave, AXI4 (burst INCR), shared bus
//   - Moi thoi diem chi mot transaction (mot master noi voi mot slave)
//   - Round-robin giua M0 va M1, giu grant toi khi xong B (ghi) hoac beat R
//     co RLAST (doc). M1 thang moi tranh chap khi m1_hiprio = 1.
//   - Giai ma dia chi:
//       S0 RAM     0x0000_0000 - 0x0001_FFFF   AXI4, nhan burst
//       S1 DMA     0x4000_0000 - 0x4000_0FFF   AXI4-Lite
//       S2 Timer   0x5000_0000 - 0x5000_0FFF   AXI4-Lite
//       S3 Accel   0x6000_0000 - 0x6000_0FFF   AXI4-Lite
//       con lai -> default slave noi bo, tra DECERR (2'b11) cho moi beat
//   - Burst (AxLEN != 0) toi slave AXI4-Lite (S1..S3) khong duoc chuyen tiep:
//     default slave nhan het cac beat va tra SLVERR (2'b10), bus khong treo.
//     Interconnect tu tao RLAST = 1 cho slave AXI4-Lite.
//   - Moi beat 4 byte; master chiu trach nhiem khong de burst vuot moc 4 KB.
// =============================================================================
module axi_interconnect (
    input  wire        clk,
    input  wire        rst_n,
    // M1 duoc uu tien khi ca hai cung xin bus (tin hieu QoS phu, DMA bat khi
    // chay voi CTRL.PRIO = 1). Bang 0 thi chia luan phien.
    input  wire        m1_hiprio,
    // ---- M0 (noi toi master) ----
    input  wire [31:0] m0_awaddr,  input  wire [7:0] m0_awlen, input  wire m0_awvalid, output wire m0_awready,
    input  wire [31:0] m0_wdata,   input  wire [3:0] m0_wstrb, input  wire m0_wlast, input wire m0_wvalid, output wire m0_wready,
    output wire [1:0]  m0_bresp,   output wire m0_bvalid,  input  wire m0_bready,
    input  wire [31:0] m0_araddr,  input  wire [7:0] m0_arlen, input  wire m0_arvalid, output wire m0_arready,
    output wire [31:0] m0_rdata,   output wire [1:0] m0_rresp, output wire m0_rlast, output wire m0_rvalid, input wire m0_rready,
    // ---- M1 (noi toi master) ----
    input  wire [31:0] m1_awaddr,  input  wire [7:0] m1_awlen, input  wire m1_awvalid, output wire m1_awready,
    input  wire [31:0] m1_wdata,   input  wire [3:0] m1_wstrb, input  wire m1_wlast, input wire m1_wvalid, output wire m1_wready,
    output wire [1:0]  m1_bresp,   output wire m1_bvalid,  input  wire m1_bready,
    input  wire [31:0] m1_araddr,  input  wire [7:0] m1_arlen, input  wire m1_arvalid, output wire m1_arready,
    output wire [31:0] m1_rdata,   output wire [1:0] m1_rresp, output wire m1_rlast, output wire m1_rvalid, input wire m1_rready,
    // ---- S0 (AXI4, noi toi RAM) ----
    output wire [31:0] s0_awaddr,  output wire [7:0] s0_awlen, output wire s0_awvalid, input  wire s0_awready,
    output wire [31:0] s0_wdata,   output wire [3:0] s0_wstrb, output wire s0_wlast, output wire s0_wvalid, input wire s0_wready,
    input  wire [1:0]  s0_bresp,   input  wire s0_bvalid,  output wire s0_bready,
    output wire [31:0] s0_araddr,  output wire [7:0] s0_arlen, output wire s0_arvalid, input  wire s0_arready,
    input  wire [31:0] s0_rdata,   input  wire [1:0] s0_rresp, input wire s0_rlast, input wire s0_rvalid, output wire s0_rready,
    // ---- S1 (AXI4-Lite) ----
    output wire [31:0] s1_awaddr,  output wire s1_awvalid, input  wire s1_awready,
    output wire [31:0] s1_wdata,   output wire [3:0] s1_wstrb, output wire s1_wvalid, input wire s1_wready,
    input  wire [1:0]  s1_bresp,   input  wire s1_bvalid,  output wire s1_bready,
    output wire [31:0] s1_araddr,  output wire s1_arvalid, input  wire s1_arready,
    input  wire [31:0] s1_rdata,   input  wire [1:0] s1_rresp, input wire s1_rvalid, output wire s1_rready,
    // ---- S2 (AXI4-Lite) ----
    output wire [31:0] s2_awaddr,  output wire s2_awvalid, input  wire s2_awready,
    output wire [31:0] s2_wdata,   output wire [3:0] s2_wstrb, output wire s2_wvalid, input wire s2_wready,
    input  wire [1:0]  s2_bresp,   input  wire s2_bvalid,  output wire s2_bready,
    output wire [31:0] s2_araddr,  output wire s2_arvalid, input  wire s2_arready,
    input  wire [31:0] s2_rdata,   input  wire [1:0] s2_rresp, input wire s2_rvalid, output wire s2_rready,
    // ---- S3 (AXI4-Lite) ----
    output wire [31:0] s3_awaddr,  output wire s3_awvalid, input  wire s3_awready,
    output wire [31:0] s3_wdata,   output wire [3:0] s3_wstrb, output wire s3_wvalid, input wire s3_wready,
    input  wire [1:0]  s3_bresp,   input  wire s3_bvalid,  output wire s3_bready,
    output wire [31:0] s3_araddr,  output wire s3_arvalid, input  wire s3_arready,
    input  wire [31:0] s3_rdata,   input  wire [1:0] s3_rresp, input wire s3_rvalid, output wire s3_rready
);

    localparam ST_IDLE = 2'd0, ST_WR = 2'd1, ST_RD = 2'd2;
    localparam SEL_DEC = 3'd4,      // dia chi khong ton tai  -> DECERR
               SEL_SLV = 3'd5;      // burst toi slave Lite   -> SLVERR

    reg [1:0] state;
    reg       grant;        // 0 = M0, 1 = M1
    reg       last_grant;   // master duoc cap o transaction truoc
    reg [2:0] sel;          // 0..3 = S0..S3, 4/5 = default slave

    // ------------------------------------------------------------------
    // Giai ma dia chi (+ chan burst toi slave AXI4-Lite)
    // ------------------------------------------------------------------
    function [2:0] decode(input [31:0] a, input [7:0] len);
        begin
            if      (a[31:17] == 15'h0000)  decode = 3'd0;
            else if (a[31:12] == 20'h40000) decode = (len == 8'd0) ? 3'd1 : SEL_SLV;
            else if (a[31:12] == 20'h50000) decode = (len == 8'd0) ? 3'd2 : SEL_SLV;
            else if (a[31:12] == 20'h60000) decode = (len == 8'd0) ? 3'd3 : SEL_SLV;
            else                            decode = SEL_DEC;
        end
    endfunction

    // ------------------------------------------------------------------
    // Trong IDLE: chon master, chon ghi/doc (uu tien ghi), giai ma
    // ------------------------------------------------------------------
    wire req0 = m0_awvalid | m0_arvalid;
    wire req1 = m1_awvalid | m1_arvalid;
    wire pick = (req0 && req1) ? (m1_hiprio | ~last_grant) : req1;
    wire pick_wr = pick ? m1_awvalid : m0_awvalid;
    wire [31:0] pick_addr = pick_wr ? (pick ? m1_awaddr : m0_awaddr)
                                    : (pick ? m1_araddr : m0_araddr);
    wire [7:0]  pick_len  = pick_wr ? (pick ? m1_awlen : m0_awlen)
                                    : (pick ? m1_arlen : m0_arlen);

    // ------------------------------------------------------------------
    // Tin hieu cua master dang giu grant
    //   O IDLE, master vua duoc chon duoc noi thang toi slave ngay trong cycle
    //   do (khong mat 1 cycle cap quyen). grant/sel chot o canh clock; IDLE
    //   chi keo dai toi da 1 cycle khi co yeu cau nen slave khong thay valid
    //   bi rut lai.
    // ------------------------------------------------------------------
    wire idle    = (state == ST_IDLE);
    wire any_req = req0 || req1;
    wire in_wr   = (state == ST_WR) || (idle && any_req &&  pick_wr);
    wire in_rd   = (state == ST_RD) || (idle && any_req && !pick_wr);
    wire       eff_grant = idle ? pick : grant;
    wire [2:0] eff_sel   = idle ? decode(pick_addr, pick_len) : sel;

    wire [31:0] g_awaddr = eff_grant ? m1_awaddr : m0_awaddr;
    wire [7:0]  g_awlen  = eff_grant ? m1_awlen  : m0_awlen;
    wire [31:0] g_wdata  = eff_grant ? m1_wdata  : m0_wdata;
    wire [3:0]  g_wstrb  = eff_grant ? m1_wstrb  : m0_wstrb;
    wire        g_wlast  = eff_grant ? m1_wlast  : m0_wlast;
    wire [31:0] g_araddr = eff_grant ? m1_araddr : m0_araddr;
    wire [7:0]  g_arlen  = eff_grant ? m1_arlen  : m0_arlen;
    wire g_awvalid = in_wr && (eff_grant ? m1_awvalid : m0_awvalid);
    wire g_wvalid  = in_wr && (eff_grant ? m1_wvalid  : m0_wvalid);
    wire g_bready  = in_wr && (eff_grant ? m1_bready  : m0_bready);
    wire g_arvalid = in_rd && (eff_grant ? m1_arvalid : m0_arvalid);
    wire g_rready  = in_rd && (eff_grant ? m1_rready  : m0_rready);

    // Dia chi / du lieu phat chung, valid chi toi slave sel
    assign s0_awaddr = g_awaddr;  assign s0_awlen = g_awlen;  assign s0_araddr = g_araddr;  assign s0_arlen = g_arlen;
    assign s0_wdata  = g_wdata;   assign s0_wstrb = g_wstrb;  assign s0_wlast  = g_wlast;
    assign s0_awvalid = g_awvalid && (eff_sel == 3'd0);
    assign s0_wvalid  = g_wvalid  && (eff_sel == 3'd0);
    assign s0_bready  = g_bready  && (eff_sel == 3'd0);
    assign s0_arvalid = g_arvalid && (eff_sel == 3'd0);
    assign s0_rready  = g_rready  && (eff_sel == 3'd0);
    assign s1_awaddr = g_awaddr;  assign s1_wdata = g_wdata;  assign s1_wstrb = g_wstrb;  assign s1_araddr = g_araddr;
    assign s1_awvalid = g_awvalid && (eff_sel == 3'd1);
    assign s1_wvalid  = g_wvalid  && (eff_sel == 3'd1);
    assign s1_bready  = g_bready  && (eff_sel == 3'd1);
    assign s1_arvalid = g_arvalid && (eff_sel == 3'd1);
    assign s1_rready  = g_rready  && (eff_sel == 3'd1);
    assign s2_awaddr = g_awaddr;  assign s2_wdata = g_wdata;  assign s2_wstrb = g_wstrb;  assign s2_araddr = g_araddr;
    assign s2_awvalid = g_awvalid && (eff_sel == 3'd2);
    assign s2_wvalid  = g_wvalid  && (eff_sel == 3'd2);
    assign s2_bready  = g_bready  && (eff_sel == 3'd2);
    assign s2_arvalid = g_arvalid && (eff_sel == 3'd2);
    assign s2_rready  = g_rready  && (eff_sel == 3'd2);
    assign s3_awaddr = g_awaddr;  assign s3_wdata = g_wdata;  assign s3_wstrb = g_wstrb;  assign s3_araddr = g_araddr;
    assign s3_awvalid = g_awvalid && (eff_sel == 3'd3);
    assign s3_wvalid  = g_wvalid  && (eff_sel == 3'd3);
    assign s3_bready  = g_bready  && (eff_sel == 3'd3);
    assign s3_arvalid = g_arvalid && (eff_sel == 3'd3);
    assign s3_rready  = g_rready  && (eff_sel == 3'd3);

    // ------------------------------------------------------------------
    // Default slave (sel = 4 hoac 5): nhan AW + moi beat W toi WLAST roi tra B
    // loi; nhan AR roi tra AxLEN+1 beat R loi, RLAST o beat cuoi.
    // ------------------------------------------------------------------
    reg       def_w_act, def_bvalid, def_rvalid, def_rlast;
    reg [7:0] def_rcnt;
    wire def_sel     = (eff_sel == SEL_DEC) || (eff_sel == SEL_SLV);
    wire def_awready = !def_w_act && !def_bvalid;
    wire def_wready  = (def_w_act || g_awvalid) && !def_bvalid;
    wire def_arready = !def_rvalid;
    wire def_aw_hs   = def_sel && g_awvalid && def_awready;
    wire def_w_hs    = def_sel && g_wvalid  && def_wready;
    wire def_ar_hs   = def_sel && g_arvalid && def_arready;
    wire def_r_hs    = def_sel && def_rvalid && g_rready;
    wire [1:0] def_resp = (eff_sel == SEL_SLV) ? 2'b10 : 2'b11;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            def_w_act <= 1'b0; def_bvalid <= 1'b0;
            def_rvalid <= 1'b0; def_rlast <= 1'b0; def_rcnt <= 8'd0;
        end else begin
            if (def_w_hs) begin
                if (g_wlast) begin def_w_act <= 1'b0; def_bvalid <= 1'b1; end
                else               def_w_act <= 1'b1;
            end else if (def_aw_hs) def_w_act <= 1'b1;
            if (def_sel && def_bvalid && g_bready) def_bvalid <= 1'b0;

            if (def_ar_hs) begin
                def_rvalid <= 1'b1; def_rcnt <= g_arlen; def_rlast <= (g_arlen == 8'd0);
            end else if (def_r_hs) begin
                if (def_rcnt == 8'd0) begin def_rvalid <= 1'b0; def_rlast <= 1'b0; end
                else begin def_rcnt <= def_rcnt - 8'd1; def_rlast <= (def_rcnt == 8'd1); end
            end
        end
    end

    // ------------------------------------------------------------------
    // Mux phan hoi tu slave sel (slave Lite: RLAST = 1)
    // ------------------------------------------------------------------
    reg        r_awready, r_wready, r_bvalid, r_arready, r_rvalid, r_rlast;
    reg [1:0]  r_bresp, r_rresp;
    reg [31:0] r_rdata;
    always @(*) begin
        r_rlast = 1'b1;
        case (eff_sel)
            3'd0: begin r_awready = s0_awready; r_wready = s0_wready; r_bvalid = s0_bvalid; r_bresp = s0_bresp;
                        r_arready = s0_arready; r_rvalid = s0_rvalid; r_rdata = s0_rdata; r_rresp = s0_rresp;
                        r_rlast = s0_rlast; end
            3'd1: begin r_awready = s1_awready; r_wready = s1_wready; r_bvalid = s1_bvalid; r_bresp = s1_bresp;
                        r_arready = s1_arready; r_rvalid = s1_rvalid; r_rdata = s1_rdata; r_rresp = s1_rresp; end
            3'd2: begin r_awready = s2_awready; r_wready = s2_wready; r_bvalid = s2_bvalid; r_bresp = s2_bresp;
                        r_arready = s2_arready; r_rvalid = s2_rvalid; r_rdata = s2_rdata; r_rresp = s2_rresp; end
            3'd3: begin r_awready = s3_awready; r_wready = s3_wready; r_bvalid = s3_bvalid; r_bresp = s3_bresp;
                        r_arready = s3_arready; r_rvalid = s3_rvalid; r_rdata = s3_rdata; r_rresp = s3_rresp; end
            default: begin r_awready = def_awready; r_wready = def_wready; r_bvalid = def_bvalid; r_bresp = def_resp;
                        r_arready = def_arready; r_rvalid = def_rvalid; r_rdata = 32'h0; r_rresp = def_resp;
                        r_rlast = def_rlast; end
        endcase
    end

    // Ve master: ready/valid chi toi master giu grant VA chi trong dung trang thai.
    assign m0_awready = in_wr && !eff_grant && r_awready;
    assign m0_wready  = in_wr && !eff_grant && r_wready;
    assign m0_bvalid  = in_wr && !eff_grant && r_bvalid;
    assign m0_arready = in_rd && !eff_grant && r_arready;
    assign m0_rvalid  = in_rd && !eff_grant && r_rvalid;
    assign m1_awready = in_wr &&  eff_grant && r_awready;
    assign m1_wready  = in_wr &&  eff_grant && r_wready;
    assign m1_bvalid  = in_wr &&  eff_grant && r_bvalid;
    assign m1_arready = in_rd &&  eff_grant && r_arready;
    assign m1_rvalid  = in_rd &&  eff_grant && r_rvalid;
    assign m0_bresp = r_bresp;  assign m0_rresp = r_rresp;  assign m0_rdata = r_rdata;  assign m0_rlast = r_rlast;
    assign m1_bresp = r_bresp;  assign m1_rresp = r_rresp;  assign m1_rdata = r_rdata;  assign m1_rlast = r_rlast;

    // ------------------------------------------------------------------
    // FSM
    // ------------------------------------------------------------------
    wire b_done = (state == ST_WR) && r_bvalid && g_bready;
    wire r_done = (state == ST_RD) && r_rvalid && g_rready && r_rlast;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= ST_IDLE;
            grant      <= 1'b0;
            last_grant <= 1'b1;     // de M0 duoc uu tien o lan dau
            sel        <= 3'd0;
        end else begin
            case (state)
                ST_IDLE: if (any_req) begin
                    grant <= pick;
                    sel   <= decode(pick_addr, pick_len);
                    state <= pick_wr ? ST_WR : ST_RD;
                end
                ST_WR: if (b_done) begin state <= ST_IDLE; last_grant <= grant; end
                ST_RD: if (r_done) begin state <= ST_IDLE; last_grant <= grant; end
                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
