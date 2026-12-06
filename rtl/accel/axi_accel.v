`timescale 1ns/1ps
// =============================================================================
// axi_accel : vo thanh ghi AXI4-Lite (S3, 0x6000_0000) quanh accel_core
//
//   0x00 CTRL      W  bit0 START, bit1 SRC_PIO, bit2 PAD, bit3 RELU
//                  R  {RELU, PAD, SRC_PIO, 0}
//   0x04 STATUS    R  bit0 BUSY, bit1 DONE, bit5:2 pha (0 ranh, 1-3 nap trong so /
//                     bias / requant, 5 tinh (anh van dang nap song song), 6 xa, 7 xong)
//   0x08 SHAPE     RW bit6:0 H, bit14:8 W
//   0x0C (du tru)  R  0
//   0x10 DATA_IN   W  PIO: day 1 word vao stream vao (chi khi SRC_PIO = 1 va
//                     accelerator con nhan du lieu vao, ke ca luc dang tinh ma anh
//                     chua nap het; neu khong tra SLVERR, bo word)
//   0x14 DATA_OUT  R  PIO: lay 1 word tu FIFO ra. FIFO rong ma accelerator con
//                     dang tinh thi slave cho (giu rvalid = 0) toi khi co word;
//                     neu accelerator khong tinh thi tra 0 + SLVERR (tranh treo bus)
//   0x18 FIFO      R  bit0 ghi DATA_IN duoc, bit1 DATA_OUT co word
//   0x20..0x2C     R  CYC_COMPUTE, CYC_WAIT_IN, CYC_STALL_OUT, CYC_TOTAL
//
//   SRC_PIO = 0: stream vao/ra cua loi noi voi cong stream cua DMA.
//   Ghi CTRL / SHAPE khi dang ban bi bo qua (nhu DMA).
// =============================================================================
module axi_accel (
    input  wire        clk,
    input  wire        rst_n,

    input  wire [31:0] s_awaddr,
    input  wire        s_awvalid,
    output wire        s_awready,
    input  wire [31:0] s_wdata,
    input  wire [3:0]  s_wstrb,
    input  wire        s_wvalid,
    output wire        s_wready,
    output reg  [1:0]  s_bresp,
    output reg         s_bvalid,
    input  wire        s_bready,
    input  wire [31:0] s_araddr,
    input  wire        s_arvalid,
    output wire        s_arready,
    output reg  [31:0] s_rdata,
    output reg  [1:0]  s_rresp,
    output reg         s_rvalid,
    input  wire        s_rready,

    // Stream tu DMA (DMA m_axis -> accelerator)
    input  wire [31:0] s_axis_tdata,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    // Stream ve DMA (accelerator -> DMA s_axis)
    output wire [31:0] m_axis_tdata,
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,

    output wire        done_o
);
    // ---------------- Thanh ghi cau hinh ----------------
    reg       src_pio, pad, relu;
    reg [6:0] cfg_h, cfg_w;
    reg       start;

    // ---------------- Loi ----------------
    wire [31:0] c_s_tdata, c_m_tdata;
    wire        c_s_tvalid, c_s_tready, c_m_tvalid, c_m_tready;
    wire        busy, done;
    wire [3:0]  phase;
    wire [31:0] cyc_compute, cyc_wait_in, cyc_stall_out, cyc_total;

    accel_core u_core (
        .clk(clk), .rst_n(rst_n), .start(start),
        .cfg_h(cfg_h), .cfg_w(cfg_w), .cfg_pad(pad), .cfg_relu(relu),
        .s_tdata(c_s_tdata), .s_tvalid(c_s_tvalid), .s_tready(c_s_tready),
        .m_tdata(c_m_tdata), .m_tvalid(c_m_tvalid), .m_tready(c_m_tready),
        .busy(busy), .done(done), .phase(phase),
        .cyc_compute(cyc_compute), .cyc_wait_in(cyc_wait_in),
        .cyc_stall_out(cyc_stall_out), .cyc_total(cyc_total));
    assign done_o = done;

    // PIO: mot word DATA_IN duoc day vao trong 1 cycle (c_s_tready = 1 suot pha nap)
    reg        pio_in_valid;
    reg [31:0] pio_in_data;
    reg        pio_out_pop;

    assign c_s_tdata     = src_pio ? pio_in_data  : s_axis_tdata;
    assign c_s_tvalid    = src_pio ? pio_in_valid : s_axis_tvalid;
    assign s_axis_tready = !src_pio && c_s_tready;
    assign m_axis_tdata  = c_m_tdata;
    assign m_axis_tvalid = !src_pio && c_m_tvalid;
    assign c_m_tready    = src_pio ? pio_out_pop : m_axis_tready;

    wire computing = (phase == 4'd5) || (phase == 4'd6);   // COMPUTE, DRAIN

    // ---------------- Kenh ghi ----------------
    reg        aw_got, w_got;
    reg [7:0]  aw_off;
    reg [31:0] w_dat;
    wire aw_hs = s_awvalid && s_awready;
    wire w_hs  = s_wvalid  && s_wready;
    assign s_awready = !aw_got && !s_bvalid;
    assign s_wready  = !w_got  && !s_bvalid;
    wire [7:0]  wr_off = aw_hs ? s_awaddr[7:0] : aw_off;
    wire [31:0] wr_dat = w_hs  ? s_wdata       : w_dat;
    wire        wr_go  = (aw_got || aw_hs) && (w_got || w_hs) && !s_bvalid;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_got <= 1'b0; w_got <= 1'b0; aw_off <= 8'd0; w_dat <= 32'd0;
            s_bvalid <= 1'b0; s_bresp <= 2'b00;
            src_pio <= 1'b0; pad <= 1'b0; relu <= 1'b0; cfg_h <= 7'd3; cfg_w <= 7'd3;
            start <= 1'b0; pio_in_valid <= 1'b0; pio_in_data <= 32'd0;
        end else begin
            start        <= 1'b0;
            pio_in_valid <= 1'b0;
            if (aw_hs) aw_off <= s_awaddr[7:0];
            if (w_hs)  w_dat  <= s_wdata;
            if (wr_go) begin
                aw_got <= 1'b0; w_got <= 1'b0;
                s_bvalid <= 1'b1; s_bresp <= 2'b00;
                case (wr_off[7:2])
                    6'h00: if (!busy) begin                      // CTRL
                        src_pio <= wr_dat[1]; pad <= wr_dat[2]; relu <= wr_dat[3];
                        start   <= wr_dat[0];
                    end
                    6'h02: if (!busy) begin                      // SHAPE
                        cfg_h <= wr_dat[6:0]; cfg_w <= wr_dat[14:8];
                    end
                    6'h04: begin                                 // DATA_IN
                        if (src_pio && c_s_tready) begin
                            pio_in_valid <= 1'b1; pio_in_data <= wr_dat;
                        end else s_bresp <= 2'b10;               // SLVERR
                    end
                    default: ;
                endcase
            end else begin
                if (aw_hs) aw_got <= 1'b1;
                if (w_hs)  w_got  <= 1'b1;
                if (s_bvalid && s_bready) s_bvalid <= 1'b0;
            end
        end
    end

    // ---------------- Kenh doc ----------------
    reg       rd_pend;
    reg [7:0] rd_off;
    assign s_arready = !rd_pend && !s_rvalid;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_pend <= 1'b0; rd_off <= 8'd0;
            s_rvalid <= 1'b0; s_rdata <= 32'd0; s_rresp <= 2'b00; pio_out_pop <= 1'b0;
        end else begin
            pio_out_pop <= 1'b0;
            if (s_arvalid && s_arready) begin
                rd_pend <= 1'b1; rd_off <= s_araddr[7:0];
            end else if (rd_pend && !pio_out_pop) begin
                s_rresp <= 2'b00;
                case (rd_off[7:2])
                    6'h00: s_rdata <= {28'd0, relu, pad, src_pio, 1'b0};
                    6'h01: s_rdata <= {26'd0, phase, done, busy};
                    6'h02: s_rdata <= {17'd0, cfg_w, 1'b0, cfg_h};
                    6'h05: begin                                   // DATA_OUT
                        if (src_pio && c_m_tvalid) begin
                            s_rdata <= c_m_tdata; pio_out_pop <= 1'b1;
                        end else if (src_pio && computing) begin
                            s_rdata <= 32'd0;                      // cho tiep
                        end else begin
                            s_rdata <= 32'd0; s_rresp <= 2'b10;
                        end
                    end
                    6'h06: s_rdata <= {30'd0, src_pio && c_m_tvalid, src_pio && c_s_tready};
                    6'h08: s_rdata <= cyc_compute;
                    6'h09: s_rdata <= cyc_wait_in;
                    6'h0A: s_rdata <= cyc_stall_out;
                    6'h0B: s_rdata <= cyc_total;
                    default: s_rdata <= 32'd0;
                endcase
                // Chi tra loi khi khong phai truong hop "DATA_OUT dang cho"
                if (!(rd_off[7:2] == 6'h05 && src_pio && !c_m_tvalid && computing)) begin
                    rd_pend <= 1'b0; s_rvalid <= 1'b1;
                end
            end else if (s_rvalid && s_rready) begin
                s_rvalid <= 1'b0;
            end
        end
    end
endmodule
