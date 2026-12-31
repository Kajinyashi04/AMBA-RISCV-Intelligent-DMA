`timescale 1ns/1ps
// =============================================================================
// soc_top : chi con day noi, khong chua logic
//   CPU -> core_axi_bridge -> M0 ┐
//   axi_dma (master)       -> M1 ┤ axi_interconnect ├ S0 RAM 128 KB  0x0000_0000  (AXI4, burst)
//                                                  ├ S1 axi_dma     0x4000_0000  (AXI4-Lite)
//                                                  ├ S2 Timer       0x5000_0000  (AXI4-Lite, + thanh ghi BOARD/DBG)
//                                                  └ S3 axi_accel   0x6000_0000  (AXI4-Lite)
//   CPU luon 1 beat; DMA phat burst INCR toi 16 beat.
//   Cong stream cua DMA noi voi accelerator: DMA m_axis -> accel (anh vao),
//   accel m_axis -> DMA s_axis (ket qua). Dung o DMA MODE = 2 va CTRL.SRC_PIO = 0.
// =============================================================================
module soc_top #(
    parameter RAM_INIT  = "",  // file hex nap san vao RAM khi tong hop FPGA (rong = khong nap)
    parameter VGA_EN    = 0,   // 1 = them khoi VGA cho demo loc anh (fpga/demo_top.v), 0 = khong sinh gi
    parameter JTAG_EN   = 0,   // 1 = them fpga/jtag_view.v (can VGA_EN = 1), xem man hinh tu laptop
    parameter FONT_FILE = "rtl/periph/font8x8.hex"
) (
    input  wire clk,
    input  wire rst_n,
    output wire bus_err,      // 1 = co transaction tra loi (DECERR); dinh toi khi reset
    output wire debug_done,   // = DMA STATUS.DONE
    // Bao ket qua ra kit (thanh ghi o timer S2, firmware ghi)
    output wire [1:0]  board_status,  // 0 chua xong, 1 moi bai PASS, 2 co bai FAIL
    input  wire [3:0]  dbg_sel,       // chon 1 trong 16 so DBG
    output wire [31:0] dbg_val,
    // Chi dung khi VGA_EN = 1
    input  wire [9:0]  sw_in,
    output wire        vga_clk, vga_hs, vga_vs, vga_blank_n,
    output wire [7:0]  vga_r, vga_g, vga_b
);

    // Cong native cua core
    wire        cpu_valid, cpu_ready;
    wire [31:0] cpu_addr, cpu_wdata, cpu_rdata;
    wire [3:0]  cpu_wstrb;

    // M0: CPU qua bridge
    wire [31:0] m0_awaddr, m0_wdata, m0_araddr, m0_rdata;
    wire [3:0]  m0_wstrb;
    wire [1:0]  m0_bresp, m0_rresp;
    wire m0_awvalid, m0_awready, m0_wvalid, m0_wready, m0_bvalid, m0_bready;
    wire m0_arvalid, m0_arready, m0_rvalid, m0_rready;
    wire [7:0]  m0_awlen, m0_arlen;
    wire        m0_wlast, m0_rlast;
    // M1: DMA
    wire [31:0] m1_awaddr, m1_wdata, m1_araddr, m1_rdata;
    wire [3:0]  m1_wstrb;
    wire [1:0]  m1_bresp, m1_rresp;
    wire m1_awvalid, m1_awready, m1_wvalid, m1_wready, m1_bvalid, m1_bready;
    wire m1_arvalid, m1_arready, m1_rvalid, m1_rready;
    wire [7:0]  m1_awlen, m1_arlen;
    wire        m1_wlast, m1_rlast;
    // S0: RAM
    wire [31:0] s0_awaddr, s0_wdata, s0_araddr, s0_rdata;
    wire [3:0]  s0_wstrb;
    wire [1:0]  s0_bresp, s0_rresp;
    wire s0_awvalid, s0_awready, s0_wvalid, s0_wready, s0_bvalid, s0_bready;
    wire s0_arvalid, s0_arready, s0_rvalid, s0_rready;
    wire [7:0]  s0_awlen, s0_arlen;
    wire        s0_wlast, s0_rlast;
    // S1: thanh ghi DMA
    wire [31:0] s1_awaddr, s1_wdata, s1_araddr, s1_rdata;
    wire [3:0]  s1_wstrb;
    wire [1:0]  s1_bresp, s1_rresp;
    wire s1_awvalid, s1_awready, s1_wvalid, s1_wready, s1_bvalid, s1_bready;
    wire s1_arvalid, s1_arready, s1_rvalid, s1_rready;
    // S2: timer
    wire [31:0] s2_awaddr, s2_wdata, s2_araddr, s2_rdata;
    wire [3:0]  s2_wstrb;
    wire [1:0]  s2_bresp, s2_rresp;
    wire s2_awvalid, s2_awready, s2_wvalid, s2_wready, s2_bvalid, s2_bready;
    wire s2_arvalid, s2_arready, s2_rvalid, s2_rready;
    // S3: accelerator
    wire [31:0] s3_awaddr, s3_wdata, s3_araddr, s3_rdata;
    wire [3:0]  s3_wstrb;
    wire [1:0]  s3_bresp, s3_rresp;
    wire s3_awvalid, s3_awready, s3_wvalid, s3_wready, s3_bvalid, s3_bready;
    wire s3_arvalid, s3_arready, s3_rvalid, s3_rready;

    // Stream DMA <-> accelerator
    wire [31:0] d2a_tdata, a2d_tdata;          // DMA -> accel (anh vao), accel -> DMA (ket qua)
    wire        d2a_tvalid, d2a_tready, a2d_tvalid, a2d_tready;
    wire        accel_done;

    // ------------------------------------------------------------------
    // CPU + bridge
    // ------------------------------------------------------------------
    my_riscv_core #(
        .PROGADDR_RESET(32'h0000_0000)
    ) cpu (
        .clk      (clk),
        .resetn   (rst_n),
        .mem_valid(cpu_valid),
        .mem_ready(cpu_ready),
        .mem_addr (cpu_addr),
        .mem_wdata(cpu_wdata),
        .mem_wstrb(cpu_wstrb),
        .mem_rdata(cpu_rdata)
    );

    core_axi_bridge u_bridge (
        .clk(clk), .rst_n(rst_n),
        .mem_valid(cpu_valid), .mem_ready(cpu_ready), .mem_addr(cpu_addr),
        .mem_wdata(cpu_wdata), .mem_wstrb(cpu_wstrb), .mem_rdata(cpu_rdata),
        .m_awaddr(m0_awaddr), .m_awlen(m0_awlen), .m_awvalid(m0_awvalid), .m_awready(m0_awready),
        .m_wdata(m0_wdata), .m_wstrb(m0_wstrb), .m_wlast(m0_wlast), .m_wvalid(m0_wvalid), .m_wready(m0_wready),
        .m_bresp(m0_bresp), .m_bvalid(m0_bvalid), .m_bready(m0_bready),
        .m_araddr(m0_araddr), .m_arlen(m0_arlen), .m_arvalid(m0_arvalid), .m_arready(m0_arready),
        .m_rdata(m0_rdata), .m_rresp(m0_rresp), .m_rlast(m0_rlast), .m_rvalid(m0_rvalid), .m_rready(m0_rready),
        .bus_err(bus_err)
    );

    // ------------------------------------------------------------------
    // DMA: master o M1, thanh ghi o S1, stream noi voi accelerator
    // ------------------------------------------------------------------
    wire dma_hiprio;                 // DMA dang chay voi CTRL.PRIO = 1
    axi_dma u_dma (
        .clk(clk), .rst_n(rst_n),
        .s_awaddr(s1_awaddr), .s_awvalid(s1_awvalid), .s_awready(s1_awready),
        .s_wdata(s1_wdata), .s_wstrb(s1_wstrb), .s_wvalid(s1_wvalid), .s_wready(s1_wready),
        .s_bresp(s1_bresp), .s_bvalid(s1_bvalid), .s_bready(s1_bready),
        .s_araddr(s1_araddr), .s_arvalid(s1_arvalid), .s_arready(s1_arready),
        .s_rdata(s1_rdata), .s_rresp(s1_rresp), .s_rvalid(s1_rvalid), .s_rready(s1_rready),
        .m_awaddr(m1_awaddr), .m_awlen(m1_awlen), .m_awvalid(m1_awvalid), .m_awready(m1_awready),
        .m_wdata(m1_wdata), .m_wstrb(m1_wstrb), .m_wlast(m1_wlast), .m_wvalid(m1_wvalid), .m_wready(m1_wready),
        .m_bresp(m1_bresp), .m_bvalid(m1_bvalid), .m_bready(m1_bready),
        .m_araddr(m1_araddr), .m_arlen(m1_arlen), .m_arvalid(m1_arvalid), .m_arready(m1_arready),
        .m_rdata(m1_rdata), .m_rresp(m1_rresp), .m_rlast(m1_rlast), .m_rvalid(m1_rvalid), .m_rready(m1_rready),
        .m_axis_tdata(d2a_tdata), .m_axis_tvalid(d2a_tvalid), .m_axis_tready(d2a_tready),
        .s_axis_tdata(a2d_tdata), .s_axis_tvalid(a2d_tvalid), .s_axis_tready(a2d_tready),
        .hiprio_o(dma_hiprio),
        .done_o(debug_done)
    );

    // ------------------------------------------------------------------
    // Interconnect
    // ------------------------------------------------------------------
    axi_interconnect u_ic (
        .clk(clk), .rst_n(rst_n), .m1_hiprio(dma_hiprio),
        .m0_awaddr(m0_awaddr), .m0_awlen(m0_awlen), .m0_awvalid(m0_awvalid), .m0_awready(m0_awready),
        .m0_wdata(m0_wdata), .m0_wstrb(m0_wstrb), .m0_wlast(m0_wlast), .m0_wvalid(m0_wvalid), .m0_wready(m0_wready),
        .m0_bresp(m0_bresp), .m0_bvalid(m0_bvalid), .m0_bready(m0_bready),
        .m0_araddr(m0_araddr), .m0_arlen(m0_arlen), .m0_arvalid(m0_arvalid), .m0_arready(m0_arready),
        .m0_rdata(m0_rdata), .m0_rresp(m0_rresp), .m0_rlast(m0_rlast), .m0_rvalid(m0_rvalid), .m0_rready(m0_rready),
        .m1_awaddr(m1_awaddr), .m1_awlen(m1_awlen), .m1_awvalid(m1_awvalid), .m1_awready(m1_awready),
        .m1_wdata(m1_wdata), .m1_wstrb(m1_wstrb), .m1_wlast(m1_wlast), .m1_wvalid(m1_wvalid), .m1_wready(m1_wready),
        .m1_bresp(m1_bresp), .m1_bvalid(m1_bvalid), .m1_bready(m1_bready),
        .m1_araddr(m1_araddr), .m1_arlen(m1_arlen), .m1_arvalid(m1_arvalid), .m1_arready(m1_arready),
        .m1_rdata(m1_rdata), .m1_rresp(m1_rresp), .m1_rlast(m1_rlast), .m1_rvalid(m1_rvalid), .m1_rready(m1_rready),
        .s0_awaddr(s0_awaddr), .s0_awlen(s0_awlen), .s0_awvalid(s0_awvalid), .s0_awready(s0_awready),
        .s0_wdata(s0_wdata), .s0_wstrb(s0_wstrb), .s0_wlast(s0_wlast), .s0_wvalid(s0_wvalid), .s0_wready(s0_wready),
        .s0_bresp(s0_bresp), .s0_bvalid(s0_bvalid), .s0_bready(s0_bready),
        .s0_araddr(s0_araddr), .s0_arlen(s0_arlen), .s0_arvalid(s0_arvalid), .s0_arready(s0_arready),
        .s0_rdata(s0_rdata), .s0_rresp(s0_rresp), .s0_rlast(s0_rlast), .s0_rvalid(s0_rvalid), .s0_rready(s0_rready),
        .s1_awaddr(s1_awaddr), .s1_awvalid(s1_awvalid), .s1_awready(s1_awready),
        .s1_wdata(s1_wdata), .s1_wstrb(s1_wstrb), .s1_wvalid(s1_wvalid), .s1_wready(s1_wready),
        .s1_bresp(s1_bresp), .s1_bvalid(s1_bvalid), .s1_bready(s1_bready),
        .s1_araddr(s1_araddr), .s1_arvalid(s1_arvalid), .s1_arready(s1_arready),
        .s1_rdata(s1_rdata), .s1_rresp(s1_rresp), .s1_rvalid(s1_rvalid), .s1_rready(s1_rready),
        .s2_awaddr(s2_awaddr), .s2_awvalid(s2_awvalid), .s2_awready(s2_awready),
        .s2_wdata(s2_wdata), .s2_wstrb(s2_wstrb), .s2_wvalid(s2_wvalid), .s2_wready(s2_wready),
        .s2_bresp(s2_bresp), .s2_bvalid(s2_bvalid), .s2_bready(s2_bready),
        .s2_araddr(s2_araddr), .s2_arvalid(s2_arvalid), .s2_arready(s2_arready),
        .s2_rdata(s2_rdata), .s2_rresp(s2_rresp), .s2_rvalid(s2_rvalid), .s2_rready(s2_rready),
        .s3_awaddr(s3_awaddr), .s3_awvalid(s3_awvalid), .s3_awready(s3_awready),
        .s3_wdata(s3_wdata), .s3_wstrb(s3_wstrb), .s3_wvalid(s3_wvalid), .s3_wready(s3_wready),
        .s3_bresp(s3_bresp), .s3_bvalid(s3_bvalid), .s3_bready(s3_bready),
        .s3_araddr(s3_araddr), .s3_arvalid(s3_arvalid), .s3_arready(s3_arready),
        .s3_rdata(s3_rdata), .s3_rresp(s3_rresp), .s3_rvalid(s3_rvalid), .s3_rready(s3_rready)
    );

    // ------------------------------------------------------------------
    // Slaves
    // ------------------------------------------------------------------
    axi_ram_slave #(.MEM_WORDS(32768), .AW_BITS(15), .INIT_FILE(RAM_INIT)) u_ram (
        .clk(clk), .rst_n(rst_n),
        .s_awaddr(s0_awaddr), .s_awlen(s0_awlen), .s_awvalid(s0_awvalid), .s_awready(s0_awready),
        .s_wdata(s0_wdata), .s_wstrb(s0_wstrb), .s_wlast(s0_wlast), .s_wvalid(s0_wvalid), .s_wready(s0_wready),
        .s_bresp(s0_bresp), .s_bvalid(s0_bvalid), .s_bready(s0_bready),
        .s_araddr(s0_araddr), .s_arlen(s0_arlen), .s_arvalid(s0_arvalid), .s_arready(s0_arready),
        .s_rdata(s0_rdata), .s_rresp(s0_rresp), .s_rlast(s0_rlast), .s_rvalid(s0_rvalid), .s_rready(s0_rready)
    );

    wire [31:0] timer_rdata;
    axi_timer_slave #(.COUNTER_EN(1)) u_timer (
        .clk(clk), .rst_n(rst_n),
        .s_awaddr(s2_awaddr), .s_awvalid(s2_awvalid), .s_awready(s2_awready),
        .s_wdata(s2_wdata), .s_wstrb(s2_wstrb), .s_wvalid(s2_wvalid), .s_wready(s2_wready),
        .s_bresp(s2_bresp), .s_bvalid(s2_bvalid), .s_bready(s2_bready),
        .s_araddr(s2_araddr), .s_arvalid(s2_arvalid), .s_arready(s2_arready),
        .s_rdata(timer_rdata), .s_rresp(s2_rresp), .s_rvalid(s2_rvalid), .s_rready(s2_rready),
        .board_o(board_status), .dbg_sel(dbg_sel), .dbg_val(dbg_val)
    );

    // VGA + SW cho demo loc anh: nghe bus S2 o offset >= 0x800 (timer bo qua vung nay)
    generate if (VGA_EN) begin : g_vga
        wire        vga_rd_hit;
        wire [31:0] vga_rd_data;
        wire        disp_we;
        wire [13:0] disp_addr;
        wire [7:0]  disp_data;
        wire [9:0]  sw_use;
        if (JTAG_EN) begin : g_jtag
            jtag_view u_view (.clk(clk), .rst_n(rst_n), .mem_we(disp_we), .mem_addr(disp_addr),
                              .mem_data(disp_data), .sw_board(sw_in), .sw_out(sw_use));
        end else begin : g_nojtag
            assign sw_use = sw_in;
        end
        vga_port #(.FONT_FILE(FONT_FILE)) u_vga (
            .clk(clk), .rst_n(rst_n),
            .s_awaddr(s2_awaddr), .s_awvalid(s2_awvalid), .s_awready(s2_awready),
            .s_wdata(s2_wdata), .s_wvalid(s2_wvalid), .s_wready(s2_wready),
            .s_araddr(s2_araddr), .s_arvalid(s2_arvalid), .s_arready(s2_arready),
            .rd_hit(vga_rd_hit), .rd_data(vga_rd_data), .sw_in(sw_use),
            .mem_we_o(disp_we), .mem_addr_o(disp_addr), .mem_data_o(disp_data),
            .vga_clk(vga_clk), .vga_hs(vga_hs), .vga_vs(vga_vs), .vga_blank_n(vga_blank_n),
            .vga_r(vga_r), .vga_g(vga_g), .vga_b(vga_b)
        );
        assign s2_rdata = vga_rd_hit ? vga_rd_data : timer_rdata;
    end else begin : g_novga
        assign s2_rdata = timer_rdata;
        assign {vga_clk, vga_hs, vga_vs, vga_blank_n} = 4'b0110;
        assign {vga_r, vga_g, vga_b} = 24'd0;
    end endgenerate

    // Accelerator conv 3x3 tren mang 16x16 PE (rtl/accel)
    axi_accel u_accel (
        .clk(clk), .rst_n(rst_n),
        .s_awaddr(s3_awaddr), .s_awvalid(s3_awvalid), .s_awready(s3_awready),
        .s_wdata(s3_wdata), .s_wstrb(s3_wstrb), .s_wvalid(s3_wvalid), .s_wready(s3_wready),
        .s_bresp(s3_bresp), .s_bvalid(s3_bvalid), .s_bready(s3_bready),
        .s_araddr(s3_araddr), .s_arvalid(s3_arvalid), .s_arready(s3_arready),
        .s_rdata(s3_rdata), .s_rresp(s3_rresp), .s_rvalid(s3_rvalid), .s_rready(s3_rready),
        .s_axis_tdata(d2a_tdata), .s_axis_tvalid(d2a_tvalid), .s_axis_tready(d2a_tready),
        .m_axis_tdata(a2d_tdata), .m_axis_tvalid(a2d_tvalid), .m_axis_tready(a2d_tready),
        .done_o(accel_done)
    );

endmodule
