`timescale 1ns/1ps
// =============================================================================
// core_axi_bridge : cong native (mem_valid/mem_ready) cua my_riscv_core
//                   -> AXI4 master, moi transaction 1 beat (AxLEN = 0, WLAST = 1)
//   - Core giu mem_valid + addr/wdata/wstrb dung yen toi khi thay mem_ready,
//     nen noi thang payload ra AXI van dung quy tac "payload dung yen".
//   - mem_ready la xung 1 cycle (core ha mem_valid ngay canh clock thay ready).
//   - bresp/rresp != OKAY -> bus_err dinh (sticky).
// =============================================================================
module core_axi_bridge (
    input  wire        clk,
    input  wire        rst_n,

    // Phia core
    input  wire        mem_valid,
    output wire        mem_ready,
    input  wire [31:0] mem_addr,
    input  wire [31:0] mem_wdata,
    input  wire [3:0]  mem_wstrb,
    output wire [31:0] mem_rdata,

    // Phia AXI4-Lite master
    output wire [31:0] m_awaddr,
    output wire [7:0]  m_awlen,          // luon 0: core chi doc/ghi 1 beat
    output wire        m_awvalid,
    input  wire        m_awready,
    output wire [31:0] m_wdata,
    output wire [3:0]  m_wstrb,
    output wire        m_wlast,          // luon 1
    output wire        m_wvalid,
    input  wire        m_wready,
    input  wire [1:0]  m_bresp,
    input  wire        m_bvalid,
    output wire        m_bready,
    output wire [31:0] m_araddr,
    output wire [7:0]  m_arlen,          // luon 0
    output wire        m_arvalid,
    input  wire        m_arready,
    input  wire [31:0] m_rdata,
    input  wire [1:0]  m_rresp,
    input  wire        m_rlast,          // khong dung (moi lan doc 1 beat)
    input  wire        m_rvalid,
    output wire        m_rready,

    output reg         bus_err
);

    localparam S_IDLE   = 3'd0,
               S_WRITE  = 3'd1,
               S_WAIT_B = 3'd2,
               S_READ   = 3'd3,
               S_WAIT_R = 3'd4;

    reg [2:0] state;
    reg       aw_pend, w_pend;

    // Payload noi thang tu core (core giu on dinh suot transaction)
    assign m_awaddr = mem_addr;
    assign m_wdata  = mem_wdata;
    assign m_wstrb  = mem_wstrb;
    assign m_araddr = mem_addr;
    assign m_awlen  = 8'd0;
    assign m_arlen  = 8'd0;
    assign m_wlast  = 1'b1;

    // valid chi lay tu thanh ghi / trang thai, khong phu thuoc ready
    assign m_awvalid = (state == S_WRITE) && aw_pend;
    assign m_wvalid  = (state == S_WRITE) && w_pend;
    assign m_arvalid = (state == S_READ);
    assign m_bready  = (state == S_WAIT_B);
    assign m_rready  = (state == S_WAIT_R);

    assign mem_ready = ((state == S_WAIT_B) && m_bvalid) ||
                       ((state == S_WAIT_R) && m_rvalid);
    assign mem_rdata = m_rdata;

    wire aw_left = aw_pend && !m_awready;   // AW con cho sau cycle nay?
    wire w_left  = w_pend  && !m_wready;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state   <= S_IDLE;
            aw_pend <= 1'b0;
            w_pend  <= 1'b0;
            bus_err <= 1'b0;
        end else begin
            case (state)
                S_IDLE: if (mem_valid) begin
                    if (|mem_wstrb) begin
                        state   <= S_WRITE;
                        aw_pend <= 1'b1;
                        w_pend  <= 1'b1;
                    end else begin
                        state   <= S_READ;
                    end
                end

                S_WRITE: begin
                    aw_pend <= aw_left;
                    w_pend  <= w_left;
                    if (!aw_left && !w_left) state <= S_WAIT_B;
                end

                S_WAIT_B: if (m_bvalid) begin
                    state <= S_IDLE;
                    if (m_bresp != 2'b00) begin
                        bus_err <= 1'b1;
                        // synthesis translate_off
                        $display("[BRIDGE] %0t: loi ghi addr=%h bresp=%b", $time, mem_addr, m_bresp);
                        // synthesis translate_on
                    end
                end

                S_READ: if (m_arready) state <= S_WAIT_R;

                S_WAIT_R: if (m_rvalid) begin
                    state <= S_IDLE;
                    if (m_rresp != 2'b00) begin
                        bus_err <= 1'b1;
                        // synthesis translate_off
                        $display("[BRIDGE] %0t: loi doc addr=%h rresp=%b", $time, mem_addr, m_rresp);
                        // synthesis translate_on
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
