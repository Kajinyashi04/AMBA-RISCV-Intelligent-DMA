`timescale 1ns/1ps
// =============================================================================
// axi4_checker : kiem tra mot port AXI4 (burst INCR, beat 4 byte)
//   Giong axi_lite_checker (valid giu nguyen, payload dung yen, valid = 0 trong
//   reset), cong them cac quy tac burst:
//     - AxLEN dung yen cung dia chi khi cho handshake
//     - WLAST bat dung o beat thu AWLEN+1, khong som khong muon
//     - RLAST bat dung o beat thu ARLEN+1; khong co beat R nao khi khong co AR
//     - Burst khong vuot moc 4 KB
//   He thong nay moi luc chi co mot transaction tren moi port, nen checker giu
//   mot AW va mot AR dang cho.
// =============================================================================
module axi4_checker #(parameter NAME = "port") (
    input wire        clk, rst_n,
    input wire [31:0] awaddr,  input wire [7:0] awlen, input wire awvalid, input wire awready,
    input wire [31:0] wdata,   input wire [3:0] wstrb, input wire wlast, input wire wvalid, input wire wready,
    input wire [1:0]  bresp,   input wire bvalid,  input wire bready,
    input wire [31:0] araddr,  input wire [7:0] arlen, input wire arvalid, input wire arready,
    input wire [31:0] rdata,   input wire [1:0] rresp, input wire rlast, input wire rvalid, input wire rready
);
    integer errors = 0;
    integer bursts = 0;           // so burst co AxLEN > 0 da thay (de testbench biet co burst that)

    reg        p_aw, p_w, p_b, p_ar, p_r;
    reg [31:0] p_awaddr, p_wdata, p_araddr, p_rdata;
    reg [7:0]  p_awlen, p_arlen;
    reg [3:0]  p_wstrb;
    reg        p_wlast, p_rlast;
    reg [1:0]  p_bresp, p_rresp;

    // Ghi: so beat W da nhan cua burst hien tai, do dai AW neu da thay
    integer    w_cnt, wl_cnt;     // wl_cnt: so beat cua burst W da ket thuc ma chua co AW
    reg        aw_known, w_done_wait;
    reg [7:0]  aw_len_q;
    // Doc
    reg        ar_open;
    integer    r_cnt;
    reg [7:0]  ar_len_q;

    task err(input [8*64-1:0] msg);
        begin errors = errors + 1; $display("[AXI4-CHK %s] %0t: %0s", NAME, $time, msg); end
    endtask

    always @(posedge clk) begin
        if (!rst_n) begin
            if (awvalid | wvalid | bvalid | arvalid | rvalid) err("valid != 0 trong reset");
            p_aw <= 0; p_w <= 0; p_b <= 0; p_ar <= 0; p_r <= 0;
            w_cnt = 0; wl_cnt = 0; aw_known = 0; w_done_wait = 0; ar_open = 0; r_cnt = 0;
        end else begin
            // ---- on dinh khi cho handshake ----
            if (p_aw && (!awvalid || awaddr !== p_awaddr || awlen !== p_awlen)) err("AW rut valid / doi awaddr, awlen");
            if (p_w  && (!wvalid || wdata !== p_wdata || wstrb !== p_wstrb || wlast !== p_wlast)) err("W rut valid / doi wdata, wstrb, wlast");
            if (p_b  && (!bvalid || bresp !== p_bresp)) err("B rut valid / doi bresp");
            if (p_ar && (!arvalid || araddr !== p_araddr || arlen !== p_arlen)) err("AR rut valid / doi araddr, arlen");
            if (p_r  && (!rvalid || rdata !== p_rdata || rresp !== p_rresp || rlast !== p_rlast)) err("R rut valid / doi rdata, rlast");

            // ---- AW ----
            if (awvalid && awready) begin
                if (awlen != 0) bursts = bursts + 1;
                if ({22'd0, awaddr[11:2]} + awlen > 1023) err("burst ghi vuot moc 4 KB");
                if (aw_known) err("AW moi khi burst ghi truoc chua xong W");
                if (w_done_wait) begin               // W da xong truoc AW
                    if (wl_cnt != awlen + 1) err("so beat W khac AWLEN+1");
                    w_done_wait = 0;
                end else begin
                    aw_known = 1; aw_len_q = awlen;
                end
            end
            // ---- W ----
            if (wvalid && wready) begin
                w_cnt = w_cnt + 1;
                if (aw_known && !wlast && w_cnt == aw_len_q + 1) err("thieu WLAST o beat cuoi");
                if (aw_known && w_cnt > aw_len_q + 1) err("beat W vuot AWLEN+1");
                if (wlast) begin
                    if (aw_known) begin
                        if (w_cnt != aw_len_q + 1) err("WLAST som");
                        aw_known = 0;
                    end else begin
                        wl_cnt = w_cnt; w_done_wait = 1;
                    end
                    w_cnt = 0;
                end
            end
            // ---- AR / R ----
            if (rvalid && rready) begin
                if (!ar_open) err("beat R khi khong co AR");
                else begin
                    r_cnt = r_cnt + 1;
                    if (rlast !== (r_cnt == ar_len_q + 1)) err("RLAST sai vi tri");
                    if (r_cnt == ar_len_q + 1) ar_open = 0;
                end
            end
            if (arvalid && arready) begin
                if (arlen != 0) bursts = bursts + 1;
                if ({22'd0, araddr[11:2]} + arlen > 1023) err("burst doc vuot moc 4 KB");
                if (ar_open) err("AR moi khi burst doc truoc chua xong");
                ar_open = 1; ar_len_q = arlen; r_cnt = 0;
            end

            p_aw <= awvalid && !awready;  p_awaddr <= awaddr;  p_awlen <= awlen;
            p_w  <= wvalid  && !wready;   p_wdata  <= wdata;   p_wstrb <= wstrb;  p_wlast <= wlast;
            p_b  <= bvalid  && !bready;   p_bresp  <= bresp;
            p_ar <= arvalid && !arready;  p_araddr <= araddr;  p_arlen <= arlen;
            p_r  <= rvalid  && !rready;   p_rdata  <= rdata;   p_rresp <= rresp;  p_rlast <= rlast;
        end
    end
endmodule
