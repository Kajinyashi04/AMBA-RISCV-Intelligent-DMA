`timescale 1ns/1ps
// =============================================================================
// accel_array : mang systolic weight-stationary 16x16 kem skew / deskew
//
//   Hang r  = kenh vao r  (activation di ngang, tu trai sang phai)
//   Cot  c  = kenh ra  c  (tong rieng di doc, tu tren xuong duoi)
//   PE[r][c] giu W_t[r][c] cho ca 9 tap t.
//
//   Moi cycle co en = 1 va in_valid = 1, mang nhan mot vector 16 kenh
//   (in_vec, byte r = kenh r) cung tap in_tap, va sau LAT = 31 cycle co en
//   tra ra 16 tong rieng:
//       out_psum[c] = sum_r  in_vec[r] * W_in_tap[r][c]
//   in_last di kem du lieu (bo cong don dung no de biet tap cuoi cung).
//
//   Nap trong so: moi word (w_data) chua 4 byte cho PE[w_r][4*w_cg .. 4*w_cg+3]
//   cua tap w_t, dung thu tu stream trong tai lieu (word k: t = k/64,
//   r = (k/4)%16, cg = k%4).
//
//   en = 0 dong bang toan bo duong ong (skew, mang, deskew, metadata).
//   Ket qua duoc "tieu thu" tai canh clock co en = 1 va out_valid = 1.
// =============================================================================
module accel_array #(
    parameter PW       = 20,
    // So hang PE dung khoi DSP cho bo nhan, cac hang con lai dung logic.
    // 3 hang = 48 khoi; 16 bo nhan requant 32x17 can toi da ~48 khoi nua,
    // tong <= 112 khoi DSP cua Cyclone V 5CSXFC6 (DE10-Standard)
    parameter DSP_ROWS = 3
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              en,

    input  wire              w_we,
    input  wire [3:0]        w_t,
    input  wire [3:0]        w_r,
    input  wire [1:0]        w_cg,
    input  wire [31:0]       w_data,

    input  wire              in_valid,
    input  wire              in_last,
    input  wire [3:0]        in_tap,
    input  wire [127:0]      in_vec,

    output wire              out_valid,
    output wire              out_last,
    output wire [16*PW-1:0]  out_psum
);
    localparam N   = 16;
    localparam LAT = 2*N - 1;          // 15 skew + 16 PE + 0 ... = 31 (xem tai lieu)

    // Day noi giua cac PE: chi so [r][c] trai phang thanh r*N + c
    wire [7:0]    a_h  [0:N*(N+1)-1];  // a vao PE[r][c] la a_h[r*(N+1)+c]
    wire [3:0]    t_h  [0:N*(N+1)-1];
    wire          v_h  [0:N*(N+1)-1];
    wire [PW-1:0] p_v  [0:(N+1)*N-1];  // psum vao PE[r][c] la p_v[r*N+c]

    genvar r, c, k;

    // ---------------- Skew: hang r tre r cycle ----------------
    generate
        for (r = 0; r < N; r = r + 1) begin : g_skew
            if (r == 0) begin : g_direct
                assign a_h[0] = in_vec[7:0];
                assign t_h[0] = in_tap;
                assign v_h[0] = in_valid;
            end else begin : g_sr
                reg [12:0] sr [0:r-1];             // {v, t, a}
                integer i;
                always @(posedge clk or negedge rst_n) begin
                    if (!rst_n) begin
                        for (i = 0; i < r; i = i + 1) sr[i] <= 13'd0;
                    end else if (en) begin
                        sr[0] <= {in_valid, in_tap, in_vec[8*r +: 8]};
                        for (i = 1; i < r; i = i + 1) sr[i] <= sr[i-1];
                    end
                end
                assign a_h[r*(N+1)] = sr[r-1][7:0];
                assign t_h[r*(N+1)] = sr[r-1][11:8];
                assign v_h[r*(N+1)] = sr[r-1][12];
            end
        end
    endgenerate

    // ---------------- Luoi 16x16 PE ----------------
    generate
        for (c = 0; c < N; c = c + 1) begin : g_ptop
            assign p_v[c] = {PW{1'b0}};
        end
        for (r = 0; r < N; r = r + 1) begin : g_row
            for (c = 0; c < N; c = c + 1) begin : g_col
                wire pe_we = w_we && (w_r == r) && (w_cg == c / 4);
                accel_pe #(.PW(PW), .USE_DSP(r < DSP_ROWS)) u_pe (
                    .clk(clk), .rst_n(rst_n), .en(en),
                    .w_we(pe_we), .w_t(w_t), .w_byte(w_data[8*(c%4) +: 8]),
                    .a_in(a_h[r*(N+1)+c]), .t_in(t_h[r*(N+1)+c]), .v_in(v_h[r*(N+1)+c]),
                    .psum_in(p_v[r*N+c]),
                    .a_out(a_h[r*(N+1)+c+1]), .t_out(t_h[r*(N+1)+c+1]), .v_out(v_h[r*(N+1)+c+1]),
                    .psum_out(p_v[(r+1)*N+c]));
            end
        end
    endgenerate

    // ---------------- Deskew: cot c tre them 15 - c cycle ----------------
    generate
        for (c = 0; c < N; c = c + 1) begin : g_deskew
            if (c == N-1) begin : g_direct
                assign out_psum[PW*c +: PW] = p_v[N*N + c];
            end else begin : g_sr
                localparam D = N - 1 - c;
                reg [PW-1:0] sr [0:D-1];
                integer i;
                always @(posedge clk or negedge rst_n) begin
                    if (!rst_n) begin
                        for (i = 0; i < D; i = i + 1) sr[i] <= {PW{1'b0}};
                    end else if (en) begin
                        sr[0] <= p_v[N*N + c];
                        for (i = 1; i < D; i = i + 1) sr[i] <= sr[i-1];
                    end
                end
                assign out_psum[PW*c +: PW] = sr[D-1];
            end
        end
    endgenerate

    // ---------------- Metadata {valid, last}: tre dung LAT cycle ----------------
    reg [1:0] meta [0:LAT-1];
    integer m;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (m = 0; m < LAT; m = m + 1) meta[m] <= 2'b00;
        end else if (en) begin
            meta[0] <= {in_valid, in_valid & in_last};
            for (m = 1; m < LAT; m = m + 1) meta[m] <= meta[m-1];
        end
    end
    assign out_valid = meta[LAT-1][1];
    assign out_last  = meta[LAT-1][0];
endmodule
