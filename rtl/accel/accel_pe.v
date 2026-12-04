`timescale 1ns/1ps
// =============================================================================
// accel_pe : mot PE cua mang systolic weight-stationary 16x16
//   - Giu 9 trong so int8 (moi tap t = 3*ky + kx mot trong so)
//   - Activation (a, t, v) di tu trai sang phai, tre 1 cycle moi PE
//   - Tong rieng (psum) di tu tren xuong duoi:
//         psum_out = psum_in + (v ? a * w[t] : 0)
//   - en = 0: moi thanh ghi du lieu dung yen (back-pressure chung cua mang)
//   - Ghi trong so (w_we) khong phu thuoc en
// =============================================================================
module accel_pe #(
    parameter PW = 20                    // do rong psum: 16 tich int8 -> 19 bit + dau
) (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 en,

    input  wire                 w_we,
    input  wire [3:0]           w_t,
    input  wire [7:0]           w_byte,

    input  wire [7:0]           a_in,
    input  wire [3:0]           t_in,
    input  wire                 v_in,
    input  wire signed [PW-1:0] psum_in,

    output reg  [7:0]           a_out,
    output reg  [3:0]           t_out,
    output reg                  v_out,
    output reg  signed [PW-1:0] psum_out
);
    reg signed [7:0] w0, w1, w2, w3, w4, w5, w6, w7, w8;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w0 <= 8'sd0; w1 <= 8'sd0; w2 <= 8'sd0; w3 <= 8'sd0; w4 <= 8'sd0;
            w5 <= 8'sd0; w6 <= 8'sd0; w7 <= 8'sd0; w8 <= 8'sd0;
        end else if (w_we) begin
            case (w_t)
                4'd0: w0 <= w_byte;  4'd1: w1 <= w_byte;  4'd2: w2 <= w_byte;
                4'd3: w3 <= w_byte;  4'd4: w4 <= w_byte;  4'd5: w5 <= w_byte;
                4'd6: w6 <= w_byte;  4'd7: w7 <= w_byte;  4'd8: w8 <= w_byte;
                default: ;
            endcase
        end
    end

    // Mux 9:1 chon trong so cua tap hien tai
    reg signed [7:0] w_sel;
    always @(*) begin
        case (t_in)
            4'd0: w_sel = w0;  4'd1: w_sel = w1;  4'd2: w_sel = w2;
            4'd3: w_sel = w3;  4'd4: w_sel = w4;  4'd5: w_sel = w5;
            4'd6: w_sel = w6;  4'd7: w_sel = w7;  4'd8: w_sel = w8;
            default: w_sel = 8'sd0;
        endcase
    end

    wire signed [15:0]   prod = $signed(a_in) * w_sel;
    wire signed [PW-1:0] add  = v_in ? {{(PW-16){prod[15]}}, prod} : {PW{1'b0}};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            a_out <= 8'd0; t_out <= 4'd0; v_out <= 1'b0; psum_out <= {PW{1'b0}};
        end else if (en) begin
            a_out    <= a_in;
            t_out    <= t_in;
            v_out    <= v_in;
            psum_out <= psum_in + add;
        end
    end
endmodule
