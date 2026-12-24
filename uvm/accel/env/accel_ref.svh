// accel_ref.svh : class accel_ref (include trong accel_pkg)
// -----------------------------------------------------------------------------
class accel_ref;
    // in_w: toan bo stream vao (608 + H*W*4 word). Tra ve stream ra mong doi.
    static function void conv(int h, int w, bit pad, bit relu, const ref bit [31:0] in_w[$],
                              ref bit [31:0] out_w[$]);
        byte    wt[9][16][16];
        int     bias[16];
        longint qm[16];
        int     qs[16];
        byte    img[];
        int     ho, wo, p;
        out_w.delete();
        for (int b = 0; b < 2304; b++)
            wt[b / 256][(b / 16) % 16][b % 16] = byte'(in_w[b / 4] >> (8 * (b % 4)));
        for (int c = 0; c < 16; c++) begin
            bias[c] = int'(in_w[576 + c]);
            qm[c]   = longint'(in_w[592 + c][15:0]);
            qs[c]   = in_w[592 + c][20:16];
        end
        img = new[h * w * 16];
        for (int b = 0; b < h * w * 16; b++) img[b] = byte'(in_w[608 + b / 4] >> (8 * (b % 4)));
        p  = pad ? 1 : 0;
        ho = pad ? h : h - 2;
        wo = pad ? w : w - 2;
        for (int y = 0; y < ho; y++)
            for (int x = 0; x < wo; x++) begin
                bit [7:0] ob[16];
                for (int c = 0; c < 16; c++) begin
                    longint acc = bias[c];
                    longint q;
                    int     a32;
                    for (int t = 0; t < 9; t++) begin
                        int iy = y + t / 3 - p, ix = x + t % 3 - p;
                        if (iy >= 0 && iy < h && ix >= 0 && ix < w)
                            for (int r = 0; r < 16; r++)
                                acc += longint'(img[(iy * w + ix) * 16 + r]) * longint'(wt[t][r][c]);
                    end
                    a32 = int'(acc);                       // quan wrap 32 bit nhu phan cung
                    if (relu && a32 < 0) a32 = 0;
                    q = longint'(a32) * qm[c];
                    if (qs[c] > 0) q = (q + (longint'(1) << (qs[c] - 1))) >>> qs[c];
                    if (q > 127) q = 127;
                    if (q < -128) q = -128;
                    ob[c] = q[7:0];
                end
                for (int k = 0; k < 4; k++)
                    out_w.push_back({ob[4*k+3], ob[4*k+2], ob[4*k+1], ob[4*k]});
            end
    endfunction
endclass
