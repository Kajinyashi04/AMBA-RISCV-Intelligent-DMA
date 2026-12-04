#!/usr/bin/env python3
"""Golden model cho accelerator conv 3x3 tren mang 16x16 PE.

Tinh dung bit (bit-exact) nhu phan cung:
    acc[c]  = bias[c] + sum_{t, r} X[y + ky - p][x + kx - p][r] * W[t][r][c]   (int32, quan wrap 32 bit)
    acc     = max(acc, 0)                       neu RELU = 1
    q       = (acc * M[c] + 2^(S[c]-1)) >> S[c] (S = 0 thi khong cong lam tron; >> la dich so hoc)
    out     = bao hoa q ve [-128, 127]
    p = 1 khi PAD = 1 (padding same, X ngoai anh = 0), p = 0 khi PAD = 0.

Thu tu stream vao (word 32 bit, byte thap truoc):
    576 word trong so (byte i: t = i // 256, r = (i // 16) % 16, c = i % 16)
    16 word bias (int32)
    16 word requant (bit 15:0 = M, bit 20:16 = S)
    H*W*4 word anh vao, HWC, byte 0 cua word 0 = kenh 0
Stream ra: Hout*Wout*4 word, HWC.

Cach dung:
    python3 model/conv_golden.py --selftest
    python3 model/conv_golden.py --h 8 --w 8 --pad 1 --relu 1 --seed 1 --out build/vec/c1
        -> in.hex (stream vao), exp.hex (stream ra mong doi), cfg.txt
"""
import argparse
import os
import numpy as np

N = 16


def wrap32(a):
    a = np.asarray(a, dtype=np.int64)
    return ((a + (1 << 31)) % (1 << 32)) - (1 << 31)


def requant(acc, M, S, relu):
    """acc: int64 [..., 16], M, S: [16]. Tra ve int8 dung nhu phan cung."""
    acc = wrap32(acc)
    if relu:
        acc = np.maximum(acc, 0)
    M = np.asarray(M, dtype=np.int64)
    S = np.asarray(S, dtype=np.int64)
    rnd = np.where(S > 0, np.left_shift(1, np.maximum(S - 1, 0)), 0)
    q = (acc * M + rnd) >> S                 # numpy >> tren int64 la dich so hoc
    return np.clip(q, -128, 127).astype(np.int8)


def conv_ref(X, Wt, bias, M, S, pad, relu):
    """X: int8 [H, W, 16], Wt: int8 [9, 16, 16] (t, r=cin, c=cout). Ban vector hoa."""
    H, Wd, _ = X.shape
    Xp = np.pad(X.astype(np.int64), ((1, 1), (1, 1), (0, 0))) if pad else X.astype(np.int64)
    Ho, Wo = (H, Wd) if pad else (H - 2, Wd - 2)
    acc = np.zeros((Ho, Wo, N), dtype=np.int64) + np.asarray(bias, dtype=np.int64)
    for t in range(9):
        ky, kx = divmod(t, 3)
        acc += Xp[ky:ky + Ho, kx:kx + Wo, :] @ Wt[t].astype(np.int64)
    return requant(acc, M, S, relu)


def conv_naive(X, Wt, bias, M, S, pad, relu):
    """Ban vong lap thuan, dung thu tu tinh cua phan cung, de doi chieu conv_ref."""
    H, Wd, _ = X.shape
    p = 1 if pad else 0
    Ho, Wo = (H, Wd) if pad else (H - 2, Wd - 2)
    out = np.zeros((Ho, Wo, N), dtype=np.int8)
    for y in range(Ho):
        for x in range(Wo):
            acc = [int(b) for b in bias]
            for t in range(9):
                ky, kx = divmod(t, 3)
                iy, ix = y + ky - p, x + kx - p
                if 0 <= iy < H and 0 <= ix < Wd:
                    for c in range(N):
                        acc[c] += sum(int(X[iy, ix, r]) * int(Wt[t, r, c]) for r in range(N))
            out[y, x] = requant(np.array(acc), M, S, relu)
    return out


def bytes_to_words(b):
    b = np.asarray(b, dtype=np.uint8).reshape(-1, 4).astype(np.uint32)
    return b[:, 0] | (b[:, 1] << 8) | (b[:, 2] << 16) | (b[:, 3] << 24)


def pack_stream(X, Wt, bias, M, S):
    w = bytes_to_words(Wt.astype(np.int8).view(np.uint8).reshape(-1))          # (t, r, c)
    b = np.asarray(bias, dtype=np.int64).astype(np.uint32)
    q = (np.asarray(M, dtype=np.uint32) & 0xFFFF) | ((np.asarray(S, dtype=np.uint32) & 0x1F) << 16)
    x = bytes_to_words(X.astype(np.int8).view(np.uint8).reshape(-1))           # HWC
    return np.concatenate([w, b, q, x]).astype(np.uint32)


def pack_out(O):
    return bytes_to_words(O.astype(np.int8).view(np.uint8).reshape(-1))


def random_case(rng, H, Wd, wide=False):
    X = rng.integers(-128, 128, size=(H, Wd, N), dtype=np.int64).astype(np.int8)
    Wt = rng.integers(-128, 128, size=(9, N, N), dtype=np.int64).astype(np.int8)
    if wide:     # gia tri bien de thu tran / bao hoa
        X[...] = rng.choice([-128, 127], size=X.shape)
        Wt[...] = rng.choice([-128, 127], size=Wt.shape)
    bias = rng.integers(-(1 << 20), 1 << 20, size=N)
    M = rng.integers(1, 1 << 16, size=N)
    S = rng.integers(27, 32, size=N)            # (acc * M) >> S roi vao vung int8, it bao hoa
    S[0] = 0                                    # truong hop S = 0 (khong lam tron)
    M[0] = 1
    return X, Wt, bias, M, S


def write_hex(path, words):
    with open(path, "w") as f:
        for w in words:
            f.write("%08x\n" % int(w))


def selftest():
    rng = np.random.default_rng(7)
    n = 0
    for H, Wd, pad, relu, wide in [(3, 3, 0, 0, 0), (3, 3, 1, 1, 0), (5, 4, 1, 0, 0),
                                   (4, 6, 0, 1, 1), (6, 5, 1, 1, 1)]:
        X, Wt, bias, M, S = random_case(rng, H, Wd, wide)
        a = conv_ref(X, Wt, bias, M, S, pad, relu)
        b = conv_naive(X, Wt, bias, M, S, pad, relu)
        assert np.array_equal(a, b), (H, Wd, pad, relu)
        n += 1
    # Requant: lam tron va bao hoa
    assert requant(np.array([5] * 16), [1] * 16, [1] * 16, 0)[0] == 3       # 2.5 -> 3
    assert requant(np.array([-5] * 16), [1] * 16, [1] * 16, 0)[0] == -2     # -2.5 -> -2 (len tren)
    assert requant(np.array([1000] * 16), [1] * 16, [0] * 16, 0)[0] == 127
    assert requant(np.array([-1000] * 16), [1] * 16, [0] * 16, 1)[0] == 0
    assert requant(np.array([-1000] * 16), [1] * 16, [0] * 16, 0)[0] == -128
    # Thu tu stream
    X, Wt, bias, M, S = random_case(rng, 3, 3)
    s = pack_stream(X, Wt, bias, M, S)
    assert len(s) == 576 + 16 + 16 + 9 * 4
    assert (s[0] & 0xFF) == (int(Wt[0, 0, 0]) & 0xFF) and ((s[0] >> 24) & 0xFF) == (int(Wt[0, 0, 3]) & 0xFF)
    assert (s[4] & 0xFF) == (int(Wt[0, 1, 0]) & 0xFF) and (s[64] & 0xFF) == (int(Wt[1, 0, 0]) & 0xFF)
    print("selftest: %d ca conv khop giua ban vector va ban vong lap, requant + stream OK" % n)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--h", type=int, default=8)
    ap.add_argument("--w", type=int, default=8)
    ap.add_argument("--pad", type=int, default=1)
    ap.add_argument("--relu", type=int, default=1)
    ap.add_argument("--wide", type=int, default=0)
    ap.add_argument("--edge", type=int, default=0,
                    help="1 = anh toan 0, acc = bias quanh bien bao hoa / lam tron (test hau xu ly)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default="build/vec/case")
    a = ap.parse_args()
    if a.selftest:
        selftest()
        return
    assert 3 <= a.h <= 64 and 3 <= a.w <= 64 and a.h * a.w <= 4096
    rng = np.random.default_rng(a.seed)
    X, Wt, bias, M, S = random_case(rng, a.h, a.w, a.wide)
    if a.edge:
        X[...] = 0
        bias = np.array([126, 127, 128, 129, -127, -128, -129, -130,
                         253, 254, 255, 256, -255, -256, -257, -258])
        M = np.ones(N, dtype=np.int64)
        S = np.array([0] * 8 + [1] * 8)
    O = conv_ref(X, Wt, bias, M, S, a.pad, a.relu)
    sin, sout = pack_stream(X, Wt, bias, M, S), pack_out(O)
    os.makedirs(a.out, exist_ok=True)
    write_hex(os.path.join(a.out, "in.hex"), sin)
    write_hex(os.path.join(a.out, "exp.hex"), sout)
    with open(os.path.join(a.out, "cfg.txt"), "w") as f:
        f.write("%d %d %d %d %d %d\n" % (a.h, a.w, a.pad, a.relu, len(sin), len(sout)))
    print("%s: H=%d W=%d PAD=%d RELU=%d, vao %d word, ra %d word"
          % (a.out, a.h, a.w, a.pad, a.relu, len(sin), len(sout)))


if __name__ == "__main__":
    main()
