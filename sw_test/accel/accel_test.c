/* Do 3 cau hinh cua de tai tren SoC that:
 *   A: CPU tu tinh conv (RV32I khong co lenh nhan)
 *   B: accelerator, CPU nap/doc tung word qua DATA_IN / DATA_OUT (PIO)
 *   C: accelerator, DMA chay che do stream voi CTRL.PRIO = 1 (CPU chi cau hinh roi cho);
 *      C' giong C nhung PRIO = 0, CPU polling chia bus luan phien voi DMA
 * Ket qua: RES[i] = 1 PASS / 2 FAIL, PERF[i] = so cycle, DONE = 0xC0FFEE
 * Tren kit: BOARD bao PASS/FAIL ra LED, DBG[0..15] la cac so hien len LED 7 doan */
#include <stdint.h>
#include "conv_data.h"

#define REG(a)      (*(volatile uint32_t *)(a))
#define DMA_SRC     REG(0x40000000)
#define DMA_DST     REG(0x40000004)
#define DMA_LEN     REG(0x40000008)
#define DMA_CTRL    REG(0x4000000C)
#define DMA_STATUS  REG(0x40000010)
#define DMA_OUTLEN  REG(0x40000014)
#define DMA_CYCLES  REG(0x40000018)
#define TIMER       REG(0x50000000)
#define BOARD       REG(0x50000010)   /* 1 = moi bai PASS, 2 = co bai FAIL -> LED tren kit */
#define DBG         ((volatile uint32_t *)0x50000040)   /* 16 so hien len LED 7 doan, chon bang SW[3:0] */
#define ACC_CTRL    REG(0x60000000)
#define ACC_STATUS  REG(0x60000004)
#define ACC_SHAPE   REG(0x60000008)
#define ACC_DIN     REG(0x60000010)
#define ACC_DOUT    REG(0x60000014)
#define ACC_CYC_C   REG(0x60000020)
#define ACC_CYC_W   REG(0x60000024)
#define ACC_CYC_S   REG(0x60000028)
#define ACC_CYC_T   REG(0x6000002C)

#define RES   ((volatile uint32_t *)0x1C000)   /* sau vung OUT, xa code/du lieu */
#define PERF  ((volatile uint32_t *)0x1C040)
#define DONE  REG(0x1C0FC)
#define OUT   ((volatile uint32_t *)0x18000)     /* 16 KB ket qua */

/* RV32I khong co lenh nhan: compiler goi __mulsi3 cho phep nhan con lai */
unsigned int __mulsi3(unsigned int a, unsigned int b) {
    unsigned int r = 0;
    while (b) { if (b & 1) r += a; a <<= 1; b >>= 1; }
    return r;
}

/* Nhan int8 x int8 bang cong-dich, toi da 8 vong */
static inline int32_t mul8(int32_t a, int32_t b) {
    int neg = 0;
    if (a < 0) { a = -a; neg ^= 1; }
    if (b < 0) { b = -b; neg ^= 1; }
    uint32_t r = 0, ua = (uint32_t)a, ub = (uint32_t)b;
    while (ub) { if (ub & 1) r += ua; ua <<= 1; ub >>= 1; }
    return neg ? -(int32_t)r : (int32_t)r;
}

/* Requant giong het phan cung / golden model */
static int8_t requant(int32_t acc, uint32_t m, uint32_t s, int relu) {
    if (relu && acc < 0) acc = 0;
    int64_t p = 0, a = acc;
    while (m) { if (m & 1) p += a; a <<= 1; m >>= 1; }
    if (s) p = (p + ((int64_t)1 << (s - 1))) >> s;
    if (p > 127) return 127;
    if (p < -128) return -128;
    return (int8_t)p;
}

/* Cau hinh A: conv doc thang tu stream (cung dinh dang accelerator nhan) */
static void sw_conv(const uint32_t *st, int H, int W, int pad, int relu, volatile uint32_t *out) {
    const int8_t  *wt   = (const int8_t *)st;                 /* byte t*256 + r*16 + c */
    const int32_t *bias = (const int32_t *)(st + 576);
    const uint32_t *q   = st + 592;
    const int8_t  *x    = (const int8_t *)(st + 608);         /* (iy*W + ix)*16 + r */
    volatile int8_t *o  = (volatile int8_t *)out;
    int p = pad ? 1 : 0, Ho = pad ? H : H - 2, Wo = pad ? W : W - 2, n = 0;
    for (int y = 0; y < Ho; y++)
        for (int xx = 0; xx < Wo; xx++) {
            int32_t acc[16];
            for (int c = 0; c < 16; c++) acc[c] = bias[c];
            for (int t = 0, ky = 0, kx = 0; t < 9; t++, kx = (kx == 2) ? 0 : kx + 1, ky += (kx == 0)) {
                int iy = y + ky - p, ix = xx + kx - p;
                if (iy < 0 || iy >= H || ix < 0 || ix >= W) continue;
                const int8_t *px = x + (iy * W + ix) * 16;
                const int8_t *wr = wt + t * 256;
                for (int r = 0; r < 16; r++, wr += 16) {
                    int32_t a = px[r];
                    if (a == 0) continue;
                    for (int c = 0; c < 16; c++) acc[c] += mul8(a, wr[c]);
                }
            }
            for (int c = 0; c < 16; c++)
                o[n * 16 + c] = requant(acc[c], q[c] & 0xFFFF, (q[c] >> 16) & 0x1F, relu);
            n++;
        }
}

/* Cau hinh B: PIO */
static void pio_conv(const uint32_t *st, int nin, int nout, int H, int W, int pad, int relu) {
    ACC_SHAPE = H | (W << 8);
    ACC_CTRL  = 1 | 2 | (pad << 2) | (relu << 3);            /* START, SRC_PIO */
    for (int i = 0; i < nin; i++)  ACC_DIN = st[i];
    for (int i = 0; i < nout; i++) OUT[i] = ACC_DOUT;
}

/* Cau hinh C: DMA stream. prio = 1: DMA duoc uu tien hon CPU tren bus (CTRL.PRIO) */
static void dma_conv(const uint32_t *st, int nin, int nout, int H, int W, int pad, int relu, int prio) {
    ACC_SHAPE  = H | (W << 8);
    ACC_CTRL   = 1 | (pad << 2) | (relu << 3);               /* START, SRC_PIO = 0 */
    DMA_SRC    = (uint32_t)st;
    DMA_DST    = (uint32_t)OUT;
    DMA_LEN    = nin * 4;
    DMA_OUTLEN = nout * 4;
    DMA_CTRL   = 1 | (2 << 1) | (prio << 3);                 /* START, MODE = stream, PRIO */
    while (!(DMA_STATUS & 2)) { }
}

static void clear_out(int n) { for (int i = 0; i < n; i++) OUT[i] = 0xA5A5A5A5; }

static uint32_t same(const uint32_t *exp, int n) {
    for (int i = 0; i < n; i++) if (OUT[i] != exp[i]) return 2;
    return 1;
}

void main(void) {
    uint32_t t0, t1;

    /* C (DMA) */
    clear_out(SMALL_NOUT);
    t0 = TIMER; dma_conv(SMALL_IN, SMALL_NIN, SMALL_NOUT, SMALL_H, SMALL_W, SMALL_PAD, SMALL_RELU, 1); t1 = TIMER;
    PERF[2] = t1 - t0; RES[2] = same(SMALL_EXP, SMALL_NOUT);

    clear_out(BIG_NOUT);
    t0 = TIMER; dma_conv(BIG_IN, BIG_NIN, BIG_NOUT, BIG_H, BIG_W, BIG_PAD, BIG_RELU, 1); t1 = TIMER;
    PERF[4] = t1 - t0; RES[4] = same(BIG_EXP, BIG_NOUT);
    PERF[5] = ACC_CYC_T; PERF[6] = ACC_CYC_C; PERF[7] = ACC_CYC_W; PERF[8] = ACC_CYC_S;
    PERF[9] = DMA_CYCLES;

    /* C' (DMA, chia bus luan phien voi CPU dang polling) de so sanh */
    clear_out(BIG_NOUT);
    t0 = TIMER; dma_conv(BIG_IN, BIG_NIN, BIG_NOUT, BIG_H, BIG_W, BIG_PAD, BIG_RELU, 0); t1 = TIMER;
    PERF[12] = t1 - t0; RES[5] = same(BIG_EXP, BIG_NOUT);
    PERF[13] = ACC_CYC_T; PERF[14] = ACC_CYC_W;

    /* B (PIO) */
    clear_out(SMALL_NOUT);
    t0 = TIMER; pio_conv(SMALL_IN, SMALL_NIN, SMALL_NOUT, SMALL_H, SMALL_W, SMALL_PAD, SMALL_RELU); t1 = TIMER;
    PERF[1] = t1 - t0; RES[1] = same(SMALL_EXP, SMALL_NOUT);

    clear_out(BIG_NOUT);
    t0 = TIMER; pio_conv(BIG_IN, BIG_NIN, BIG_NOUT, BIG_H, BIG_W, BIG_PAD, BIG_RELU); t1 = TIMER;
    PERF[3] = t1 - t0; RES[3] = same(BIG_EXP, BIG_NOUT);
    PERF[10] = ACC_CYC_T; PERF[11] = ACC_CYC_W;

    /* A (CPU tu tinh, chi anh nho) */
    clear_out(SMALL_NOUT);
    t0 = TIMER; sw_conv(SMALL_IN, SMALL_H, SMALL_W, SMALL_PAD, SMALL_RELU, OUT); t1 = TIMER;
    PERF[0] = t1 - t0; RES[0] = same(SMALL_EXP, SMALL_NOUT);

    /* Bao ket qua ra kit: DBG[k] hien len HEX0-HEX5 khi SW[3:0] = k */
    DBG[0]  = PERF[0];   /* A : CPU tu tinh, anh 3x3          */
    DBG[1]  = PERF[1];   /* B : PIO, anh 3x3                  */
    DBG[2]  = PERF[2];   /* C : DMA, anh 3x3                  */
    DBG[3]  = PERF[3];   /* B : PIO, anh 32x32                */
    DBG[4]  = PERF[4];   /* C : DMA, anh 32x32                */
    DBG[5]  = PERF[12];  /* C': DMA PRIO = 0, anh 32x32       */
    DBG[6]  = PERF[5];   /* C : accelerator ban (tong)        */
    DBG[7]  = PERF[6];   /* C : so cycle mang PE tinh         */
    DBG[8]  = PERF[7];   /* C : cho du lieu vao               */
    DBG[9]  = PERF[8];   /* C : nghen dau ra                  */
    DBG[10] = PERF[9];   /* C : bo dem cycle cua DMA          */
    DBG[11] = PERF[10];  /* B : accelerator ban               */
    DBG[12] = PERF[11];  /* B : cho du lieu vao               */
    DBG[13] = PERF[13];  /* C': accelerator ban               */
    DBG[14] = PERF[14];  /* C': cho du lieu vao               */
    uint32_t npass = 0;
    for (int i = 0; i < 6; i++) npass += (RES[i] == 1);
    DBG[15] = npass;     /* so bai PASS tren 6                */
    BOARD = (npass == 6) ? 1 : 2;

    DONE = 0x00C0FFEE;
    while (1) { }
}
