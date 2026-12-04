/* Test DMA tren SoC that: CPU lap trinh DMA qua bus, so sanh voi CPU tu copy.
 * Ket qua: RES[0..6] = 1 PASS / 2 FAIL, PERF[0..3] = so cycle, DONE = 0xC0FFEE */
#include <stdint.h>

#define REG(a)      (*(volatile uint32_t *)(a))
#define DMA_SRC     REG(0x40000000)
#define DMA_DST     REG(0x40000004)
#define DMA_LEN     REG(0x40000008)
#define DMA_CTRL    REG(0x4000000C)
#define DMA_STATUS  REG(0x40000010)
#define DMA_OUTLEN  REG(0x40000014)
#define DMA_CYCLES  REG(0x40000018)
#define TIMER       REG(0x50000000)
#define ACC_CTRL    REG(0x60000000)
#define ACC_STATUS  REG(0x60000004)
#define ACC_SHAPE   REG(0x60000008)

#define DMA_START   1u
#define MODE(m)     ((uint32_t)(m) << 1)
#define M_MEMCPY    0
#define M_THRESH    1
#define M_STREAM    2
#define ST_DONE     2u
#define ST_ERR      4u

#define RES   ((volatile uint32_t *)0xC00)
#define PERF  ((volatile uint32_t *)0xC40)
#define DONE  REG(0xCFC)

#define N     64                                /* so word moi lan */
#define SRC   ((volatile uint32_t *)0x2000)
#define DST_C ((volatile uint32_t *)0x3000)     /* CPU copy */
#define DST_D ((volatile uint32_t *)0x4000)     /* DMA copy */
#define DST_T ((volatile uint32_t *)0x5000)     /* threshold */
#define DST_S ((volatile uint32_t *)0x6000)     /* stream */

static uint32_t dma_run(uint32_t src, uint32_t dst, uint32_t len, uint32_t olen, uint32_t mode) {
    DMA_SRC = src; DMA_DST = dst; DMA_LEN = len; DMA_OUTLEN = olen;
    DMA_CTRL = DMA_START | MODE(mode);
    while (!(DMA_STATUS & ST_DONE)) { }
    return DMA_STATUS;
}

static uint32_t thresh(uint32_t d) {
    uint32_t r = 0;
    for (int b = 0; b < 32; b += 8)
        if (((d >> b) & 0xFF) > 128) r |= 0xFFu << b;
    return r;
}

void main(void) {
    uint32_t x = 0x12345678;
    for (int i = 0; i < N; i++) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; SRC[i] = x; }

    /* Cau hinh B (rut gon): CPU tu chuyen tung word */
    uint32_t t0 = TIMER;
    for (int i = 0; i < N; i++) DST_C[i] = SRC[i];
    uint32_t t1 = TIMER;

    /* Cau hinh C (rut gon): DMA memcpy */
    uint32_t st = dma_run(0x2000, 0x4000, N * 4, 0, M_MEMCPY);
    uint32_t t2 = TIMER;
    uint32_t dma_cyc = DMA_CYCLES;

    int ok_c = 1, ok_d = 1;
    for (int i = 0; i < N; i++) { if (DST_C[i] != SRC[i]) ok_c = 0; if (DST_D[i] != SRC[i]) ok_d = 0; }
    RES[0] = ok_c ? 1 : 2;
    RES[1] = (ok_d && !(st & ST_ERR)) ? 1 : 2;

    /* Threshold (che do cua DMA cu) */
    st = dma_run(0x2000, 0x5000, N * 4, 0, M_THRESH);
    int ok_t = !(st & ST_ERR);
    for (int i = 0; i < N; i++) if (DST_T[i] != thresh(SRC[i])) ok_t = 0;
    RES[2] = ok_t ? 1 : 2;

    /* Stream qua accelerator: conv 3x3 "identity" (W[tap 4][r][r] = 1, bias 0, M = 1,
     * S = 0) tren anh 3x3x16 khong padding -> 1 diem ra = pixel giua = SRC[16..19] */
    volatile uint32_t *sb = (volatile uint32_t *)0x7000;
    for (int i = 0; i < 576; i++) sb[i] = 0;
    for (int r = 0; r < 16; r++) { int b = 4 * 256 + r * 16 + r; sb[b >> 2] |= 1u << (8 * (b & 3)); }
    for (int i = 0; i < 16; i++) { sb[576 + i] = 0; sb[592 + i] = 1; }
    for (int i = 0; i < 36; i++) sb[608 + i] = SRC[i];
    ACC_SHAPE = 3 | (3 << 8);
    ACC_CTRL  = 1;                                       /* START, SRC_PIO = 0 */
    st = dma_run(0x7000, 0x6000, 644 * 4, 16, M_STREAM);
    int ok_s = !(st & ST_ERR) && (ACC_STATUS & 2);
    for (int i = 0; i < 4; i++) if (DST_S[i] != SRC[16 + i]) ok_s = 0;
    RES[3] = ok_s ? 1 : 2;

    /* Dia chi sai -> ERR, roi chay lai binh thuong */
    st = dma_run(0x70000000, 0x6000, 16, 0, M_MEMCPY);
    RES[4] = (st & ST_ERR) ? 1 : 2;

    /* Thanh ghi CTRL doc kieu cu (firmware cu: while (DMA_CTRL != 2)) */
    dma_run(0x2000, 0x6000, 16, 0, M_MEMCPY);
    RES[5] = (DMA_CTRL == 2) ? 1 : 2;

    /* RAM 128 KB: DMA ghi vao nua tren (0x1F000), CPU doc lai; 0x1FFFC khong duoc
     * de len 0x0FFFC (neu decode/RAM con 64 KB thi hai dia chi nay trung nhau) */
    volatile uint32_t *hi = (volatile uint32_t *)0x1F000;
    REG(0x0FFFC) = 0x11111111;
    REG(0x1FFFC) = 0x22222222;
    st = dma_run(0x2000, 0x1F000, N * 4, 0, M_MEMCPY);
    int ok_h = !(st & ST_ERR) && REG(0x0FFFC) == 0x11111111 && REG(0x1FFFC) == 0x22222222;
    for (int i = 0; i < N; i++) if (hi[i] != SRC[i]) ok_h = 0;
    RES[6] = ok_h ? 1 : 2;

    PERF[0] = t1 - t0;      /* CPU copy N word, tinh ca vong lap */
    PERF[1] = t2 - t1;      /* DMA: cau hinh + chay + polling, nhin tu CPU */
    PERF[2] = dma_cyc;      /* DMA tu dem: chi phan chay */
    PERF[3] = N;
    DONE = 0x00C0FFEE;
    while (1) { }
}
