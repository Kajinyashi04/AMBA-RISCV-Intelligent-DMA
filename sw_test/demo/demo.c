/* Demo loc anh that tren kit DE10-Standard, hien ra man hinh VGA.
 *   SW[2:0] chon bo loc, SW[4:3] chon anh, SW[9] = 1 tu chuyen bo loc / anh moi 2,5 giay.
 * Moi lan doi: accelerator + DMA loc anh (do cycle), CPU tu tinh lai dung bai do bang
 * phan mem (do cycle), roi so tung pixel hai ket qua. Khop het thi LEDR3 sang.
 *
 * Bieu dien: pixel xam 0..255 luu thanh int8 = pixel - 128. Ket qua hien = q + 128.
 * Mot bo loc = 1..3 lop conv 3x3 noi tiep, khong padding (moi lop anh nho di 2 pixel).
 * Ket qua cua lop truoc duoc DMA ghi de ngay len vung anh vao, nen thanh dau vao cua
 * lop sau ma CPU khong phai sao chep: pixel ra thu n chi duoc tinh sau khi pixel vao
 * thu n da duoc doc xong, nen ghi de khong bao gio mat du lieu chua doc. */
#include <stdint.h>

#define REG(a)      (*(volatile uint32_t *)(a))
#define DMA_SRC     REG(0x40000000)
#define DMA_DST     REG(0x40000004)
#define DMA_LEN     REG(0x40000008)
#define DMA_CTRL    REG(0x4000000C)
#define DMA_STATUS  REG(0x40000010)
#define DMA_OUTLEN  REG(0x40000014)
#define TIMER       REG(0x50000000)
#define BOARD       REG(0x50000010)
#define DBG         ((volatile uint32_t *)0x50000040)
#define VGA_PTR     REG(0x50000800)
#define VGA_DATA    REG(0x50000804)
#define SWITCHES    REG(0x50000808)
#define ACC_CTRL    REG(0x60000000)
#define ACC_SHAPE   REG(0x60000008)

/* Ban do RAM 128 KB (model/make_demo_hex.py ghi anh vao dung cac dia chi nay) */
#define IMG(i)   ((const uint8_t *)(0x4000 + ((i) << 12)))  /* 4 anh 64x64 */
#define IMG_NAME(i) ((const char *)(0x8000 + ((i) << 4)))   /* ten, toi da 11 ky tu */
#define IMG_N    REG(0x8040)                                /* so anh, 1..4 */
#define BUF_A    ((int8_t *)0x8400)                         /* CPU: 4 kenh x 4096 */
#define BUF_B    ((int8_t *)0xC400)                         /* CPU: 1 kenh x 4096 */
#define STREAM   ((uint32_t *)0xE000)                       /* 608 word dau + 16 KB x 4 anh 16 kenh */
#define ST_IMG   (STREAM + 608)
#define N        64
#ifndef DEBOUNCE
#define DEBOUNCE 1000000u                                   /* 20 ms o 50 MHz */
#endif
#ifndef AUTO_WAIT
#define AUTO_WAIT 125000000u                                /* 2,5 giay */
#endif

typedef struct { uint8_t in, out; int8_t k[9]; } conn_t;    /* kernel noi kenh in -> kenh out */
typedef struct { uint8_t nconn, nout, relu, shift; int32_t bias; conn_t c[4]; } layer_t;
typedef struct { const char *name; uint8_t nlayer; const layer_t *l[3]; } filter_t;

/* Canh Sobel: lop 1 lay +gx, -gx, +gy, -gy roi ReLU; lop 2 cong lai = |gx| + |gy| */
static const layer_t L_EDGE1 = {4, 4, 1, 3, 0, {
    {0, 0, {-1, 0, 1, -2, 0, 2, -1, 0, 1}},  {0, 1, { 1, 0, -1, 2, 0, -2, 1, 0, -1}},
    {0, 2, {-1, -2, -1, 0, 0, 0, 1, 2, 1}},  {0, 3, { 1, 2, 1, 0, 0, 0, -1, -2, -1}}}};
static const layer_t L_EDGE2 = {4, 1, 0, 0, -128, {
    {0, 0, {0, 0, 0, 0, 3, 0, 0, 0, 0}},  {1, 0, {0, 0, 0, 0, 3, 0, 0, 0, 0}},
    {2, 0, {0, 0, 0, 0, 3, 0, 0, 0, 0}},  {3, 0, {0, 0, 0, 0, 3, 0, 0, 0, 0}}}};
static const layer_t L_SOBX    = {1, 1, 0, 2, 0,    {{0, 0, {-1, 0, 1, -2, 0, 2, -1, 0, 1}}}};
static const layer_t L_SOBY    = {1, 1, 0, 2, 0,    {{0, 0, {-1, -2, -1, 0, 0, 0, 1, 2, 1}}}};
static const layer_t L_OUTLINE = {1, 1, 0, 0, -128, {{0, 0, {-1, -1, -1, -1, 8, -1, -1, -1, -1}}}};
static const layer_t L_SHARP   = {1, 1, 0, 0, 0,    {{0, 0, {0, -1, 0, -1, 5, -1, 0, -1, 0}}}};
static const layer_t L_BLUR    = {1, 1, 0, 4, 0,    {{0, 0, {1, 2, 1, 2, 4, 2, 1, 2, 1}}}};
static const layer_t L_EMBOSS  = {1, 1, 0, 0, 0,    {{0, 0, {-1, -1, 0, -1, 1, 1, 0, 1, 1}}}};
static const layer_t L_NEG     = {1, 1, 0, 0, -1,   {{0, 0, {0, 0, 0, 0, -1, 0, 0, 0, 0}}}};

static const filter_t FILTERS[8] = {
    {"SOBEL EDGE",     2, {&L_EDGE1, &L_EDGE2}},
    {"SOBEL X",        1, {&L_SOBX}},
    {"SOBEL Y",        1, {&L_SOBY}},
    {"OUTLINE",        1, {&L_OUTLINE}},
    {"SHARPEN",        1, {&L_SHARP}},
    {"GAUSS BLUR x3",  3, {&L_BLUR, &L_BLUR, &L_BLUR}},
    {"EMBOSS",         1, {&L_EMBOSS}},
    {"NEGATIVE",       1, {&L_NEG}},
};

/* RV32I khong co nhan / chia */
unsigned int __mulsi3(unsigned int a, unsigned int b) {
    unsigned int r = 0;
    while (b) { if (b & 1) r += a; a <<= 1; b >>= 1; }
    return r;
}
/* clang co the goi phep nhan 64 bit khi rut gon vong lap */
unsigned long long __muldi3(unsigned long long a, unsigned long long b) {
    unsigned long long r = 0;
    while (b) { if (b & 1) r += a; a <<= 1; b >>= 1; }
    return r;
}
static uint32_t udiv(uint32_t a, uint32_t b, uint32_t *rem) {
    uint32_t q = 0, r = 0;
    for (int i = 31; i >= 0; i--) {
        r = (r << 1) | ((a >> i) & 1);
        q <<= 1;
        if (r >= b) { r -= b; q |= 1; }
    }
    if (rem) *rem = r;
    return q;
}

/* ---------------- Chu tren man hinh ---------------- */
#define HI 0x80                                       /* to mau xanh */
static void at(int row, int col) { VGA_PTR = 8192 + (row << 6) + col; }
static void puts_at(int row, int col, const char *s, int width, uint32_t attr) {
    at(row, col);
    for (int i = 0; i < width; i++) VGA_DATA = *s ? ((uint32_t)*s++ | attr) : ' ';
}
/* So khong dau, can phai trong width o, cach nhom 3 chu so bang dau phay */
static void num_at(int row, int col, uint32_t v, int width, uint32_t attr) {
    char b[16];
    int n = 0, g = 0;
    do {
        uint32_t d;
        if (g == 3) { b[n++] = ','; g = 0; }
        v = udiv(v, 10, &d);
        b[n++] = (char)('0' + d); g++;
    } while (v);
    at(row, col);
    for (int i = width - 1; i >= 0; i--) VGA_DATA = i < n ? ((uint32_t)b[i] | attr) : ' ';
}
static void kernel_at(int row, int col, const int8_t *k) {
    at(row, col);
    for (int i = 0; i < 9; i++) {
        int v = k[i];
        if (i == 3 || i == 6) at(row += 2, col);
        VGA_DATA = ' ';
        VGA_DATA = v < 0 ? '-' : ' ';
        VGA_DATA = '0' + (v < 0 ? -v : v);
    }
}

/* ---------------- Ve anh hxh vao giua khung 64x64 (vien den), buoc nhay step byte ---------------- */
static void draw(int panel, const int8_t *p, int step, int h) {
    int m = (N - h) >> 1;
    VGA_PTR = panel << 12;
    for (int y = 0; y < N; y++)
        for (int x = 0; x < N; x++) {
            uint32_t g = 0;
            if (y >= m && y < N - m && x >= m && x < N - m) { g = (uint8_t)*p ^ 0x80; p += step; }
            VGA_DATA = g;
        }
}

/* ---------------- Phan cung: accelerator + DMA ---------------- */
static void hw_header(const layer_t *l) {             /* 576 word trong so, 16 bias, 16 requant */
    int8_t *w = (int8_t *)STREAM;
    for (int i = 0; i < 608; i++) STREAM[i] = 0;
    for (int i = 0; i < l->nconn; i++) {
        const conn_t *c = &l->c[i];
        for (int t = 0; t < 9; t++) w[(t << 8) + (c->in << 4) + c->out] = c->k[t];
    }
    for (int o = 0; o < l->nout; o++) {
        STREAM[576 + o] = (uint32_t)l->bias;
        STREAM[592 + o] = 1u | ((uint32_t)l->shift << 16);     /* M = 1, S = shift */
    }
}
static void hw_run(const layer_t *l, int h, uint32_t nin, uint32_t nout) {
    ACC_SHAPE  = h | (h << 8);
    ACC_CTRL   = 1 | (l->relu << 3);                  /* START, stream, khong padding */
    DMA_SRC    = (uint32_t)STREAM;
    DMA_DST    = (uint32_t)ST_IMG;                    /* ghi de len anh vao */
    DMA_LEN    = nin;
    DMA_OUTLEN = nout;
    DMA_CTRL   = 1 | (2 << 1) | (1 << 3);             /* START, MODE = stream, PRIO */
    while (!(DMA_STATUS & 2)) { }
}

/* ---------------- Phan mem: cung bai toan, chi tinh cac kenh / trong so khac 0 ---------------- */
static inline int32_t mulw(int32_t a, uint32_t w) {   /* w nho: 1..8 */
    int32_t r = 0;
    while (w) { if (w & 1) r += a; a <<= 1; w >>= 1; }
    return r;
}
static void sw_layer(const layer_t *l, const int8_t *in, int8_t *out, int h) {
    int ho = h - 2;
    int32_t rnd = l->shift ? 1 << (l->shift - 1) : 0;
    for (int o = 0; o < l->nout; o++) {
        const int8_t *ptr[16];
        int8_t wt[16];
        int n = 0;
        for (int i = 0; i < l->nconn; i++) {
            const conn_t *c = &l->c[i];
            if (c->out != o) continue;
            const int8_t *p = in + (c->in << 12);
            for (int t = 0, x = 0; t < 9; t++) {
                if (c->k[t]) { ptr[n] = p + x; wt[n++] = c->k[t]; }
                if (++x == 3) { x = 0; p += h; }
            }
        }
        int8_t *q = out + (o << 12);
        for (int y = 0, i = 0; y < ho; y++, i += 2)
            for (int x = 0; x < ho; x++, i++) {
                int32_t a = l->bias;
                for (int j = 0; j < n; j++) {
                    int32_t v = ptr[j][i];
                    if (wt[j] < 0) a -= mulw(v, (uint32_t)-wt[j]);
                    else           a += mulw(v, (uint32_t)wt[j]);
                }
                if (l->relu && a < 0) a = 0;
                a = (a + rnd) >> l->shift;
                *q++ = a > 127 ? 127 : a < -128 ? -128 : (int8_t)a;
            }
    }
}

static uint32_t runs;

static void run(int img, int fi) {
    const filter_t *f = &FILTERS[fi];
    const int8_t *src;
    uint32_t t, hw = 0, sw = 0, prep, bytes, n, bad = 0;
    int h, i;

    puts_at(2, 2, "INPUT:", 7, 0);
    puts_at(2, 9, IMG_NAME(img), 11, HI);
    puts_at(2, 22, f->name, 16, HI);
    puts_at(20, 32, "KERNEL", 6, 0);
    kernel_at(22, 30, f->l[0]->c[0].k);
    puts_at(20, 12, "", 10, 0);
    puts_at(22, 13, "...", 10, 0);
    puts_at(24, 12, "", 11, 0);
    puts_at(26, 12, "...", 18, 0);
    num_at(24, 24, f->nlayer, 1, 0);

    /* Anh vao -> stream 16 kenh, anh nam o kenh 0, 15 kenh kia = 0 */
    t = TIMER;
    {
        const uint8_t *p = IMG(img);
        uint32_t *w = ST_IMG;
        for (i = 0; i < N * N; i++, w += 4) { w[0] = *p++; w[1] = 0; w[2] = 0; w[3] = 0; }
    }
    prep = TIMER - t;
    draw(0, (const int8_t *)IMG(img), 1, N);

    /* Phan cung */
    h = N;
    for (i = 0; i < f->nlayer; i++, h -= 2) {
        hw_header(f->l[i]);
        bytes = 608 * 4 + ((uint32_t)(h * h) << 4);
        n = (uint32_t)((h - 2) * (h - 2));
        t = TIMER;
        hw_run(f->l[i], h, bytes, n << 4);
        hw += TIMER - t;
    }
    draw(1, (const int8_t *)ST_IMG, 16, h);
    num_at(20, 12, hw, 10, HI);

    /* Phan mem */
    src = (const int8_t *)IMG(img);
    h = N;
    for (i = 0; i < f->nlayer; i++, h -= 2) {
        int8_t *dst = (i & 1) ? BUF_B : BUF_A;
        t = TIMER;
        sw_layer(f->l[i], src, dst, h);
        sw += TIMER - t;
        src = dst;
    }
    num_at(22, 12, sw, 10, 0);
    num_at(24, 12, udiv(sw + (hw >> 1), hw, 0), 10, HI);
    puts_at(24, 22, "x", 1, HI);

    /* So tung pixel */
    {
        const int8_t *a = (const int8_t *)ST_IMG;
        for (uint32_t j = 0; j < n; j++, a += 16) if (*a != src[j]) bad++;
    }
    if (bad) { puts_at(26, 12, "DIFF        PIXELS", 18, 0); num_at(26, 18, bad, 5, 0); }
    else     { puts_at(26, 12, "MATCH       PIXELS", 18, HI); num_at(26, 18, n, 5, HI); }

    BOARD   = bad ? 2 : 1;
    DBG[0]  = hw;                                     /* HEX khi SW[8] = 0 */
    DBG[1]  = sw;                                     /* HEX khi SW[8] = 1 */
    DBG[2]  = prep;
    DBG[3]  = bad;
    DBG[14] = (uint32_t)((img << 3) | fi);
    DBG[15] = ++runs;
}

void main(void) {
    uint32_t nimg = IMG_N, cur = 0;
    if (nimg == 0 || nimg > 4) nimg = 1;

    VGA_PTR = 0;                                      /* xoa man hinh */
    for (int i = 0; i < 8192; i++) VGA_DATA = 0;
    for (int i = 0; i < 2048; i++) VGA_DATA = ' ';
    puts_at(0, 0, "RISC-V SOC + DMA + 16x16 PE ACCELERATOR", 40, 0);
    puts_at(20, 1, "ACCELERATOR", 11, 0);  puts_at(20, 23, "cycles", 6, 0);
    puts_at(22, 1, "CPU ONLY", 11, 0);     puts_at(22, 23, "cycles", 6, 0);
    puts_at(24, 1, "SPEEDUP", 11, 0);
    puts_at(24, 26, "conv", 4, 0);
    puts_at(26, 1, "HW vs CPU", 11, 0);
    puts_at(28, 0, " SW2-0:filter  SW4-3:image  SW9:auto", 40, 0);

    while (1) {
        uint32_t s = SWITCHES, t0;
        if (!(s & 0x200)) cur = s & 0x1F;
        while ((cur >> 3) >= nimg) cur -= nimg << 3;
        run((int)(cur >> 3), (int)(cur & 7));
        t0 = TIMER;
        while (1) {                                   /* cho gat SW, hoac het 2,5 giay o che do tu dong */
            uint32_t now = SWITCHES;
            if ((now ^ s) & 0x21F) {
                t0 = TIMER; while (TIMER - t0 < DEBOUNCE) { }     /* cong tac nay: cho on dinh */
                break;
            }
            if ((s & 0x200) && TIMER - t0 > AUTO_WAIT) { cur = (cur + 1) & 0x1F; break; }
        }
    }
}
