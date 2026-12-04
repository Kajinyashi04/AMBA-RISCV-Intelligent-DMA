#include <stdint.h>
#define RES ((volatile uint32_t *)0xC00)

/* RV32I khong co lenh nhan: compiler goi __mulsi3. Voi -nostdlib phai tu cung cap (hoac link -lgcc). */
unsigned int __mulsi3(unsigned int a, unsigned int b) {
    unsigned int r = 0;
    while (b) { if (b & 1) r += a; a <<= 1; b >>= 1; }
    return r;
}

__attribute__((noinline)) int fib(int n) { return (n < 2) ? n : fib(n - 1) + fib(n - 2); }

__attribute__((noinline)) int dot_i8(const int8_t *a, const int8_t *b, int n) {
    int s = 0;
    for (int i = 0; i < n; i++) s += a[i] * b[i];
    return s;
}

volatile int8_t va[6] = {-3, 5, -7, 127, -128, 9};
volatile int8_t vb[6] = { 2, -4, 6, -1,  -1, 0};

void c_tests(void) {
    RES[13] = (fib(10) == 55) ? 1 : 2;                    /* T13: de quy -> JALR, stack, BLT */
    int8_t a[6], b[6];
    for (int i = 0; i < 6; i++) { a[i] = va[i]; b[i] = vb[i]; }
    /* -6 -20 -42 -127 +128 + 0 = -67 */
    RES[14] = (dot_i8(a, b, 6) == -67) ? 1 : 2;           /* T14: LB co dau, mang int8 */
}
