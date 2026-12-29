/* tests/guest/floats.c -- single-precision floats: Newton's square root
 * against fsqrt, a dot product with fused multiply-adds, conversions both
 * ways, and NaN, as their bits. */
#include "guest.h"

static float newton_sqrt(float v) {
    float x = v > 1.0f ? v : 1.0f;
    for (int i = 0; i < 20; i++) x = 0.5f * (x + v / x);
    return x;
}

static volatile float zero = 0.0f;      /* so the compiler can't fold the NaN */

int main(void) {
    report(bitsf(newton_sqrt(2.0f)));
    report(bitsf(__builtin_sqrtf(2.0f)));
    float xs[8], ys[8], dot = 0.0f;
    for (int i = 0; i < 8; i++) { xs[i] = (float)i * 0.5f; ys[i] = 1.0f / (float)(i + 1); }
    for (int i = 0; i < 8; i++) dot = __builtin_fmaf(xs[i], ys[i], dot);
    report(bitsf(dot));
    report((uint64_t)(int64_t)(int)(-2.75f * (float)(1 + (int)zero)));   /* truncates: -2 */
    report(bitsf((float)(int64_t)-123456789));
    report(bitsf(zero / zero));                                          /* the canonical NaN */
    return 0;
}
