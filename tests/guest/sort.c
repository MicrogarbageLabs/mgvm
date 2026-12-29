/* tests/guest/sort.c -- integers: an insertion sort of 64 numbers from an
 * LCG, then their sum, a checksum of the order, and a recursive fib. */
#include "guest.h"

static uint64_t a[64];

static uint64_t fib(unsigned n) { return n < 2 ? n : fib(n - 1) + fib(n - 2); }

int main(void) {
    uint64_t x = 12345;
    for (int i = 0; i < 64; i++) { x = x * 6364136223846793005ull + 1442695040888963407ull; a[i] = x >> 33; }
    for (int i = 1; i < 64; i++) {
        uint64_t v = a[i];
        int j = i - 1;
        while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
        a[j + 1] = v;
    }
    uint64_t sum = 0, check = 0;
    int sorted = 1;
    for (int i = 0; i < 64; i++) {
        sum += a[i];
        check = check * 31 + a[i];
        if (i && a[i - 1] > a[i]) sorted = 0;
    }
    report(sorted);
    report(sum);
    report(check);
    report(fib(20));
    int64_t s = -7;
    report((uint64_t)(s / 2));          /* division rounds toward zero: -3 */
    report((uint64_t)(s % 2));          /* -1 */
    return 42;
}
