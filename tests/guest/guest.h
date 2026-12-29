/* tests/guest/guest.h -- what a test guest has: the two ecalls the tests'
 * host answers (a7 = 1: report a0; a7 = 0: exit with a0), and memset and
 * memcpy, which the compiler may call for itself. */
#ifndef GUEST_H
#define GUEST_H

#include <stddef.h>
#include <stdint.h>

static inline void report(uint64_t v) {
    register uint64_t a0 __asm__("a0") = v;
    register uint64_t a7 __asm__("a7") = 1;
    __asm__ volatile("ecall" : "+r"(a0) : "r"(a7) : "memory");
}

static inline float fbits(uint32_t b) { union { uint32_t u; float f; } x = { b }; return x.f; }
static inline uint32_t bitsf(float f) { union { float f; uint32_t u; } x = { f }; return x.u; }

#endif
