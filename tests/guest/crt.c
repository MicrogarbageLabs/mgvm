/* tests/guest/crt.c -- the start of every test guest: the host sets sp and
 * jumps to _start, which runs main and exits with its value. */
#include "guest.h"

int main(void);

void *memset(void *d, int c, size_t n) {
    unsigned char *p = d;
    while (n--) *p++ = (unsigned char)c;
    return d;
}

void *memcpy(void *d, const void *s, size_t n) {
    unsigned char *p = d;
    const unsigned char *q = s;
    while (n--) *p++ = *q++;
    return d;
}

__attribute__((section(".text.start"), noreturn)) void _start(void) {
    register uint64_t a0 __asm__("a0") = (uint64_t)(int64_t)main();
    register uint64_t a7 __asm__("a7") = 0;
    for (;;) __asm__ volatile("ecall" : "+r"(a0) : "r"(a7));
}
