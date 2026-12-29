/* tests/core.c -- the RV64IMF core: each instruction group, traps, the
 * budget, CSRs, windows and the two compiled guests (tests/guests.h). Every
 * program runs in all three modes (pre-decoded, plain, lockstep) and must
 * give the same registers, traps and instruction counts in each.
 * Instructions are encoded here (no assembler needed); hxci tests. */
#define HXTESTS_IMPLEMENTATION
#define HXTESTS_SUITE "core"
#include "hxtests.h"
#include "vm/vm_core64.h"
#include "guests.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

/* ---- encoding ---- */

enum { ZERO = 0, RA = 1, SP = 2, T0 = 5, T1 = 6, T2 = 7, S0 = 8, S1 = 9, A0 = 10, A1 = 11, A2 = 12, A3 = 13,
       A4 = 14, A5 = 15, A6 = 16, A7 = 17, S2 = 18, S3 = 19, S4 = 20, S5 = 21, S6 = 22, S7 = 23,
       T3 = 28, T4 = 29, T5 = 30, T6 = 31 };

static uint32_t R(uint32_t f7, uint32_t rs2, uint32_t rs1, uint32_t f3, uint32_t rd, uint32_t op) {
    return f7 << 25 | rs2 << 20 | rs1 << 15 | f3 << 12 | rd << 7 | op;
}
static uint32_t I(int32_t imm, uint32_t rs1, uint32_t f3, uint32_t rd, uint32_t op) {
    return ((uint32_t)imm & 0xFFF) << 20 | rs1 << 15 | f3 << 12 | rd << 7 | op;
}
static uint32_t S(int32_t imm, uint32_t rs2, uint32_t rs1, uint32_t f3) {
    uint32_t u = (uint32_t)imm;
    return ((u >> 5) & 0x7F) << 25 | rs2 << 20 | rs1 << 15 | f3 << 12 | (u & 0x1F) << 7 | 0x23;
}
static uint32_t B(int32_t imm, uint32_t rs2, uint32_t rs1, uint32_t f3) {
    uint32_t u = (uint32_t)imm;
    return ((u >> 12) & 1) << 31 | ((u >> 5) & 0x3F) << 25 | rs2 << 20 | rs1 << 15 | f3 << 12 |
           ((u >> 1) & 0xF) << 8 | ((u >> 11) & 1) << 7 | 0x63;
}
static uint32_t U(uint32_t imm20, uint32_t rd, uint32_t op) { return imm20 << 12 | rd << 7 | op; }
static uint32_t J(int32_t imm, uint32_t rd) {
    uint32_t u = (uint32_t)imm;
    return ((u >> 20) & 1) << 31 | ((u >> 1) & 0x3FF) << 21 | ((u >> 11) & 1) << 20 | ((u >> 12) & 0xFF) << 12 |
           rd << 7 | 0x6F;
}
static uint32_t R4(uint32_t rs3, uint32_t rs2, uint32_t rs1, uint32_t rm, uint32_t rd, uint32_t op) {
    return rs3 << 27 | rs2 << 20 | rs1 << 15 | rm << 12 | rd << 7 | op;
}

#define ADDI(rd, rs, i)   I(i, rs, 0, rd, 0x13)
#define ADD(rd, a, b)     R(0, b, a, 0, rd, 0x33)
#define ECALL             0x00000073u
#define EBREAK            0x00100073u
#define OP(f7, f3, rd, a, b)   R(f7, b, a, f3, rd, 0x33)
#define OP32(f7, f3, rd, a, b) R(f7, b, a, f3, rd, 0x3B)
#define LOAD(f3, rd, rs, i)    I(i, rs, f3, rd, 0x03)
#define FP(f7, rm, rd, a, b)   R(f7, b, a, rm, rd, 0x53)
#define CSRRS(rd, csr, rs)     I(csr, rs, 2, rd, 0x73)
#define CSRRW(rd, csr, rs)     I(csr, rs, 1, rd, 0x73)
#define RM_DYN 7

/* ---- a machine: code at 0x1000 (read, execute), data at 0x8000 (read, write) ---- */

#define CODE 0x1000u
#define DATA 0x8000u

typedef struct {
    Vm64Cpu  c;
    uint32_t code[256];
    uint8_t  data[4096];
    Vm64StepResult res;
    uint32_t steps;
} machine;

static const Vm64RunMode modes[] = { VM64_RUN_FAST, VM64_RUN_PLAIN, VM64_RUN_LOCKSTEP };
static const char *const mode_names[] = { "fast", "plain", "lockstep" };

static void setup(machine *m, Vm64RunMode mode, const uint32_t *prog, int n) {
    memset(m, 0, sizeof *m);
    memcpy(m->code, prog, (size_t)n * 4);
    vm64_init(&m->c, 7);
    m->c.mode = mode;
    HXREQUIRE_EQ_INT(vm64_map(&m->c, CODE, m->code, sizeof m->code, true, false, true), 0);
    HXREQUIRE_EQ_INT(vm64_map(&m->c, DATA, m->data, sizeof m->data, true, true, false), 1);
    m->c.pc = CODE;
    m->c.regs[SP] = DATA + sizeof m->data;
}

static void step(machine *m, uint32_t budget) { m->res = vm64_step(&m->c, budget, &m->steps); }

/* two runs agree: registers, pc, traps, counts */
static void same(const machine *a, const machine *b, const char *what) {
    int ok = !memcmp(a->c.regs, b->c.regs, sizeof a->c.regs) && !memcmp(a->c.fregs, b->c.fregs, sizeof a->c.fregs) &&
             a->c.pc == b->c.pc && a->c.trap_cause == b->c.trap_cause && a->c.trap_pc == b->c.trap_pc &&
             a->c.trap_addr == b->c.trap_addr && a->c.instructions_retired == b->c.instructions_retired &&
             a->res == b->res && a->steps == b->steps && !memcmp(a->data, b->data, sizeof a->data);
    if (!ok) hxtests_note("%s: the fast and %s runs differ", what, mode_names[b->c.mode]);
    HXCHECK(ok);
}

/* run prog in every mode, with setup_fn filling registers and memory first;
   the fast run is left in out for the checks */
typedef void (*prep_fn)(machine *m);
static machine runs[3];
static machine *run_all(const uint32_t *prog, int n, prep_fn prep, uint32_t budget, const char *what) {
    for (int k = 0; k < 3; k++) {
        setup(&runs[k], modes[k], prog, n);
        if (prep) prep(&runs[k]);
        step(&runs[k], budget);
        if (k) same(&runs[0], &runs[k], what);
        vm64_free(&runs[k].c);
    }
    return &runs[0];
}

/* ---- integers ---- */

static void prep_int(machine *m) { m->c.regs[A1] = (uint64_t)-5; m->c.regs[A2] = 3; }

HXTEST(integer_ops_and_word_forms) {
    const uint32_t p[] = {
        ADD(A3, A1, A2), OP(0x20, 0, A4, A1, A2), OP(0, 2, A5, A1, A2), OP(0, 3, A6, A1, A2),
        OP(0x20, 5, T0, A1, A2), OP(0, 5, T1, A1, A2), OP(0, 4, T2, A1, A2),
        U(0x80000, T3, 0x37),                       /* lui: sign-extended */
        I(-1, T3, 0, T4, 0x1B),                     /* addiw: 0x80000000 - 1 = 0x7FFFFFFF */
        OP32(0, 0, T5, A2, A2),                     /* addw */
        ADDI(S0, ZERO, 1), I(31, S0, 1, S0, 0x1B),  /* slliw 31: negative */
        I(0x400 | 4, S0, 5, S1, 0x1B),              /* sraiw */
        I(4, S0, 5, S2, 0x1B),                      /* srliw */
        U(1, S3, 0x17),                             /* auipc */
        I(0x400 | 63, A1, 5, S4, 0x13),             /* srai 63 */
        I(60, A2, 1, S5, 0x13),                     /* slli 60 */
        I(-1, A1, 3, S6, 0x13),                     /* sltiu -1: -5 < max */
        ECALL,
    };
    machine *m = run_all(p, (int)(sizeof p / 4), prep_int, 1000, "integers");
    uint64_t *r = m->c.regs;
    HXCHECK_EQ_INT(m->res, VM64_STEP_ECALL);
    HXCHECK_EQ_UINT(r[A3], (uint64_t)-2);
    HXCHECK_EQ_UINT(r[A4], (uint64_t)-8);
    HXCHECK_EQ_UINT(r[A5], 1);
    HXCHECK_EQ_UINT(r[A6], 0);
    HXCHECK_EQ_UINT(r[T0], (uint64_t)-1);
    HXCHECK_EQ_UINT(r[T1], 0x1FFFFFFFFFFFFFFFull);
    HXCHECK_EQ_UINT(r[T2], (uint64_t)-5 ^ 3);
    HXCHECK_EQ_UINT(r[T3], 0xFFFFFFFF80000000ull);
    HXCHECK_EQ_UINT(r[T4], 0x7FFFFFFFull);
    HXCHECK_EQ_UINT(r[T5], 6);
    HXCHECK_EQ_UINT(r[S0], 0xFFFFFFFF80000000ull);
    HXCHECK_EQ_UINT(r[S1], 0xFFFFFFFFF8000000ull);
    HXCHECK_EQ_UINT(r[S2], 0x08000000ull);
    HXCHECK_EQ_UINT(r[S3], CODE + 14 * 4 + 0x1000);
    HXCHECK_EQ_UINT(r[S4], (uint64_t)-1);
    HXCHECK_EQ_UINT(r[S5], 3ull << 60);
    HXCHECK_EQ_UINT(r[S6], 1);
    HXCHECK_EQ_UINT(r[ZERO], 0);
    HXCHECK_EQ_UINT(m->c.pc, CODE + sizeof p);           /* past the ecall */
    HXCHECK_EQ_UINT(m->c.instructions_retired, sizeof p / 4 - 1);   /* the ecall isn't retired */
}

static void prep_m(machine *m) {
    m->c.regs[A1] = (uint64_t)-7; m->c.regs[A2] = 2; m->c.regs[A3] = 0;
    m->c.regs[A4] = 0x8000000000000000ull; m->c.regs[A5] = (uint64_t)-1;
}

HXTEST(multiply_divide_and_their_edge_cases) {
    const uint32_t p[] = {
        OP(1, 0, T0, A1, A2), OP(1, 1, T1, A4, A4), OP(1, 3, T2, A5, A5), OP(1, 2, T3, A1, A5),
        OP(1, 4, T4, A1, A2), OP(1, 6, T5, A1, A2),
        OP(1, 4, T6, A1, A3), OP(1, 6, S0, A1, A3),           /* by zero */
        OP(1, 4, S1, A4, A5), OP(1, 6, S2, A4, A5),           /* overflow */
        OP(1, 5, S3, A1, A3), OP(1, 7, S4, A1, A3),           /* unsigned by zero */
        OP32(1, 4, S5, A1, A2), OP32(1, 7, S6, A1, A2), OP32(1, 0, S7, A1, A1),
        ECALL,
    };
    machine *m = run_all(p, (int)(sizeof p / 4), prep_m, 1000, "M");
    uint64_t *r = m->c.regs;
    HXCHECK_EQ_UINT(r[T0], (uint64_t)-14);
    HXCHECK_EQ_UINT(r[T1], 0x4000000000000000ull);
    HXCHECK_EQ_UINT(r[T2], 0xFFFFFFFFFFFFFFFEull);
    HXCHECK_EQ_UINT(r[T3], (uint64_t)-7);
    HXCHECK_EQ_UINT(r[T4], (uint64_t)-3);
    HXCHECK_EQ_UINT(r[T5], (uint64_t)-1);
    HXCHECK_EQ_UINT(r[T6], (uint64_t)-1);
    HXCHECK_EQ_UINT(r[S0], (uint64_t)-7);
    HXCHECK_EQ_UINT(r[S1], 0x8000000000000000ull);
    HXCHECK_EQ_UINT(r[S2], 0);
    HXCHECK_EQ_UINT(r[S3], (uint64_t)-1);
    HXCHECK_EQ_UINT(r[S4], (uint64_t)-7);
    HXCHECK_EQ_UINT(r[S5], (uint64_t)-3);
    HXCHECK_EQ_UINT(r[S6], 1);                            /* 0xFFFFFFF9 % 2 */
    HXCHECK_EQ_UINT(r[S7], 49);
}

/* ---- memory ---- */

static void prep_mem(machine *m) { m->c.regs[A0] = DATA; m->c.regs[A1] = 0x0123456789ABCDEFull; }

HXTEST(loads_and_stores_extend_as_they_should) {
    const uint32_t p[] = {
        ADDI(T0, ZERO, -2), S(0, T0, A0, 0), LOAD(0, T1, A0, 0), LOAD(4, T2, A0, 0),
        ADDI(T3, ZERO, -1), S(4, T3, A0, 2), LOAD(6, T4, A0, 4), LOAD(2, T5, A0, 4),
        S(8, T0, A0, 1), LOAD(1, T6, A0, 8), LOAD(5, S0, A0, 8),
        S(16, A1, A0, 3), LOAD(3, S1, A0, 16),
        S(-8, A1, SP, 3), LOAD(3, S2, SP, -8),               /* negative offsets */
        ECALL,
    };
    machine *m = run_all(p, (int)(sizeof p / 4), prep_mem, 1000, "memory");
    uint64_t *r = m->c.regs;
    HXCHECK_EQ_UINT(r[T1], (uint64_t)-2);
    HXCHECK_EQ_UINT(r[T2], 0xFE);
    HXCHECK_EQ_UINT(r[T4], 0xFFFFFFFFull);
    HXCHECK_EQ_UINT(r[T5], (uint64_t)-1);
    HXCHECK_EQ_UINT(r[T6], (uint64_t)-2);
    HXCHECK_EQ_UINT(r[S0], 0xFFFE);
    HXCHECK_EQ_UINT(r[S1], 0x0123456789ABCDEFull);
    HXCHECK_EQ_UINT(r[S2], 0x0123456789ABCDEFull);
    HXCHECK_EQ_UINT(m->data[16], 0xEF);                   /* little-endian */
    HXCHECK_EQ_UINT(m->data[23], 0x01);
    HXCHECK_EQ_UINT(m->data[4088], 0xEF);
}

/* ---- control flow ---- */

HXTEST(branches_jumps_and_links) {
    const uint32_t p[] = {
        /*  0 */ ADDI(T0, ZERO, 0),
        /*  1 */ ADDI(T1, ZERO, 10),
        /*  2 */ ADDI(T0, T0, 1),
        /*  3 */ B(-4, T1, T0, 1),              /* bne: back to 2 */
        /*  4 */ J(8, RA),                      /* jal over 5 */
        /*  5 */ ADDI(T2, ZERO, 99),
        /*  6 */ ADDI(T3, ZERO, 7),
        /*  7 */ U(0, T4, 0x17),                /* auipc */
        /*  8 */ I(12, T4, 0, T5, 0x67),        /* jalr to 10 */
        /*  9 */ ADDI(T6, ZERO, 1),
        /* 10 */ B(8, T1, T0, 5),               /* bge taken: to 12 */
        /* 11 */ ADDI(S1, ZERO, 1),
        /* 12 */ ADDI(S0, ZERO, -1),
        /* 13 */ B(8, ZERO, S0, 6),             /* bltu max < 0: not taken */
        /* 14 */ ADDI(S2, ZERO, 5),
        /* 15 */ ECALL,
    };
    machine *m = run_all(p, (int)(sizeof p / 4), NULL, 1000, "control flow");
    uint64_t *r = m->c.regs;
    HXCHECK_EQ_INT(m->res, VM64_STEP_ECALL);
    HXCHECK_EQ_UINT(r[T0], 10);
    HXCHECK_EQ_UINT(r[T2], 0);
    HXCHECK_EQ_UINT(r[T3], 7);
    HXCHECK_EQ_UINT(r[RA], CODE + 5 * 4);
    HXCHECK_EQ_UINT(r[T5], CODE + 9 * 4);
    HXCHECK_EQ_UINT(r[T6], 0);
    HXCHECK_EQ_UINT(r[S1], 0);
    HXCHECK_EQ_UINT(r[S2], 5);
    HXCHECK_EQ_UINT(m->c.instructions_retired, 30);
    HXCHECK_EQ_UINT(m->steps, 30);
    HXCHECK_EQ_UINT(m->c.pc, CODE + 16 * 4);
    HXCHECK_EQ_UINT(m->c.ecall_count, 1);
    HXCHECK_EQ_UINT(m->c.trap_count, 0);
}

/* ---- traps ---- */

static uint64_t trap_a0;
static void prep_trap(machine *m) { m->c.regs[A0] = trap_a0; }

static machine *trap_run(uint32_t insn, uint64_t a0, const char *what) {
    const uint32_t p[] = { ADDI(T0, ZERO, 1), insn, ADDI(T1, ZERO, 1), ECALL };
    trap_a0 = a0;
    machine *m = run_all(p, 4, prep_trap, 1000, what);
    HXCHECK_EQ_INT(m->res, VM64_STEP_TRAPPED);
    HXCHECK_EQ_UINT(m->c.trap_count, 1);
    HXCHECK_EQ_UINT(m->c.regs[T1], 0);                    /* nothing after the trap ran */
    return m;
}

HXTEST(traps_leave_the_pc_on_the_instruction) {
    machine *m = trap_run(EBREAK, 0, "ebreak");
    HXCHECK_EQ_INT(m->c.trap_cause, VM64_TRAP_BREAKPOINT);
    HXCHECK_EQ_UINT(m->c.pc, CODE + 4);
    HXCHECK_EQ_UINT(m->c.trap_pc, CODE + 4);
    HXCHECK_EQ_UINT(m->c.instructions_retired, 1);

    m = trap_run(LOAD(2, T2, A0, 0), DATA + 1, "misaligned load");
    HXCHECK_EQ_INT(m->c.trap_cause, VM64_TRAP_LOAD_MISALIGNED);
    HXCHECK_EQ_UINT(m->c.trap_addr, DATA + 1);
    HXCHECK_EQ_UINT(m->c.pc, CODE + 4);

    m = trap_run(S(0, T0, A0, 2), CODE, "store to code");
    HXCHECK_EQ_INT(m->c.trap_cause, VM64_TRAP_STORE_FAULT);
    HXCHECK_EQ_UINT(m->c.trap_addr, CODE);

    m = trap_run(S(2, T0, A0, 2), DATA, "misaligned store");
    HXCHECK_EQ_INT(m->c.trap_cause, VM64_TRAP_STORE_MISALIGNED);

    m = trap_run(LOAD(3, T2, A0, 0), 0x40000, "load from nowhere");
    HXCHECK_EQ_INT(m->c.trap_cause, VM64_TRAP_LOAD_FAULT);
    HXCHECK_EQ_UINT(m->c.trap_addr, 0x40000);

    m = trap_run(0xFFFFFFFFu, 0, "illegal");
    HXCHECK_EQ_INT(m->c.trap_cause, VM64_TRAP_ILLEGAL);
    HXCHECK_EQ_UINT(m->c.trap_insn, 0xFFFFFFFFu);

    m = trap_run(R(0x01, 0, 0, 0, 1, 0x53), 0, "double-precision add (no D)");
    HXCHECK_EQ_INT(m->c.trap_cause, VM64_TRAP_ILLEGAL);

    /* a jump to a misaligned target traps with rd unwritten */
    m = trap_run(I(0, A0, 0, RA, 0x67), CODE + 2, "misaligned jump");
    HXCHECK_EQ_INT(m->c.trap_cause, VM64_TRAP_FETCH_MISALIGNED);
    HXCHECK_EQ_UINT(m->c.regs[RA], 0);

    /* a jump out of every window: the fetch there traps */
    m = trap_run(I(0, A0, 0, RA, 0x67), 0x40000, "fetch from nowhere");
    HXCHECK_EQ_INT(m->c.trap_cause, VM64_TRAP_FETCH_FAULT);
    HXCHECK_EQ_UINT(m->c.pc, 0x40000);

    /* data isn't executable */
    m = trap_run(I(0, A0, 0, RA, 0x67), DATA, "fetch from data");
    HXCHECK_EQ_INT(m->c.trap_cause, VM64_TRAP_FETCH_FAULT);
}

/* ---- the budget and halting ---- */

HXTEST(budget_counts_and_resumes) {
    const uint32_t p[] = { ADDI(T0, T0, 1), J(-4, ZERO) };
    for (int k = 0; k < 3; k++) {
        machine *m = &runs[k];
        setup(m, modes[k], p, 2);
        step(m, 5);
        HXCHECK_EQ_INT(m->res, VM64_STEP_QUANTUM_EXPIRED);
        HXCHECK_EQ_UINT(m->steps, 5);
        step(m, 7);
        HXCHECK_EQ_UINT(m->steps, 7);
        HXCHECK_EQ_UINT(m->c.instructions_retired, 12);
        HXCHECK_EQ_UINT(m->c.regs[T0], 6);
        step(m, 0);
        HXCHECK_EQ_INT(m->res, VM64_STEP_QUANTUM_EXPIRED);
        HXCHECK_EQ_UINT(m->steps, 0);
        m->c.halted = true;
        step(m, 10);
        HXCHECK_EQ_INT(m->res, VM64_STEP_HALTED);
        HXCHECK_EQ_UINT(m->c.instructions_retired, 12);
        vm64_reset(&m->c);                                /* the same program again */
        m->c.pc = CODE;
        step(m, 3);
        HXCHECK_EQ_UINT(m->c.regs[T0], 2);
        vm64_free(&m->c);
    }
}

/* ---- floats ---- */

static void prep_f(machine *m) {
    uint32_t *f = m->c.fregs;
    f[1] = 0x3FC00000; f[2] = 0x40100000; f[3] = 0; f[4] = 0xFF800000; f[5] = 0x7FC12345;
    f[6] = 0x40200000; f[7] = 0xC02CCCCD; f[8] = 0x501502F9;
    m->c.regs[A1] = (uint64_t)-3;
}

HXTEST(floats_round_saturate_and_canonicalise) {
    const uint32_t p[] = {
        FP(0x00, RM_DYN, 10, 1, 2),            /* 1.5 + 2.25 */
        FP(0x08, RM_DYN, 11, 1, 2),            /* 1.5 * 2.25 */
        FP(0x0C, RM_DYN, 12, 3, 3),            /* 0 / 0 */
        FP(0x0C, RM_DYN, 13, 1, 3),            /* 1.5 / 0 */
        FP(0x2C, RM_DYN, 14, 2, 0),            /* sqrt 2.25 */
        FP(0x00, RM_DYN, 15, 5, 1),            /* NaN with a payload + 1.5 */
        FP(0x60, 0, T0, 6, 0),                 /* fcvt.w.s 2.5, RNE */
        FP(0x60, 1, T1, 7, 0),                 /* fcvt.w.s -2.7, RTZ */
        FP(0x60, 1, T2, 8, 0),                 /* fcvt.w.s 1e10: saturates */
        FP(0x60, 1, T3, 5, 0),                 /* fcvt.w.s NaN */
        FP(0x60, 1, T4, 7, 1),                 /* fcvt.wu.s -2.7: 0 */
        FP(0x70, 1, T5, 4, 0),                 /* fclass -inf */
        FP(0x14, 0, 16, 5, 1),                 /* fmin NaN, 1.5 */
        FP(0x50, 2, T6, 5, 5),                 /* feq NaN, NaN */
        FP(0x50, 1, S0, 1, 2),                 /* flt 1.5 < 2.25 */
        FP(0x70, 0, S1, 4, 0),                 /* fmv.x.w -inf: sign-extended */
        FP(0x68, RM_DYN, 17, A1, 0),           /* fcvt.s.w -3 */
        R4(1, 2, 1, RM_DYN, 18, 0x43),         /* fmadd 1.5 * 2.25 + 1.5 */
        FP(0x10, 1, 19, 1, 1),                 /* fsgnjn */
        FP(0x60, 1, S2, 7, 2),                 /* fcvt.l.s -2.7, RTZ: 64-bit */
        FP(0x78, 0, 20, A1, 0),                /* fmv.w.x */
        ECALL,
    };
    machine *m = run_all(p, (int)(sizeof p / 4), prep_f, 1000, "floats");
    uint32_t *f = m->c.fregs;
    uint64_t *r = m->c.regs;
    HXCHECK_EQ_UINT(f[10], 0x40700000);
    HXCHECK_EQ_UINT(f[11], 0x40580000);
    HXCHECK_EQ_UINT(f[12], 0x7FC00000);
    HXCHECK_EQ_UINT(f[13], 0x7F800000);
    HXCHECK_EQ_UINT(f[14], 0x3FC00000);
    HXCHECK_EQ_UINT(f[15], 0x7FC00000);                   /* the canonical NaN, not the payload */
    HXCHECK_EQ_UINT(r[T0], 2);
    HXCHECK_EQ_UINT(r[T1], (uint64_t)-2);
    HXCHECK_EQ_UINT(r[T2], 0x7FFFFFFF);
    HXCHECK_EQ_UINT(r[T3], 0x7FFFFFFF);
    HXCHECK_EQ_UINT(r[T4], 0);
    HXCHECK_EQ_UINT(r[T5], 1);
    HXCHECK_EQ_UINT(f[16], 0x3FC00000);
    HXCHECK_EQ_UINT(r[T6], 0);
    HXCHECK_EQ_UINT(r[S0], 1);
    HXCHECK_EQ_UINT(r[S1], 0xFFFFFFFFFF800000ull);
    HXCHECK_EQ_UINT(f[17], 0xC0400000);
    HXCHECK_EQ_UINT(f[18], 0x409C0000);
    HXCHECK_EQ_UINT(f[19], 0xBFC00000);
    HXCHECK_EQ_UINT(r[S2], (uint64_t)-2);
    HXCHECK_EQ_UINT(f[20], 0xFFFFFFFD);
}

/* ---- CSRs ---- */

static void prep_csr(machine *m) { m->c.regs[T2] = 0x2A; }

HXTEST(csrs_count_identify_and_store) {
    const uint32_t p[] = {
        ADDI(A0, ZERO, 1), ADDI(A0, A0, 1), ADDI(A0, A0, 1),
        CSRRS(T0, 0xC02, ZERO),                /* instret: three before it */
        CSRRS(T1, 0xF14, ZERO),                /* mhartid */
        CSRRW(ZERO, 0x003, T2),                /* fcsr = 0x2A */
        CSRRS(T3, 0x002, ZERO),                /* frm */
        CSRRS(T4, 0x001, ZERO),                /* fflags */
        CSRRS(T5, 0x7C0, ZERO),                /* unknown: 0 */
        ECALL,
    };
    machine *m = run_all(p, (int)(sizeof p / 4), prep_csr, 1000, "CSRs");
    HXCHECK_EQ_UINT(m->c.regs[T0], 3);
    HXCHECK_EQ_UINT(m->c.regs[T1], 7);
    HXCHECK_EQ_UINT(m->c.regs[T3], 1);
    HXCHECK_EQ_UINT(m->c.regs[T4], 0x0A);
    HXCHECK_EQ_UINT(m->c.regs[T5], 0);
}

/* ---- windows ---- */

HXTEST(windows_map_translate_and_overlap) {
    static uint8_t a[64], b[64];
    Vm64Cpu c;
    vm64_init(&c, 0);
    HXCHECK_EQ_INT(vm64_map(&c, 0x100, a, 0, true, true, false), -1);    /* empty */
    HXCHECK_EQ_INT(vm64_map(&c, 0x100, a, sizeof a, true, false, false), 0);
    HXCHECK(vm64_translate_read(&c, 0x100, 8) == a);
    HXCHECK(vm64_translate_read(&c, 0x13C, 4) == a + 0x3C);
    HXCHECK(vm64_translate_read(&c, 0x13C, 8) == NULL);                   /* past the end */
    HXCHECK_EQ_INT(c.trap_cause, VM64_TRAP_LOAD_FAULT);
    HXCHECK(vm64_translate_write(&c, 0x100, 1) == NULL);                  /* read-only */
    HXCHECK_EQ_INT(c.trap_cause, VM64_TRAP_STORE_FAULT);
    /* an overlapping window: the first mapped wins */
    HXCHECK_EQ_INT(vm64_map(&c, 0x120, b, sizeof b, true, true, false), 1);
    HXCHECK(c.overlap);
    HXCHECK(vm64_translate_read(&c, 0x120, 4) == a + 0x20);
    HXCHECK(vm64_translate_write(&c, 0x150, 4) == b + 0x30);
    for (int i = 2; i < VM64_WINDOWS; i++) HXCHECK_EQ_INT(vm64_map(&c, 0x1000u * (uint64_t)i, a, 16, true, false, false), i);
    HXCHECK_EQ_INT(vm64_map(&c, 0x9000, a, 16, true, false, false), -1);  /* full */
    vm64_free(&c);
}

/* a window may sit at the top of the address space with no overflow */
HXTEST(window_at_the_top_of_the_address_space) {
    static uint8_t top[16];
    Vm64Cpu c;
    vm64_init(&c, 0);
    HXREQUIRE_EQ_INT(vm64_map(&c, 0xFFFFFFFFFFFFFFF0ull, top, sizeof top, true, true, false), 0);
    HXCHECK(vm64_translate_write(&c, 0xFFFFFFFFFFFFFFF8ull, 8) == top + 8);
    HXCHECK(vm64_translate_read(&c, 0xFFFFFFFFFFFFFFFCull, 8) == NULL);  /* would wrap */
    HXCHECK(vm64_translate_read(&c, 0, 1) == NULL);
    vm64_free(&c);
}

/* code that changes runs the new bytes after vm64_flush */
HXTEST(flush_after_code_changes) {
    const uint32_t p[] = { ADDI(A0, ZERO, 1), ECALL };
    for (int k = 0; k < 3; k++) {
        machine *m = &runs[k];
        setup(m, modes[k], p, 2);
        step(m, 100);
        HXCHECK_EQ_UINT(m->c.regs[A0], 1);
        m->code[0] = ADDI(A0, ZERO, 2);
        vm64_flush(&m->c);
        vm64_reset(&m->c);
        m->c.pc = CODE;
        step(m, 100);
        HXCHECK_EQ_UINT(m->c.regs[A0], 2);
        vm64_free(&m->c);
    }
}

/* ---- compiled guests (tests/guest/, built by clang for rv64imf) ---- */

typedef struct { uint64_t v[16]; int n; int64_t exit; uint64_t retired; } guest_out;

static guest_out run_guest(const unsigned char *code, size_t code_len, const unsigned char *data, size_t data_len,
                           Vm64RunMode mode) {
    static uint8_t cbuf[65536], dbuf[65536];
    guest_out o = { 0 };
    memset(cbuf, 0, sizeof cbuf);
    memset(dbuf, 0, sizeof dbuf);
    memcpy(cbuf, code, code_len);
    memcpy(dbuf, data, data_len);
    Vm64Cpu c;
    vm64_init(&c, 1);
    c.mode = mode;
    vm64_map(&c, 0x10000, cbuf, sizeof cbuf, true, false, true);
    vm64_map(&c, 0x20000, dbuf, sizeof dbuf, true, true, false);
    c.pc = 0x10000;
    c.regs[SP] = 0x20000 + sizeof dbuf;
    for (;;) {
        Vm64StepResult r = vm64_step(&c, 1000, NULL);
        if (r == VM64_STEP_QUANTUM_EXPIRED) continue;
        if (r != VM64_STEP_ECALL) { hxtests_note("trap %d at 0x%llx", c.trap_cause, (unsigned long long)c.trap_pc); break; }
        if (c.regs[A7] == 0) { o.exit = (int64_t)c.regs[A0]; break; }
        if (o.n < 16) o.v[o.n++] = c.regs[A0];
    }
    o.retired = c.instructions_retired;
    vm64_free(&c);
    return o;
}

static uint64_t fib(unsigned n) { return n < 2 ? n : fib(n - 1) + fib(n - 2); }

HXTEST(compiled_sort_and_integers) {
    /* what tests/guest/sort.c computes, here */
    uint64_t a[64], x = 12345, sum = 0, check = 0;
    for (int i = 0; i < 64; i++) { x = x * 6364136223846793005ull + 1442695040888963407ull; a[i] = x >> 33; }
    for (int i = 1; i < 64; i++) {
        uint64_t v = a[i];
        int j = i - 1;
        while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
        a[j + 1] = v;
    }
    for (int i = 0; i < 64; i++) { sum += a[i]; check = check * 31 + a[i]; }
    guest_out o[3];
    for (int k = 0; k < 3; k++) {
        o[k] = run_guest(guest_sort_code, sizeof guest_sort_code, guest_sort_data, guest_sort_data_len, modes[k]);
        HXCHECK_EQ_INT(o[k].n, 6);
        HXCHECK_EQ_UINT(o[k].v[0], 1);
        HXCHECK_EQ_UINT(o[k].v[1], sum);
        HXCHECK_EQ_UINT(o[k].v[2], check);
        HXCHECK_EQ_UINT(o[k].v[3], fib(20));
        HXCHECK_EQ_UINT(o[k].v[4], (uint64_t)-3);
        HXCHECK_EQ_UINT(o[k].v[5], (uint64_t)-1);
        HXCHECK_EQ_INT(o[k].exit, 42);
        if (k) HXCHECK_EQ_UINT(o[k].retired, o[0].retired);
    }
    hxtests_note("sort.c: %llu instructions", (unsigned long long)o[0].retired);
}

static uint32_t bits(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }

HXTEST(compiled_floats) {
    float x = 2.0f;
    for (int i = 0; i < 20; i++) x = 0.5f * (x + 2.0f / x);
    float dot = 0.0f;
    for (int i = 0; i < 8; i++) dot = fmaf((float)i * 0.5f, 1.0f / (float)(i + 1), dot);
    guest_out o[3];
    for (int k = 0; k < 3; k++) {
        o[k] = run_guest(guest_floats_code, sizeof guest_floats_code, guest_floats_data, guest_floats_data_len, modes[k]);
        HXCHECK_EQ_INT(o[k].n, 6);
        HXCHECK_EQ_UINT(o[k].v[0], bits(x));
        HXCHECK_EQ_UINT(o[k].v[1], bits(sqrtf(2.0f)));
        HXCHECK_EQ_UINT(o[k].v[2], bits(dot));
        HXCHECK_EQ_UINT(o[k].v[3], (uint64_t)-2);
        HXCHECK_EQ_UINT(o[k].v[4], bits((float)-123456789));
        HXCHECK_EQ_UINT(o[k].v[5], 0x7FC00000);
        HXCHECK_EQ_INT(o[k].exit, 0);
        if (k) HXCHECK_EQ_UINT(o[k].retired, o[0].retired);
    }
}

HXTESTS_MAIN()
