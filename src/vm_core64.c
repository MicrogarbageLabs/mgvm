/* ============================================================
 *  vm_core64.c — RV64IMF interpreter over host-mapped windows.
 *  See vm/vm_core64.h for the model. Public domain (CC0).
 * ============================================================ */

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "vm/vm_core64.h"

/* Hot helpers inlined where the compiler takes the hint. */
#if defined(__GNUC__)
#define VM64_INLINE inline __attribute__((always_inline))
#else
#define VM64_INLINE inline
#endif

/* ============================================================
 *  Small helpers
 * ============================================================ */

static int64_t sx32(uint32_t v) { return (int64_t)(int32_t)v; }

static void wr(Vm64Cpu *c, uint32_t rd, uint64_t v) {
    if (rd != 0) c->regs[rd] = v;
}

static float f_of(uint32_t bits) {
    float f;
    memcpy(&f, &bits, 4);
    return f;
}

static uint32_t bits_of(float f) {
    uint32_t b;
    memcpy(&b, &f, 4);
    return b;
}

#define F32_CANON_NAN 0x7FC00000u

static float frd(const Vm64Cpu *c, uint32_t i) { return f_of(c->fregs[i]); }
static void  fwr(Vm64Cpu *c, uint32_t i, float f) { c->fregs[i] = bits_of(f); }

/* An arithmetic result: a NaN is written as the canonical NaN, as
 * RISC-V specifies. (Which NaN payload a host passes through depends
 * on operand order, which a compiler may choose; this way it cannot
 * show.) */
static void fwr_arith(Vm64Cpu *c, uint32_t i, float f) {
    c->fregs[i] = isnan(f) ? F32_CANON_NAN : bits_of(f);
}

/* ============================================================
 *  Window translation
 * ============================================================ */

static uint8_t *xlat(Vm64Cpu *c, uint64_t addr, uint64_t size, int need_w,
                     int need_x) {
    int i;
    for (i = 0; i < c->n_win; i++) {
        const Vm64Window *w = &c->win[i];
        if (w->len == 0) continue;
        if (addr < w->guest) continue;
        if (addr - w->guest + size > w->len) continue;
        if (need_x) {
            if (!w->x) continue;
        } else if (need_w) {
            if (!w->w) continue;
        } else {
            if (!w->r) continue;
        }
        return w->host + (addr - w->guest);
    }
    return NULL;
}

/* A data access's host bytes: the window the last access used first,
 * when windows do not overlap (any window covering it is then the
 * only one, so the answer is xlat's), else xlat. */
static VM64_INLINE uint8_t *xlat_data(Vm64Cpu *c, uint64_t addr,
                                      uint64_t size, int need_w) {
    int i;
    if (!c->overlap && c->dwin >= 0) {
        const Vm64Window *w = &c->win[c->dwin];
        if (!(addr < w->guest) && !(addr - w->guest + size > w->len) &&
            (need_w ? w->w : w->r))
            return w->host + (addr - w->guest);
    }
    for (i = 0; i < c->n_win; i++) {
        const Vm64Window *w = &c->win[i];
        if (w->len == 0 || addr < w->guest || addr - w->guest + size > w->len)
            continue;
        if (need_w ? !w->w : !w->r) continue;
        c->dwin = i;
        return w->host + (addr - w->guest);
    }
    return NULL;
}

static VM64_INLINE int load_mem(Vm64Cpu *c, uint64_t addr, uint32_t size,
                                uint64_t *out) {
    const uint8_t *p;
    uint64_t v = 0;
    uint32_t i;
    if (addr & (size - 1)) {
        c->trap_cause = VM64_TRAP_LOAD_MISALIGNED;
        c->trap_addr = addr;
        return 0;
    }
    p = xlat_data(c, addr, size, 0);
    if (!p) {
        c->trap_cause = VM64_TRAP_LOAD_FAULT;
        c->trap_addr = addr;
        return 0;
    }
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    /* A little-endian host: the guest's bytes are the host's. */
    switch (size) {
    case 1: v = p[0]; break;
    case 2: { uint16_t h; memcpy(&h, p, 2); v = h; break; }
    case 4: { uint32_t w; memcpy(&w, p, 4); v = w; break; }
    default: memcpy(&v, p, 8); break;
    }
    (void)i;
#else
    for (i = 0; i < size; i++) v |= (uint64_t)p[i] << (8 * i);
#endif
    *out = v;
    return 1;
}

static VM64_INLINE int store_mem(Vm64Cpu *c, uint64_t addr, uint32_t size,
                                 uint64_t v) {
    uint8_t *p;
    uint32_t i;
    if (addr & (size - 1)) {
        c->trap_cause = VM64_TRAP_STORE_MISALIGNED;
        c->trap_addr = addr;
        return 0;
    }
    p = xlat_data(c, addr, size, 1);
    if (!p) {
        c->trap_cause = VM64_TRAP_STORE_FAULT;
        c->trap_addr = addr;
        return 0;
    }
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    switch (size) {
    case 1: p[0] = (uint8_t)v; break;
    case 2: { uint16_t h = (uint16_t)v; memcpy(p, &h, 2); break; }
    case 4: { uint32_t w = (uint32_t)v; memcpy(p, &w, 4); break; }
    default: memcpy(p, &v, 8); break;
    }
    (void)i;
#else
    for (i = 0; i < size; i++) p[i] = (uint8_t)(v >> (8 * i));
#endif
    return 1;
}

/* ============================================================
 *  CSRs: cycle/instret, mhartid, and the fcsr trio as storage.
 * ============================================================ */

static uint64_t csr_read(Vm64Cpu *c, uint32_t csr) {
    switch (csr) {
    case 0xC00: /* cycle   */
    case 0xC02: /* instret */
        return c->instructions_retired;
    case 0xF14: /* mhartid */
        return c->vm_id;
    case 0x001: /* fflags  */
        return c->fcsr & 0x1Fu;
    case 0x002: /* frm     */
        return (c->fcsr >> 5) & 7u;
    case 0x003: /* fcsr    */
        return c->fcsr & 0xFFu;
    default:
        return 0;
    }
}

static void csr_write(Vm64Cpu *c, uint32_t csr, uint64_t v) {
    switch (csr) {
    case 0x001:
        c->fcsr = (c->fcsr & ~0x1Fu) | ((uint32_t)v & 0x1Fu);
        break;
    case 0x002:
        c->fcsr = (c->fcsr & ~0xE0u) | (((uint32_t)v & 7u) << 5);
        break;
    case 0x003:
        c->fcsr = (uint32_t)v & 0xFFu;
        break;
    default:
        break; /* ignored */
    }
}

/* ============================================================
 *  Float conversions with saturation (fflags untracked).
 *  rm: 1 = RTZ honored; everything else rides host RNE.
 * ============================================================ */

static float round_rm(float f, uint32_t rm) {
    return rm == 1 ? truncf(f) : rintf(f);
}

static int64_t cvt_f_to_i(float f, uint32_t rm, int64_t lo, int64_t hi) {
    double d;
    if (isnan(f)) return hi;
    d = (double)round_rm(f, rm);
    if (d < (double)lo) return lo;
    if (d > (double)hi) return hi;
    return (int64_t)d;
}

static uint64_t cvt_f_to_u(float f, uint32_t rm, uint64_t hi) {
    double d;
    if (isnan(f)) return hi;
    d = (double)round_rm(f, rm);
    if (d < 0.0) return 0;
    if (d > (double)hi) return hi;
    return (uint64_t)d;
}

static uint32_t fclass32(float f) {
    uint32_t b = bits_of(f);
    int sign = (b >> 31) & 1;
    uint32_t exp = (b >> 23) & 0xFF;
    uint32_t man = b & 0x7FFFFF;
    if (exp == 0xFF && man != 0)
        return (man & 0x400000) ? (1u << 9) : (1u << 8); /* qNaN : sNaN */
    if (exp == 0xFF) return sign ? (1u << 0) : (1u << 7); /* inf */
    if (exp == 0 && man == 0) return sign ? (1u << 3) : (1u << 4); /* zero */
    if (exp == 0) return sign ? (1u << 2) : (1u << 5); /* subnormal */
    return sign ? (1u << 1) : (1u << 6); /* normal */
}

/* The fused multiply-adds, by opcode. One function for both
 * interpreters, kept out of line: a compiler may fold the negations
 * (fmaf(-x, y, -z) into -fmaf(x, y, z)), which flips a NaN result's
 * sign, and might do so in one caller and not another. */
#if defined(__GNUC__)
__attribute__((noinline))
#endif
static float fused(uint32_t op, float x, float y, float z) {
    switch (op) {
    case 0x43: return fmaf(x, y, z);
    case 0x47: return fmaf(x, y, -z);
    case 0x4B: return fmaf(-x, y, z);
    default:   return fmaf(-x, y, -z);
    }
}

/* ============================================================
 *  One instruction. Returns 1 to continue, 0 to exit vm64_step
 *  (trap state says why; ECALL has already advanced the pc).
 * ============================================================ */

static int exec_one(Vm64Cpu *c) {
    const uint8_t *fp;
    uint32_t insn, op, rd, f3, rs1, rs2, f7;
    int64_t imm;
    uint64_t a, b, addr, lv;
    uint64_t next_pc;

    if (c->pc & 3) {
        c->trap_cause = VM64_TRAP_FETCH_MISALIGNED;
        c->trap_pc = c->pc;
        c->trap_addr = c->pc;
        return 0;
    }
    fp = xlat(c, c->pc, 4, 0, 1);
    if (!fp) {
        c->trap_cause = VM64_TRAP_FETCH_FAULT;
        c->trap_pc = c->pc;
        c->trap_addr = c->pc;
        return 0;
    }
    insn = (uint32_t)fp[0] | ((uint32_t)fp[1] << 8) | ((uint32_t)fp[2] << 16) |
           ((uint32_t)fp[3] << 24);

    op = insn & 0x7F;
    rd = (insn >> 7) & 31;
    f3 = (insn >> 12) & 7;
    rs1 = (insn >> 15) & 31;
    rs2 = (insn >> 20) & 31;
    f7 = insn >> 25;
    imm = (int64_t)(int32_t)insn >> 20; /* I-immediate, sign-extended */
    a = c->regs[rs1];
    b = c->regs[rs2];
    next_pc = c->pc + 4;

    switch (op) {
    case 0x37: /* LUI */
        wr(c, rd, (uint64_t)sx32(insn & 0xFFFFF000u));
        break;
    case 0x17: /* AUIPC */
        wr(c, rd, c->pc + (uint64_t)sx32(insn & 0xFFFFF000u));
        break;
    case 0x6F: { /* JAL */
        uint32_t uj = (((insn >> 31) & 1) << 20) |
                      (((insn >> 12) & 0xFF) << 12) |
                      (((insn >> 20) & 1) << 11) | (((insn >> 21) & 0x3FF) << 1);
        uint64_t tgt;
        if (uj & 0x100000u) uj |= 0xFFE00000u;
        tgt = c->pc + (uint64_t)(int64_t)(int32_t)uj;
        if (tgt & 3) {
            c->trap_cause = VM64_TRAP_FETCH_MISALIGNED;
            c->trap_pc = c->pc;
            c->trap_addr = tgt;
            return 0;
        }
        wr(c, rd, next_pc);
        next_pc = tgt;
        break;
    }
    case 0x67: { /* JALR */
        uint64_t tgt = (a + (uint64_t)imm) & ~1ULL;
        if (tgt & 3) {
            c->trap_cause = VM64_TRAP_FETCH_MISALIGNED;
            c->trap_pc = c->pc;
            c->trap_addr = tgt;
            return 0;
        }
        wr(c, rd, next_pc);
        next_pc = tgt;
        break;
    }
    case 0x63: { /* branches */
        uint32_t ub = (((insn >> 31) & 1) << 12) | (((insn >> 7) & 1) << 11) |
                      (((insn >> 25) & 0x3F) << 5) | (((insn >> 8) & 0xF) << 1);
        int64_t boff;
        int take;
        if (ub & 0x1000u) ub |= 0xFFFFE000u;
        boff = (int64_t)(int32_t)ub;
        switch (f3) {
        case 0: take = a == b; break;
        case 1: take = a != b; break;
        case 4: take = (int64_t)a < (int64_t)b; break;
        case 5: take = (int64_t)a >= (int64_t)b; break;
        case 6: take = a < b; break;
        case 7: take = a >= b; break;
        default: goto illegal;
        }
        if (take) {
            uint64_t tgt = c->pc + (uint64_t)boff;
            if (tgt & 3) {
                c->trap_cause = VM64_TRAP_FETCH_MISALIGNED;
                c->trap_pc = c->pc;
                c->trap_addr = tgt;
                return 0;
            }
            next_pc = tgt;
        }
        break;
    }
    case 0x03: /* loads */
        addr = a + (uint64_t)imm;
        switch (f3) {
        case 0: if (!load_mem(c, addr, 1, &lv)) goto memtrap;
            wr(c, rd, (uint64_t)(int64_t)(int8_t)lv); break;
        case 1: if (!load_mem(c, addr, 2, &lv)) goto memtrap;
            wr(c, rd, (uint64_t)(int64_t)(int16_t)lv); break;
        case 2: if (!load_mem(c, addr, 4, &lv)) goto memtrap;
            wr(c, rd, (uint64_t)sx32((uint32_t)lv)); break;
        case 3: if (!load_mem(c, addr, 8, &lv)) goto memtrap;
            wr(c, rd, lv); break;
        case 4: if (!load_mem(c, addr, 1, &lv)) goto memtrap;
            wr(c, rd, lv); break;
        case 5: if (!load_mem(c, addr, 2, &lv)) goto memtrap;
            wr(c, rd, lv); break;
        case 6: if (!load_mem(c, addr, 4, &lv)) goto memtrap;
            wr(c, rd, lv); break;
        default: goto illegal;
        }
        break;
    case 0x23: { /* stores */
        uint32_t us = (f7 << 5) | rd;
        int64_t simm;
        if (us & 0x800u) us |= 0xFFFFF000u;
        simm = (int64_t)(int32_t)us;
        addr = a + (uint64_t)simm;
        switch (f3) {
        case 0: if (!store_mem(c, addr, 1, b)) goto memtrap; break;
        case 1: if (!store_mem(c, addr, 2, b)) goto memtrap; break;
        case 2: if (!store_mem(c, addr, 4, b)) goto memtrap; break;
        case 3: if (!store_mem(c, addr, 8, b)) goto memtrap; break;
        default: goto illegal;
        }
        break;
    }
    case 0x13: /* OP-IMM */
        switch (f3) {
        case 0: wr(c, rd, a + (uint64_t)imm); break;
        case 2: wr(c, rd, (int64_t)a < imm ? 1 : 0); break;
        case 3: wr(c, rd, a < (uint64_t)imm ? 1 : 0); break;
        case 4: wr(c, rd, a ^ (uint64_t)imm); break;
        case 6: wr(c, rd, a | (uint64_t)imm); break;
        case 7: wr(c, rd, a & (uint64_t)imm); break;
        case 1:
            if ((insn >> 26) != 0) goto illegal;
            wr(c, rd, a << ((insn >> 20) & 63));
            break;
        case 5:
            if ((insn >> 26) == 0x00)
                wr(c, rd, a >> ((insn >> 20) & 63));
            else if ((insn >> 26) == 0x10)
                wr(c, rd, (uint64_t)((int64_t)a >> ((insn >> 20) & 63)));
            else goto illegal;
            break;
        default: goto illegal;
        }
        break;
    case 0x1B: /* OP-IMM-32 */
        switch (f3) {
        case 0: wr(c, rd, (uint64_t)sx32((uint32_t)a + (uint32_t)imm)); break;
        case 1:
            if (f7 != 0) goto illegal;
            wr(c, rd, (uint64_t)sx32((uint32_t)a << (rs2 & 31)));
            break;
        case 5:
            if (f7 == 0x00)
                wr(c, rd, (uint64_t)sx32((uint32_t)a >> (rs2 & 31)));
            else if (f7 == 0x20)
                wr(c, rd, (uint64_t)(int64_t)((int32_t)a >> (rs2 & 31)));
            else goto illegal;
            break;
        default: goto illegal;
        }
        break;
    case 0x33: /* OP */
        if (f7 == 0x01) { /* RV64M */
            switch (f3) {
            case 0: wr(c, rd, a * b); break;
            case 1: wr(c, rd, (uint64_t)(int64_t)(((__int128)(int64_t)a *
                                                   (int64_t)b) >> 64));
                break;
            case 2: wr(c, rd, (uint64_t)(int64_t)(((__int128)(int64_t)a *
                                                   (unsigned __int128)b) >> 64));
                break;
            case 3: wr(c, rd, (uint64_t)(((unsigned __int128)a *
                                          (unsigned __int128)b) >> 64));
                break;
            case 4:
                if (b == 0) wr(c, rd, (uint64_t)-1);
                else if ((int64_t)a == INT64_MIN && (int64_t)b == -1)
                    wr(c, rd, a);
                else wr(c, rd, (uint64_t)((int64_t)a / (int64_t)b));
                break;
            case 5: wr(c, rd, b == 0 ? UINT64_MAX : a / b); break;
            case 6:
                if (b == 0) wr(c, rd, a);
                else if ((int64_t)a == INT64_MIN && (int64_t)b == -1)
                    wr(c, rd, 0);
                else wr(c, rd, (uint64_t)((int64_t)a % (int64_t)b));
                break;
            case 7: wr(c, rd, b == 0 ? a : a % b); break;
            default: goto illegal;
            }
            break;
        }
        switch ((f7 << 3) | f3) {
        case 0x000: wr(c, rd, a + b); break;
        case 0x100: wr(c, rd, a - b); break;
        case 0x001: wr(c, rd, a << (b & 63)); break;
        case 0x002: wr(c, rd, (int64_t)a < (int64_t)b ? 1 : 0); break;
        case 0x003: wr(c, rd, a < b ? 1 : 0); break;
        case 0x004: wr(c, rd, a ^ b); break;
        case 0x005: wr(c, rd, a >> (b & 63)); break;
        case 0x105: wr(c, rd, (uint64_t)((int64_t)a >> (b & 63))); break;
        case 0x006: wr(c, rd, a | b); break;
        case 0x007: wr(c, rd, a & b); break;
        default: goto illegal;
        }
        break;
    case 0x3B: /* OP-32 */
        if (f7 == 0x01) { /* RV64M W */
            int32_t aw = (int32_t)a, bw = (int32_t)b;
            switch (f3) {
            case 0: wr(c, rd, (uint64_t)(int64_t)(int32_t)(aw * bw)); break;
            case 4:
                if (bw == 0) wr(c, rd, (uint64_t)-1);
                else if (aw == INT32_MIN && bw == -1)
                    wr(c, rd, (uint64_t)(int64_t)aw);
                else wr(c, rd, (uint64_t)(int64_t)(aw / bw));
                break;
            case 5: wr(c, rd, bw == 0 ? (uint64_t)-1 :
                           (uint64_t)sx32((uint32_t)a / (uint32_t)b));
                break;
            case 6:
                if (bw == 0) wr(c, rd, (uint64_t)(int64_t)aw);
                else if (aw == INT32_MIN && bw == -1) wr(c, rd, 0);
                else wr(c, rd, (uint64_t)(int64_t)(aw % bw));
                break;
            case 7: wr(c, rd, bw == 0 ? (uint64_t)(int64_t)aw :
                           (uint64_t)sx32((uint32_t)a % (uint32_t)b));
                break;
            default: goto illegal;
            }
            break;
        }
        switch ((f7 << 3) | f3) {
        case 0x000: wr(c, rd, (uint64_t)sx32((uint32_t)a + (uint32_t)b));
            break;
        case 0x100: wr(c, rd, (uint64_t)sx32((uint32_t)a - (uint32_t)b));
            break;
        case 0x001: wr(c, rd, (uint64_t)sx32((uint32_t)a << (b & 31))); break;
        case 0x005: wr(c, rd, (uint64_t)sx32((uint32_t)a >> (b & 31))); break;
        case 0x105: wr(c, rd, (uint64_t)(int64_t)((int32_t)a >> (b & 31)));
            break;
        default: goto illegal;
        }
        break;
    case 0x0F: /* FENCE / FENCE.I — nothing to order */
        break;
    case 0x73: /* SYSTEM */
        if (f3 == 0) {
            uint32_t low = insn >> 20;
            if (low == 0) { /* ECALL */
                c->pc = next_pc;
                c->trap_cause = VM64_TRAP_ECALL;
                c->trap_pc = c->pc - 4;
                return 0;
            }
            if (low == 1) { /* EBREAK */
                c->trap_cause = VM64_TRAP_BREAKPOINT;
                c->trap_pc = c->pc;
                return 0;
            }
            goto illegal;
        }
        { /* CSR ops */
            uint32_t csr = insn >> 20;
            uint64_t old = csr_read(c, csr);
            uint64_t src = (f3 & 4) ? rs1 : a; /* imm forms use rs1 field */
            switch (f3 & 3) {
            case 1: csr_write(c, csr, src); break;
            case 2: if (rs1 != 0) csr_write(c, csr, old | src); break;
            case 3: if (rs1 != 0) csr_write(c, csr, old & ~src); break;
            default: goto illegal;
            }
            wr(c, rd, old);
        }
        break;
    case 0x07: /* FLW */
        if (f3 != 2) goto illegal;
        addr = a + (uint64_t)imm;
        if (!load_mem(c, addr, 4, &lv)) goto memtrap;
        c->fregs[rd] = (uint32_t)lv;
        break;
    case 0x27: { /* FSW */
        uint32_t us = (f7 << 5) | rd;
        int64_t simm;
        if (us & 0x800u) us |= 0xFFFFF000u;
        simm = (int64_t)(int32_t)us;
        if (f3 != 2) goto illegal;
        addr = a + (uint64_t)simm;
        if (!store_mem(c, addr, 4, c->fregs[rs2])) goto memtrap;
        break;
    }
    case 0x43: case 0x47: case 0x4B: case 0x4F: { /* FMADD family */
        uint32_t rs3 = insn >> 27;
        float x = frd(c, rs1), y = frd(c, rs2), z = frd(c, rs3);
        if (((insn >> 25) & 3) != 0) goto illegal; /* .S only */
        fwr_arith(c, rd, fused(op, x, y, z));
        break;
    }
    case 0x53: { /* OP-FP, .S only */
        float x = frd(c, rs1), y = frd(c, rs2);
        switch (f7) {
        case 0x00: fwr_arith(c, rd, x + y); break;
        case 0x04: fwr_arith(c, rd, x - y); break;
        case 0x08: fwr_arith(c, rd, x * y); break;
        case 0x0C: fwr_arith(c, rd, x / y); break;
        case 0x2C:
            if (rs2 != 0) goto illegal;
            fwr_arith(c, rd, x < 0.0f ? f_of(F32_CANON_NAN) : sqrtf(x));
            break;
        case 0x10: { /* FSGNJ / N / X */
            uint32_t xa = c->fregs[rs1], xb = c->fregs[rs2], s;
            if (f3 == 0) s = xb & 0x80000000u;
            else if (f3 == 1) s = ~xb & 0x80000000u;
            else if (f3 == 2) s = (xa ^ xb) & 0x80000000u;
            else goto illegal;
            c->fregs[rd] = (xa & 0x7FFFFFFFu) | s;
            break;
        }
        case 0x14: /* FMIN / FMAX */
            if (isnan(x) && isnan(y)) fwr(c, rd, f_of(F32_CANON_NAN));
            else if (isnan(x)) fwr(c, rd, y);
            else if (isnan(y)) fwr(c, rd, x);
            else if (f3 == 0) fwr(c, rd, x < y ? x : y);
            else if (f3 == 1) fwr(c, rd, x > y ? x : y);
            else goto illegal;
            break;
        case 0x50: /* FEQ / FLT / FLE */
            if (f3 == 2) wr(c, rd, x == y ? 1 : 0);
            else if (f3 == 1) wr(c, rd, x < y ? 1 : 0);
            else if (f3 == 0) wr(c, rd, x <= y ? 1 : 0);
            else goto illegal;
            break;
        case 0x60: /* FCVT.{W,WU,L,LU}.S */
            switch (rs2) {
            case 0: wr(c, rd, (uint64_t)(int64_t)(int32_t)cvt_f_to_i(
                            x, f3, INT32_MIN, INT32_MAX));
                break;
            case 1: wr(c, rd, (uint64_t)sx32((uint32_t)cvt_f_to_u(
                            x, f3, UINT32_MAX)));
                break;
            case 2: wr(c, rd, (uint64_t)cvt_f_to_i(x, f3, INT64_MIN,
                                                   INT64_MAX));
                break;
            case 3: wr(c, rd, cvt_f_to_u(x, f3, UINT64_MAX)); break;
            default: goto illegal;
            }
            break;
        case 0x68: /* FCVT.S.{W,WU,L,LU} */
            switch (rs2) {
            case 0: fwr(c, rd, (float)(int32_t)a); break;
            case 1: fwr(c, rd, (float)(uint32_t)a); break;
            case 2: fwr(c, rd, (float)(int64_t)a); break;
            case 3: fwr(c, rd, (float)a); break;
            default: goto illegal;
            }
            break;
        case 0x70: /* FMV.X.W / FCLASS.S */
            if (rs2 != 0) goto illegal;
            if (f3 == 0) wr(c, rd, (uint64_t)sx32(c->fregs[rs1]));
            else if (f3 == 1) wr(c, rd, fclass32(x));
            else goto illegal;
            break;
        case 0x78: /* FMV.W.X */
            if (rs2 != 0 || f3 != 0) goto illegal;
            c->fregs[rd] = (uint32_t)a;
            break;
        default: goto illegal;
        }
        break;
    }
    default:
        goto illegal;
    }

    c->pc = next_pc;
    c->regs[0] = 0;
    c->instructions_retired++;
    return 1;

memtrap:
    c->trap_pc = c->pc;
    return 0;

illegal:
    c->trap_cause = VM64_TRAP_ILLEGAL;
    c->trap_pc = c->pc;
    c->trap_insn = insn;
    return 0;
}

/* ============================================================
 *  Pre-decoded code. Each instruction of an executable,
 *  non-writable window becomes a record on first use; exec_rec
 *  runs a record exactly as exec_one runs the raw instruction.
 * ============================================================ */

enum {
    H_ILLEGAL = 0, H_LUI, H_AUIPC, H_JAL, H_JALR,
    H_BEQ, H_BNE, H_BLT, H_BGE, H_BLTU, H_BGEU,
    H_LB, H_LH, H_LW, H_LD, H_LBU, H_LHU, H_LWU,
    H_SB, H_SH, H_SW, H_SD,
    H_ADDI, H_SLTI, H_SLTIU, H_XORI, H_ORI, H_ANDI,
    H_SLLI, H_SRLI, H_SRAI,
    H_ADDIW, H_SLLIW, H_SRLIW, H_SRAIW,
    H_ADD, H_SUB, H_SLL, H_SLT, H_SLTU, H_XOR, H_SRL, H_SRA, H_OR, H_AND,
    H_MUL, H_MULH, H_MULHSU, H_MULHU, H_DIV, H_DIVU, H_REM, H_REMU,
    H_ADDW, H_SUBW, H_SLLW, H_SRLW, H_SRAW,
    H_MULW, H_DIVW, H_DIVUW, H_REMW, H_REMUW,
    H_FENCE, H_ECALL, H_EBREAK, H_CSR,
    H_FLW, H_FSW, H_FMADD, H_FMSUB, H_FNMSUB, H_FNMADD,
    H_FADD, H_FSUB, H_FMUL, H_FDIV, H_FSQRT,
    H_FSGNJ, H_FSGNJN, H_FSGNJX, H_FMINMAX, H_FEQ, H_FLT, H_FLE,
    H_FCVT_W, H_FCVT_WU, H_FCVT_L, H_FCVT_LU,
    H_FCVT_S_W, H_FCVT_S_WU, H_FCVT_S_L, H_FCVT_S_LU,
    H_FMV_X_W, H_FCLASS, H_FMV_W_X,
    H_COUNT
};

/* The handler table's size: a power of two above H_COUNT; a masked
 * handler number past the last is the illegal-instruction trap. */
#define H_TABLE 128

/* One decoded instruction. */
typedef struct {
    uint8_t  h;    /* handler                                  */
    uint8_t  rd, rs1, rs2, rs3;
    uint8_t  f3;   /* funct3: rounding mode, FMIN/FMAX choice  */
    uint16_t csr;  /* CSR number                               */
    int32_t  imm;  /* the immediate, sign-extended (shifts: the
                      amount)                                  */
    uint32_t insn; /* the raw bits, for an illegal trap        */
} Vm64Rec;

struct Vm64Decoded {
    uint64_t n;      /* records: one per word of the window */
    Vm64Rec  rec[1]; /* n of them                           */
};

static void decode(uint32_t insn, Vm64Rec *r) {
    uint32_t op = insn & 0x7F, f3 = (insn >> 12) & 7, f7 = insn >> 25;
    int h = H_ILLEGAL;

    memset(r, 0, sizeof *r);
    r->insn = insn;
    r->rd = (uint8_t)((insn >> 7) & 31);
    r->rs1 = (uint8_t)((insn >> 15) & 31);
    r->rs2 = (uint8_t)((insn >> 20) & 31);
    r->rs3 = (uint8_t)(insn >> 27);
    r->f3 = (uint8_t)f3;
    r->csr = (uint16_t)(insn >> 20);
    r->imm = (int32_t)insn >> 20; /* I-immediate */
    switch (op) {
    case 0x37: h = H_LUI; r->imm = (int32_t)(insn & 0xFFFFF000u); break;
    case 0x17: h = H_AUIPC; r->imm = (int32_t)(insn & 0xFFFFF000u); break;
    case 0x6F: {
        uint32_t uj = (((insn >> 31) & 1) << 20) |
                      (((insn >> 12) & 0xFF) << 12) |
                      (((insn >> 20) & 1) << 11) | (((insn >> 21) & 0x3FF) << 1);
        if (uj & 0x100000u) uj |= 0xFFE00000u;
        h = H_JAL;
        r->imm = (int32_t)uj;
        break;
    }
    case 0x67: h = H_JALR; break;
    case 0x63: {
        static const int B[8] = {H_BEQ, H_BNE, H_ILLEGAL, H_ILLEGAL,
                                 H_BLT, H_BGE, H_BLTU, H_BGEU};
        uint32_t ub = (((insn >> 31) & 1) << 12) | (((insn >> 7) & 1) << 11) |
                      (((insn >> 25) & 0x3F) << 5) | (((insn >> 8) & 0xF) << 1);
        if (ub & 0x1000u) ub |= 0xFFFFE000u;
        h = B[f3];
        r->imm = (int32_t)ub;
        break;
    }
    case 0x03: {
        static const int L[8] = {H_LB, H_LH, H_LW, H_LD,
                                 H_LBU, H_LHU, H_LWU, H_ILLEGAL};
        h = L[f3];
        break;
    }
    case 0x23: {
        uint32_t us = (f7 << 5) | ((insn >> 7) & 31);
        if (us & 0x800u) us |= 0xFFFFF000u;
        h = f3 == 0 ? H_SB : f3 == 1 ? H_SH : f3 == 2 ? H_SW :
            f3 == 3 ? H_SD : H_ILLEGAL;
        r->imm = (int32_t)us;
        break;
    }
    case 0x13:
        switch (f3) {
        case 0: h = H_ADDI; break;
        case 2: h = H_SLTI; break;
        case 3: h = H_SLTIU; break;
        case 4: h = H_XORI; break;
        case 6: h = H_ORI; break;
        case 7: h = H_ANDI; break;
        case 1:
            if ((insn >> 26) == 0) { h = H_SLLI; r->imm = (insn >> 20) & 63; }
            break;
        default: /* 5 */
            if ((insn >> 26) == 0x00) h = H_SRLI;
            else if ((insn >> 26) == 0x10) h = H_SRAI;
            r->imm = (insn >> 20) & 63;
            break;
        }
        break;
    case 0x1B:
        if (f3 == 0) h = H_ADDIW;
        else if (f3 == 1 && f7 == 0) { h = H_SLLIW; r->imm = r->rs2 & 31; }
        else if (f3 == 5 && f7 == 0x00) { h = H_SRLIW; r->imm = r->rs2 & 31; }
        else if (f3 == 5 && f7 == 0x20) { h = H_SRAIW; r->imm = r->rs2 & 31; }
        break;
    case 0x33:
        if (f7 == 0x01) {
            static const int M[8] = {H_MUL, H_MULH, H_MULHSU, H_MULHU,
                                     H_DIV, H_DIVU, H_REM, H_REMU};
            h = M[f3];
            break;
        }
        switch ((f7 << 3) | f3) {
        case 0x000: h = H_ADD; break;
        case 0x100: h = H_SUB; break;
        case 0x001: h = H_SLL; break;
        case 0x002: h = H_SLT; break;
        case 0x003: h = H_SLTU; break;
        case 0x004: h = H_XOR; break;
        case 0x005: h = H_SRL; break;
        case 0x105: h = H_SRA; break;
        case 0x006: h = H_OR; break;
        case 0x007: h = H_AND; break;
        default: break;
        }
        break;
    case 0x3B:
        if (f7 == 0x01) {
            static const int MW[8] = {H_MULW, H_ILLEGAL, H_ILLEGAL, H_ILLEGAL,
                                      H_DIVW, H_DIVUW, H_REMW, H_REMUW};
            h = MW[f3];
            break;
        }
        switch ((f7 << 3) | f3) {
        case 0x000: h = H_ADDW; break;
        case 0x100: h = H_SUBW; break;
        case 0x001: h = H_SLLW; break;
        case 0x005: h = H_SRLW; break;
        case 0x105: h = H_SRAW; break;
        default: break;
        }
        break;
    case 0x0F: h = H_FENCE; break;
    case 0x73:
        if (f3 == 0)
            h = (insn >> 20) == 0 ? H_ECALL : (insn >> 20) == 1 ? H_EBREAK :
                                                                 H_ILLEGAL;
        else if ((f3 & 3) != 0)
            h = H_CSR;
        break;
    case 0x07: if (f3 == 2) h = H_FLW; break;
    case 0x27: {
        uint32_t us = (f7 << 5) | ((insn >> 7) & 31);
        if (us & 0x800u) us |= 0xFFFFF000u;
        r->imm = (int32_t)us;
        if (f3 == 2) h = H_FSW;
        break;
    }
    case 0x43: case 0x47: case 0x4B: case 0x4F:
        if (((insn >> 25) & 3) == 0)
            h = op == 0x43 ? H_FMADD : op == 0x47 ? H_FMSUB :
                op == 0x4B ? H_FNMSUB : H_FNMADD;
        break;
    case 0x53:
        switch (f7) {
        case 0x00: h = H_FADD; break;
        case 0x04: h = H_FSUB; break;
        case 0x08: h = H_FMUL; break;
        case 0x0C: h = H_FDIV; break;
        case 0x2C: if (r->rs2 == 0) h = H_FSQRT; break;
        case 0x10:
            h = f3 == 0 ? H_FSGNJ : f3 == 1 ? H_FSGNJN :
                f3 == 2 ? H_FSGNJX : H_ILLEGAL;
            break;
        case 0x14: h = H_FMINMAX; break; /* f3 checked as it runs */
        case 0x50:
            h = f3 == 2 ? H_FEQ : f3 == 1 ? H_FLT : f3 == 0 ? H_FLE :
                                                       H_ILLEGAL;
            break;
        case 0x60:
            h = r->rs2 == 0 ? H_FCVT_W : r->rs2 == 1 ? H_FCVT_WU :
                r->rs2 == 2 ? H_FCVT_L : r->rs2 == 3 ? H_FCVT_LU : H_ILLEGAL;
            break;
        case 0x68:
            h = r->rs2 == 0 ? H_FCVT_S_W : r->rs2 == 1 ? H_FCVT_S_WU :
                r->rs2 == 2 ? H_FCVT_S_L : r->rs2 == 3 ? H_FCVT_S_LU :
                              H_ILLEGAL;
            break;
        case 0x70:
            if (r->rs2 == 0)
                h = f3 == 0 ? H_FMV_X_W : f3 == 1 ? H_FCLASS : H_ILLEGAL;
            break;
        case 0x78:
            if (r->rs2 == 0 && f3 == 0) h = H_FMV_W_X;
            break;
        default: break;
        }
        break;
    default: break;
    }
    r->h = (uint8_t)h;
}

/* Decode a window's code, once. */
static Vm64Decoded *decoded(Vm64Cpu *c, int i) {
    const Vm64Window *w = &c->win[i];
    uint64_t n = w->len / 4, k;
    Vm64Decoded *d;

    if (c->dec[i]) return c->dec[i];
    d = malloc(sizeof *d + (n > 0 ? n - 1 : 0) * sizeof d->rec[0]);
    if (!d) return NULL;
    d->n = n;
    for (k = 0; k < n; k++) {
        const uint8_t *p = w->host + k * 4;
        decode((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
                   ((uint32_t)p[3] << 24),
               &d->rec[k]);
    }
    c->dec[i] = d;
    return d;
}

/* The window the pc runs from pre-decoded, or -1 when this
 * instruction must run plain (misaligned, no executable window, a
 * writable one, a misaligned base, overlapping windows, no memory). */
static int code_window(Vm64Cpu *c) {
    int i;
    if (c->overlap || (c->pc & 3)) return -1;
    for (i = 0; i < c->n_win; i++) {
        const Vm64Window *w = &c->win[i];
        if (w->len < 4 || c->pc < w->guest || c->pc - w->guest > w->len - 4)
            continue;
        if (!w->x || w->w || (w->guest & 3)) return -1;
        return decoded(c, i) ? i : -1;
    }
    return -1;
}

static int jump_to(Vm64Cpu *c, uint64_t tgt, uint32_t rd) {
    if (tgt & 3) {
        c->trap_cause = VM64_TRAP_FETCH_MISALIGNED;
        c->trap_pc = c->pc;
        c->trap_addr = tgt;
        return 0;
    }
    wr(c, rd, c->pc + 4);
    c->pc = tgt;
    return 1;
}

static int branch_to(Vm64Cpu *c, int take, int32_t off) {
    uint64_t tgt;
    if (!take) {
        c->pc += 4;
        return 1;
    }
    tgt = c->pc + (uint64_t)(int64_t)off;
    if (tgt & 3) {
        c->trap_cause = VM64_TRAP_FETCH_MISALIGNED;
        c->trap_pc = c->pc;
        c->trap_addr = tgt;
        return 0;
    }
    c->pc = tgt;
    return 1;
}

/* Run one record as exec_one runs the raw instruction: 1 to continue,
 * 0 to leave vm64_step (trap state says why). Handlers that jump set
 * the pc themselves; the rest fall to the common tail. */
static VM64_INLINE int exec_rec(Vm64Cpu *c, const Vm64Rec *r) {
    uint64_t a = c->regs[r->rs1], b = c->regs[r->rs2], lv;
    int64_t imm = r->imm;
    uint32_t rd = r->rd;

    switch (r->h & (H_TABLE - 1)) {
    case H_LUI: wr(c, rd, (uint64_t)imm); break;
    case H_AUIPC: wr(c, rd, c->pc + (uint64_t)imm); break;
    case H_JAL:
        if (!jump_to(c, c->pc + (uint64_t)imm, rd)) return 0;
        goto jumped;
    case H_JALR:
        if (!jump_to(c, (a + (uint64_t)imm) & ~1ULL, rd)) return 0;
        goto jumped;
    case H_BEQ: if (!branch_to(c, a == b, r->imm)) return 0; goto jumped;
    case H_BNE: if (!branch_to(c, a != b, r->imm)) return 0; goto jumped;
    case H_BLT:
        if (!branch_to(c, (int64_t)a < (int64_t)b, r->imm)) return 0;
        goto jumped;
    case H_BGE:
        if (!branch_to(c, (int64_t)a >= (int64_t)b, r->imm)) return 0;
        goto jumped;
    case H_BLTU: if (!branch_to(c, a < b, r->imm)) return 0; goto jumped;
    case H_BGEU: if (!branch_to(c, a >= b, r->imm)) return 0; goto jumped;
    case H_LB:
        if (!load_mem(c, a + (uint64_t)imm, 1, &lv)) goto memtrap;
        wr(c, rd, (uint64_t)(int64_t)(int8_t)lv); break;
    case H_LH:
        if (!load_mem(c, a + (uint64_t)imm, 2, &lv)) goto memtrap;
        wr(c, rd, (uint64_t)(int64_t)(int16_t)lv); break;
    case H_LW:
        if (!load_mem(c, a + (uint64_t)imm, 4, &lv)) goto memtrap;
        wr(c, rd, (uint64_t)sx32((uint32_t)lv)); break;
    case H_LD:
        if (!load_mem(c, a + (uint64_t)imm, 8, &lv)) goto memtrap;
        wr(c, rd, lv); break;
    case H_LBU:
        if (!load_mem(c, a + (uint64_t)imm, 1, &lv)) goto memtrap;
        wr(c, rd, lv); break;
    case H_LHU:
        if (!load_mem(c, a + (uint64_t)imm, 2, &lv)) goto memtrap;
        wr(c, rd, lv); break;
    case H_LWU:
        if (!load_mem(c, a + (uint64_t)imm, 4, &lv)) goto memtrap;
        wr(c, rd, lv); break;
    case H_SB: if (!store_mem(c, a + (uint64_t)imm, 1, b)) goto memtrap; break;
    case H_SH: if (!store_mem(c, a + (uint64_t)imm, 2, b)) goto memtrap; break;
    case H_SW: if (!store_mem(c, a + (uint64_t)imm, 4, b)) goto memtrap; break;
    case H_SD: if (!store_mem(c, a + (uint64_t)imm, 8, b)) goto memtrap; break;
    case H_ADDI: wr(c, rd, a + (uint64_t)imm); break;
    case H_SLTI: wr(c, rd, (int64_t)a < imm ? 1 : 0); break;
    case H_SLTIU: wr(c, rd, a < (uint64_t)imm ? 1 : 0); break;
    case H_XORI: wr(c, rd, a ^ (uint64_t)imm); break;
    case H_ORI: wr(c, rd, a | (uint64_t)imm); break;
    case H_ANDI: wr(c, rd, a & (uint64_t)imm); break;
    case H_SLLI: wr(c, rd, a << imm); break;
    case H_SRLI: wr(c, rd, a >> imm); break;
    case H_SRAI: wr(c, rd, (uint64_t)((int64_t)a >> imm)); break;
    case H_ADDIW: wr(c, rd, (uint64_t)sx32((uint32_t)a + (uint32_t)imm)); break;
    case H_SLLIW: wr(c, rd, (uint64_t)sx32((uint32_t)a << imm)); break;
    case H_SRLIW: wr(c, rd, (uint64_t)sx32((uint32_t)a >> imm)); break;
    case H_SRAIW: wr(c, rd, (uint64_t)(int64_t)((int32_t)a >> imm)); break;
    case H_ADD: wr(c, rd, a + b); break;
    case H_SUB: wr(c, rd, a - b); break;
    case H_SLL: wr(c, rd, a << (b & 63)); break;
    case H_SLT: wr(c, rd, (int64_t)a < (int64_t)b ? 1 : 0); break;
    case H_SLTU: wr(c, rd, a < b ? 1 : 0); break;
    case H_XOR: wr(c, rd, a ^ b); break;
    case H_SRL: wr(c, rd, a >> (b & 63)); break;
    case H_SRA: wr(c, rd, (uint64_t)((int64_t)a >> (b & 63))); break;
    case H_OR: wr(c, rd, a | b); break;
    case H_AND: wr(c, rd, a & b); break;
    case H_MUL: wr(c, rd, a * b); break;
    case H_MULH:
        wr(c, rd, (uint64_t)(int64_t)(((__int128)(int64_t)a *
                                       (int64_t)b) >> 64));
        break;
    case H_MULHSU:
        wr(c, rd, (uint64_t)(int64_t)(((__int128)(int64_t)a *
                                       (unsigned __int128)b) >> 64));
        break;
    case H_MULHU:
        wr(c, rd, (uint64_t)(((unsigned __int128)a *
                              (unsigned __int128)b) >> 64));
        break;
    case H_DIV:
        if (b == 0) wr(c, rd, (uint64_t)-1);
        else if ((int64_t)a == INT64_MIN && (int64_t)b == -1) wr(c, rd, a);
        else wr(c, rd, (uint64_t)((int64_t)a / (int64_t)b));
        break;
    case H_DIVU: wr(c, rd, b == 0 ? UINT64_MAX : a / b); break;
    case H_REM:
        if (b == 0) wr(c, rd, a);
        else if ((int64_t)a == INT64_MIN && (int64_t)b == -1) wr(c, rd, 0);
        else wr(c, rd, (uint64_t)((int64_t)a % (int64_t)b));
        break;
    case H_REMU: wr(c, rd, b == 0 ? a : a % b); break;
    case H_ADDW: wr(c, rd, (uint64_t)sx32((uint32_t)a + (uint32_t)b)); break;
    case H_SUBW: wr(c, rd, (uint64_t)sx32((uint32_t)a - (uint32_t)b)); break;
    case H_SLLW: wr(c, rd, (uint64_t)sx32((uint32_t)a << (b & 31))); break;
    case H_SRLW: wr(c, rd, (uint64_t)sx32((uint32_t)a >> (b & 31))); break;
    case H_SRAW: wr(c, rd, (uint64_t)(int64_t)((int32_t)a >> (b & 31))); break;
    case H_MULW: {
        int32_t aw = (int32_t)a, bw = (int32_t)b;
        wr(c, rd, (uint64_t)(int64_t)(int32_t)(aw * bw));
        break;
    }
    case H_DIVW: {
        int32_t aw = (int32_t)a, bw = (int32_t)b;
        if (bw == 0) wr(c, rd, (uint64_t)-1);
        else if (aw == INT32_MIN && bw == -1) wr(c, rd, (uint64_t)(int64_t)aw);
        else wr(c, rd, (uint64_t)(int64_t)(aw / bw));
        break;
    }
    case H_DIVUW:
        wr(c, rd, (int32_t)b == 0 ? (uint64_t)-1 :
                  (uint64_t)sx32((uint32_t)a / (uint32_t)b));
        break;
    case H_REMW: {
        int32_t aw = (int32_t)a, bw = (int32_t)b;
        if (bw == 0) wr(c, rd, (uint64_t)(int64_t)aw);
        else if (aw == INT32_MIN && bw == -1) wr(c, rd, 0);
        else wr(c, rd, (uint64_t)(int64_t)(aw % bw));
        break;
    }
    case H_REMUW:
        wr(c, rd, (int32_t)b == 0 ? (uint64_t)(int64_t)(int32_t)a :
                  (uint64_t)sx32((uint32_t)a % (uint32_t)b));
        break;
    case H_FENCE: break;
    case H_ECALL:
        c->pc += 4;
        c->trap_cause = VM64_TRAP_ECALL;
        c->trap_pc = c->pc - 4;
        return 0;
    case H_EBREAK:
        c->trap_cause = VM64_TRAP_BREAKPOINT;
        c->trap_pc = c->pc;
        return 0;
    case H_CSR: {
        uint64_t old = csr_read(c, r->csr);
        uint64_t src = (r->f3 & 4) ? r->rs1 : a;
        switch (r->f3 & 3) {
        case 1: csr_write(c, r->csr, src); break;
        case 2: if (r->rs1 != 0) csr_write(c, r->csr, old | src); break;
        default: if (r->rs1 != 0) csr_write(c, r->csr, old & ~src); break;
        }
        wr(c, rd, old);
        break;
    }
    case H_FLW:
        if (!load_mem(c, a + (uint64_t)imm, 4, &lv)) goto memtrap;
        c->fregs[rd] = (uint32_t)lv;
        break;
    case H_FSW:
        if (!store_mem(c, a + (uint64_t)imm, 4, c->fregs[r->rs2]))
            goto memtrap;
        break;
    case H_FMADD:
    case H_FMSUB:
    case H_FNMSUB:
    case H_FNMADD:
        fwr_arith(c, rd, fused(r->insn & 0x7F, frd(c, r->rs1),
                               frd(c, r->rs2), frd(c, r->rs3)));
        break;
    case H_FADD: fwr_arith(c, rd, frd(c, r->rs1) + frd(c, r->rs2)); break;
    case H_FSUB: fwr_arith(c, rd, frd(c, r->rs1) - frd(c, r->rs2)); break;
    case H_FMUL: fwr_arith(c, rd, frd(c, r->rs1) * frd(c, r->rs2)); break;
    case H_FDIV: fwr_arith(c, rd, frd(c, r->rs1) / frd(c, r->rs2)); break;
    case H_FSQRT: {
        float x = frd(c, r->rs1);
        fwr_arith(c, rd, x < 0.0f ? f_of(F32_CANON_NAN) : sqrtf(x));
        break;
    }
    case H_FSGNJ:
        c->fregs[rd] = (c->fregs[r->rs1] & 0x7FFFFFFFu) |
                       (c->fregs[r->rs2] & 0x80000000u);
        break;
    case H_FSGNJN:
        c->fregs[rd] = (c->fregs[r->rs1] & 0x7FFFFFFFu) |
                       (~c->fregs[r->rs2] & 0x80000000u);
        break;
    case H_FSGNJX:
        c->fregs[rd] = (c->fregs[r->rs1] & 0x7FFFFFFFu) |
                       ((c->fregs[r->rs1] ^ c->fregs[r->rs2]) & 0x80000000u);
        break;
    case H_FMINMAX: {
        float x = frd(c, r->rs1), y = frd(c, r->rs2);
        if (isnan(x) && isnan(y)) fwr(c, rd, f_of(F32_CANON_NAN));
        else if (isnan(x)) fwr(c, rd, y);
        else if (isnan(y)) fwr(c, rd, x);
        else if (r->f3 == 0) fwr(c, rd, x < y ? x : y);
        else if (r->f3 == 1) fwr(c, rd, x > y ? x : y);
        else goto illegal;
        break;
    }
    case H_FEQ: wr(c, rd, frd(c, r->rs1) == frd(c, r->rs2) ? 1 : 0); break;
    case H_FLT: wr(c, rd, frd(c, r->rs1) < frd(c, r->rs2) ? 1 : 0); break;
    case H_FLE: wr(c, rd, frd(c, r->rs1) <= frd(c, r->rs2) ? 1 : 0); break;
    case H_FCVT_W:
        wr(c, rd, (uint64_t)(int64_t)(int32_t)cvt_f_to_i(
                      frd(c, r->rs1), r->f3, INT32_MIN, INT32_MAX));
        break;
    case H_FCVT_WU:
        wr(c, rd, (uint64_t)sx32((uint32_t)cvt_f_to_u(frd(c, r->rs1), r->f3,
                                                      UINT32_MAX)));
        break;
    case H_FCVT_L:
        wr(c, rd, (uint64_t)cvt_f_to_i(frd(c, r->rs1), r->f3, INT64_MIN,
                                       INT64_MAX));
        break;
    case H_FCVT_LU:
        wr(c, rd, cvt_f_to_u(frd(c, r->rs1), r->f3, UINT64_MAX));
        break;
    case H_FCVT_S_W: fwr(c, rd, (float)(int32_t)a); break;
    case H_FCVT_S_WU: fwr(c, rd, (float)(uint32_t)a); break;
    case H_FCVT_S_L: fwr(c, rd, (float)(int64_t)a); break;
    case H_FCVT_S_LU: fwr(c, rd, (float)a); break;
    case H_FMV_X_W: wr(c, rd, (uint64_t)sx32(c->fregs[r->rs1])); break;
    case H_FCLASS: wr(c, rd, fclass32(frd(c, r->rs1))); break;
    case H_FMV_W_X: c->fregs[rd] = (uint32_t)a; break;
    default: goto illegal;
    }
    c->pc += 4;
jumped:
    c->regs[0] = 0;
    c->instructions_retired++;
    return 1;

memtrap:
    c->trap_pc = c->pc;
    return 0;

illegal:
    c->trap_cause = VM64_TRAP_ILLEGAL;
    c->trap_pc = c->pc;
    c->trap_insn = r->insn;
    return 0;
}

/* ============================================================
 *  The threaded run: records by index, the pc in a local, each
 *  handler jumping straight to the next record's (computed goto,
 *  where GCC or Clang compile this; else exec_rec by switch). It
 *  runs until the budget is spent, the pc leaves the window or is
 *  misaligned (1: the caller goes on), or a trap or ecall (0), with
 *  exactly exec_rec's results. *psteps counts what it retired.
 * ============================================================ */

#if defined(__GNUC__) && !defined(VM64_NO_THREADING)
static int run_window(Vm64Cpu *c, int wi, uint32_t budget, uint32_t *psteps) {
    /* Every slot the illegal trap, then the handlers over it. */
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Winitializer-overrides"
#else
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Woverride-init"
#endif
    static const void *const tbl[H_TABLE] = {
        [0 ... H_TABLE - 1] = &&L_ILLEGAL,
        [H_LUI] = &&L_LUI, [H_AUIPC] = &&L_AUIPC, [H_JAL] = &&L_JAL,
        [H_JALR] = &&L_JALR, [H_BEQ] = &&L_BEQ, [H_BNE] = &&L_BNE,
        [H_BLT] = &&L_BLT, [H_BGE] = &&L_BGE, [H_BLTU] = &&L_BLTU,
        [H_BGEU] = &&L_BGEU, [H_LB] = &&L_LB, [H_LH] = &&L_LH,
        [H_LW] = &&L_LW, [H_LD] = &&L_LD, [H_LBU] = &&L_LBU,
        [H_LHU] = &&L_LHU, [H_LWU] = &&L_LWU, [H_SB] = &&L_SB,
        [H_SH] = &&L_SH, [H_SW] = &&L_SW, [H_SD] = &&L_SD,
        [H_ADDI] = &&L_ADDI, [H_SLTI] = &&L_SLTI, [H_SLTIU] = &&L_SLTIU,
        [H_XORI] = &&L_XORI, [H_ORI] = &&L_ORI, [H_ANDI] = &&L_ANDI,
        [H_SLLI] = &&L_SLLI, [H_SRLI] = &&L_SRLI, [H_SRAI] = &&L_SRAI,
        [H_ADDIW] = &&L_ADDIW, [H_SLLIW] = &&L_SLLIW, [H_SRLIW] = &&L_SRLIW,
        [H_SRAIW] = &&L_SRAIW, [H_ADD] = &&L_ADD, [H_SUB] = &&L_SUB,
        [H_SLL] = &&L_SLL, [H_SLT] = &&L_SLT, [H_SLTU] = &&L_SLTU,
        [H_XOR] = &&L_XOR, [H_SRL] = &&L_SRL, [H_SRA] = &&L_SRA,
        [H_OR] = &&L_OR, [H_AND] = &&L_AND, [H_ADDW] = &&L_ADDW,
        [H_SUBW] = &&L_SUBW, [H_SLLW] = &&L_SLLW, [H_SRLW] = &&L_SRLW,
        [H_SRAW] = &&L_SRAW,
        /* Everything else goes through exec_rec, by switch. */
        [H_MUL] = &&L_REC, [H_MULH] = &&L_REC, [H_MULHSU] = &&L_REC,
        [H_MULHU] = &&L_REC, [H_DIV] = &&L_REC, [H_DIVU] = &&L_REC,
        [H_REM] = &&L_REC, [H_REMU] = &&L_REC, [H_MULW] = &&L_REC,
        [H_DIVW] = &&L_REC, [H_DIVUW] = &&L_REC, [H_REMW] = &&L_REC,
        [H_REMUW] = &&L_REC, [H_FENCE] = &&L_REC, [H_ECALL] = &&L_REC,
        [H_EBREAK] = &&L_REC, [H_CSR] = &&L_REC, [H_FLW] = &&L_REC,
        [H_FSW] = &&L_REC, [H_FMADD] = &&L_REC, [H_FMSUB] = &&L_REC,
        [H_FNMSUB] = &&L_REC, [H_FNMADD] = &&L_REC, [H_FADD] = &&L_REC,
        [H_FSUB] = &&L_REC, [H_FMUL] = &&L_REC, [H_FDIV] = &&L_REC,
        [H_FSQRT] = &&L_REC, [H_FSGNJ] = &&L_REC, [H_FSGNJN] = &&L_REC,
        [H_FSGNJX] = &&L_REC, [H_FMINMAX] = &&L_REC, [H_FEQ] = &&L_REC,
        [H_FLT] = &&L_REC, [H_FLE] = &&L_REC, [H_FCVT_W] = &&L_REC,
        [H_FCVT_WU] = &&L_REC, [H_FCVT_L] = &&L_REC, [H_FCVT_LU] = &&L_REC,
        [H_FCVT_S_W] = &&L_REC, [H_FCVT_S_WU] = &&L_REC,
        [H_FCVT_S_L] = &&L_REC, [H_FCVT_S_LU] = &&L_REC,
        [H_FMV_X_W] = &&L_REC, [H_FCLASS] = &&L_REC, [H_FMV_W_X] = &&L_REC,
    };
#if defined(__clang__)
#pragma clang diagnostic pop
#else
#pragma GCC diagnostic pop
#endif
    const Vm64Rec *rec = c->dec[wi]->rec, *r;
    const uint64_t base = c->win[wi].guest, last = c->win[wi].len - 4;
    uint64_t *x = c->regs;
    uint64_t pc = c->pc, a, b, lv, tgt, off;
    uint32_t steps = 0;

/* Write rd (x0 stays zero). */
#define RD(v) do { x[r->rd] = (v); x[0] = 0; } while (0)
/* Retire this one with the pc at np; stop when the budget is spent or
 * the pc leaves the window; else on to the next record. */
#define GO(np)                                                         \
    do {                                                               \
        pc = (np);                                                     \
        c->instructions_retired++;                                     \
        if (++steps == budget) goto out;                               \
        off = pc - base;                                               \
        if (off > last || (off & 3)) goto out;                         \
        r = &rec[off >> 2];                                            \
        a = x[r->rs1];                                                 \
        b = x[r->rs2];                                                 \
        goto *tbl[r->h & (H_TABLE - 1)];                               \
    } while (0)
#define NEXT GO(pc + 4)
/* A taken jump: a misaligned target traps with rd unwritten. */
#define JUMP(t, link)                                                  \
    do {                                                               \
        tgt = (t);                                                     \
        if (tgt & 3) goto misaligned;                                  \
        if (link) RD(pc + 4);                                          \
        GO(tgt);                                                       \
    } while (0)

    off = pc - base;
    r = &rec[off >> 2];
    a = x[r->rs1];
    b = x[r->rs2];
    goto *tbl[r->h & (H_TABLE - 1)];

L_LUI: RD((uint64_t)(int64_t)r->imm); NEXT;
L_AUIPC: RD(pc + (uint64_t)(int64_t)r->imm); NEXT;
L_JAL: JUMP(pc + (uint64_t)(int64_t)r->imm, 1);
L_JALR: JUMP((a + (uint64_t)(int64_t)r->imm) & ~1ULL, 1);
L_BEQ: if (a == b) JUMP(pc + (uint64_t)(int64_t)r->imm, 0); NEXT;
L_BNE: if (a != b) JUMP(pc + (uint64_t)(int64_t)r->imm, 0); NEXT;
L_BLT:
    if ((int64_t)a < (int64_t)b) JUMP(pc + (uint64_t)(int64_t)r->imm, 0);
    NEXT;
L_BGE:
    if ((int64_t)a >= (int64_t)b) JUMP(pc + (uint64_t)(int64_t)r->imm, 0);
    NEXT;
L_BLTU: if (a < b) JUMP(pc + (uint64_t)(int64_t)r->imm, 0); NEXT;
L_BGEU: if (a >= b) JUMP(pc + (uint64_t)(int64_t)r->imm, 0); NEXT;
L_LB:
    if (!load_mem(c, a + (uint64_t)(int64_t)r->imm, 1, &lv)) goto memtrap;
    RD((uint64_t)(int64_t)(int8_t)lv); NEXT;
L_LH:
    if (!load_mem(c, a + (uint64_t)(int64_t)r->imm, 2, &lv)) goto memtrap;
    RD((uint64_t)(int64_t)(int16_t)lv); NEXT;
L_LW:
    if (!load_mem(c, a + (uint64_t)(int64_t)r->imm, 4, &lv)) goto memtrap;
    RD((uint64_t)sx32((uint32_t)lv)); NEXT;
L_LD:
    if (!load_mem(c, a + (uint64_t)(int64_t)r->imm, 8, &lv)) goto memtrap;
    RD(lv); NEXT;
L_LBU:
    if (!load_mem(c, a + (uint64_t)(int64_t)r->imm, 1, &lv)) goto memtrap;
    RD(lv); NEXT;
L_LHU:
    if (!load_mem(c, a + (uint64_t)(int64_t)r->imm, 2, &lv)) goto memtrap;
    RD(lv); NEXT;
L_LWU:
    if (!load_mem(c, a + (uint64_t)(int64_t)r->imm, 4, &lv)) goto memtrap;
    RD(lv); NEXT;
L_SB:
    if (!store_mem(c, a + (uint64_t)(int64_t)r->imm, 1, b)) goto memtrap;
    NEXT;
L_SH:
    if (!store_mem(c, a + (uint64_t)(int64_t)r->imm, 2, b)) goto memtrap;
    NEXT;
L_SW:
    if (!store_mem(c, a + (uint64_t)(int64_t)r->imm, 4, b)) goto memtrap;
    NEXT;
L_SD:
    if (!store_mem(c, a + (uint64_t)(int64_t)r->imm, 8, b)) goto memtrap;
    NEXT;
L_ADDI: RD(a + (uint64_t)(int64_t)r->imm); NEXT;
L_SLTI: RD((int64_t)a < (int64_t)r->imm ? 1 : 0); NEXT;
L_SLTIU: RD(a < (uint64_t)(int64_t)r->imm ? 1 : 0); NEXT;
L_XORI: RD(a ^ (uint64_t)(int64_t)r->imm); NEXT;
L_ORI: RD(a | (uint64_t)(int64_t)r->imm); NEXT;
L_ANDI: RD(a & (uint64_t)(int64_t)r->imm); NEXT;
L_SLLI: RD(a << r->imm); NEXT;
L_SRLI: RD(a >> r->imm); NEXT;
L_SRAI: RD((uint64_t)((int64_t)a >> r->imm)); NEXT;
L_ADDIW: RD((uint64_t)sx32((uint32_t)a + (uint32_t)r->imm)); NEXT;
L_SLLIW: RD((uint64_t)sx32((uint32_t)a << r->imm)); NEXT;
L_SRLIW: RD((uint64_t)sx32((uint32_t)a >> r->imm)); NEXT;
L_SRAIW: RD((uint64_t)(int64_t)((int32_t)a >> r->imm)); NEXT;
L_ADD: RD(a + b); NEXT;
L_SUB: RD(a - b); NEXT;
L_SLL: RD(a << (b & 63)); NEXT;
L_SLT: RD((int64_t)a < (int64_t)b ? 1 : 0); NEXT;
L_SLTU: RD(a < b ? 1 : 0); NEXT;
L_XOR: RD(a ^ b); NEXT;
L_SRL: RD(a >> (b & 63)); NEXT;
L_SRA: RD((uint64_t)((int64_t)a >> (b & 63))); NEXT;
L_OR: RD(a | b); NEXT;
L_AND: RD(a & b); NEXT;
L_ADDW: RD((uint64_t)sx32((uint32_t)a + (uint32_t)b)); NEXT;
L_SUBW: RD((uint64_t)sx32((uint32_t)a - (uint32_t)b)); NEXT;
L_SLLW: RD((uint64_t)sx32((uint32_t)a << (b & 31))); NEXT;
L_SRLW: RD((uint64_t)sx32((uint32_t)a >> (b & 31))); NEXT;
L_SRAW: RD((uint64_t)(int64_t)((int32_t)a >> (b & 31))); NEXT;

L_REC:
    /* The rest, as exec_rec runs them (it keeps the count). */
    c->pc = pc;
    if (!exec_rec(c, r)) {
        *psteps = steps;
        return 0;
    }
    pc = c->pc;
    c->instructions_retired--; /* GO counts it */
    GO(pc);

L_ILLEGAL:
    c->pc = pc;
    c->trap_cause = VM64_TRAP_ILLEGAL;
    c->trap_pc = pc;
    c->trap_insn = r->insn;
    *psteps = steps;
    return 0;

misaligned:
    c->pc = pc;
    c->trap_cause = VM64_TRAP_FETCH_MISALIGNED;
    c->trap_pc = pc;
    c->trap_addr = tgt;
    *psteps = steps;
    return 0;

memtrap:
    c->pc = pc;
    c->trap_pc = pc;
    *psteps = steps;
    return 0;

out:
    c->pc = pc;
    *psteps = steps;
    return 1;

#undef RD
#undef GO
#undef NEXT
#undef JUMP
}
#else
static int run_window(Vm64Cpu *c, int wi, uint32_t budget, uint32_t *psteps) {
    const Vm64Rec *rec = c->dec[wi]->rec;
    const uint64_t base = c->win[wi].guest, last = c->win[wi].len - 4;
    uint32_t steps = 0;

    for (;;) {
        uint64_t off = c->pc - base;

        if (!exec_rec(c, &rec[off >> 2])) {
            *psteps = steps;
            return 0;
        }
        steps++;
        off = c->pc - base;
        if (steps == budget || off > last || (off & 3)) {
            *psteps = steps;
            return 1;
        }
    }
}
#endif

/* One instruction both ways from the same state; on any difference,
 * the state as before and the LOCKSTEP trap. Memory is written twice
 * by a store, with the same bytes. */
static int lockstep_one(Vm64Cpu *c) {
    Vm64Cpu before = *c, plain;
    int rp, rf, i, same;

    rp = exec_one(c);
    plain = *c;
    *c = before;
    i = code_window(c);
    if (i >= 0) {
        uint32_t one = 0;
        rf = run_window(c, i, 1, &one);
    } else {
        rf = exec_one(c);
    }
    same = rp == rf && c->pc == plain.pc &&
           memcmp(c->regs, plain.regs, sizeof c->regs) == 0 &&
           memcmp(c->fregs, plain.fregs, sizeof c->fregs) == 0 &&
           c->fcsr == plain.fcsr &&
           c->instructions_retired == plain.instructions_retired &&
           c->trap_cause == plain.trap_cause && c->trap_pc == plain.trap_pc &&
           c->trap_addr == plain.trap_addr && c->trap_insn == plain.trap_insn;
    if (same) return rf;
    {
        Vm64Decoded *keep[VM64_WINDOWS];
        memcpy(keep, c->dec, sizeof keep);
        *c = before;
        memcpy(c->dec, keep, sizeof keep);
    }
    c->trap_cause = VM64_TRAP_LOCKSTEP;
    c->trap_pc = c->pc;
    c->trap_addr = c->pc;
    return 0;
}

/* ============================================================
 *  Lifecycle and stepping (vm_core.h conventions)
 * ============================================================ */

void vm64_init(Vm64Cpu *cpu, uint16_t vm_id) {
    memset(cpu, 0, sizeof *cpu);
    cpu->vm_id = vm_id;
    cpu->dwin = -1;
}

void vm64_free(Vm64Cpu *cpu) {
    int i;
    for (i = 0; i < VM64_WINDOWS; i++) {
        free(cpu->dec[i]);
        cpu->dec[i] = NULL;
    }
}

void vm64_flush(Vm64Cpu *cpu) { vm64_free(cpu); }

void vm64_reset(Vm64Cpu *cpu) {
    memset(cpu->regs, 0, sizeof cpu->regs);
    memset(cpu->fregs, 0, sizeof cpu->fregs);
    cpu->fcsr = 0;
    cpu->pc = 0;
    cpu->trap_cause = VM64_TRAP_NONE;
    cpu->trap_pc = 0;
    cpu->trap_addr = 0;
    cpu->trap_insn = 0;
    cpu->halted = false;
    cpu->instructions_retired = 0;
    cpu->trap_count = 0;
    cpu->ecall_count = 0;
}

int vm64_map(Vm64Cpu *cpu, uint64_t guest, void *host, uint64_t len, bool r,
             bool w, bool x) {
    int i;
    if (len == 0 || cpu->n_win >= VM64_WINDOWS) return -1;
    i = cpu->n_win++;
    cpu->win[i].guest = guest;
    cpu->win[i].len = len;
    cpu->win[i].host = host;
    cpu->win[i].r = r;
    cpu->win[i].w = w;
    cpu->win[i].x = x;
    vm64_free(cpu);
    cpu->dwin = -1;
    {
        int a, b;
        cpu->overlap = false;
        for (a = 0; a < cpu->n_win; a++)
            for (b = a + 1; b < cpu->n_win; b++) {
                const Vm64Window *wa = &cpu->win[a], *wb = &cpu->win[b];
                /* [guest, guest + len) ranges, read without overflow */
                if (wa->guest - 1 + wa->len >= wb->guest &&
                    wb->guest - 1 + wb->len >= wa->guest)
                    cpu->overlap = true;
            }
    }
    return i;
}

Vm64StepResult vm64_step(Vm64Cpu *cpu, uint32_t budget, uint32_t *out_steps) {
    uint32_t steps = 0;

    if (!cpu || cpu->halted) {
        if (out_steps) *out_steps = 0;
        return VM64_STEP_HALTED;
    }
    cpu->trap_cause = VM64_TRAP_NONE;
    cpu->trap_pc = 0;
    cpu->trap_addr = 0;
    cpu->trap_insn = 0;

    while (steps < budget) {
        int ok;

        if (cpu->mode == VM64_RUN_LOCKSTEP) {
            ok = lockstep_one(cpu);
        } else if (cpu->mode == VM64_RUN_PLAIN) {
            ok = exec_one(cpu);
        } else {
            int i = code_window(cpu);

            if (i < 0) {
                ok = exec_one(cpu);
            } else {
                /* Records by index until the pc leaves the window. */
                uint32_t ran = 0;

                ok = run_window(cpu, i, budget - steps, &ran);
                steps += ran;
                if (ok) continue;
            }
        }
        if (!ok) {
            if (out_steps) *out_steps = steps;
            if (cpu->trap_cause == VM64_TRAP_ECALL) {
                cpu->ecall_count++;
                return VM64_STEP_ECALL;
            }
            cpu->trap_count++;
            return VM64_STEP_TRAPPED;
        }
        steps++;
    }
    if (out_steps) *out_steps = steps;
    return VM64_STEP_QUANTUM_EXPIRED;
}

const void *vm64_translate_read(Vm64Cpu *cpu, uint64_t addr, uint64_t size) {
    const void *p = xlat(cpu, addr, size, 0, 0);
    if (!p) {
        cpu->trap_cause = VM64_TRAP_LOAD_FAULT;
        cpu->trap_addr = addr;
    }
    return p;
}

void *vm64_translate_write(Vm64Cpu *cpu, uint64_t addr, uint64_t size) {
    void *p = xlat(cpu, addr, size, 1, 0);
    if (!p) {
        cpu->trap_cause = VM64_TRAP_STORE_FAULT;
        cpu->trap_addr = addr;
    }
    return p;
}
