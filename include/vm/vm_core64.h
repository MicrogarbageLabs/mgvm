/* ============================================================
 *  vm_core64.h — RISC-V RV64IMF virtual machine core
 *
 *  The 64-bit sibling of vm_core.h, built for embedders that grant
 *  guests views into HOST memory. Where the RV32 core carves a
 *  32-bit space into four fixed regions, this core translates every
 *  access through a small table of host-mapped WINDOWS: each window
 *  is a guest base, a length, a host pointer, and read/write/execute
 *  permissions. A 64-bit guest address can therefore carry a whole
 *  host address (identity-map a window over any engine structure),
 *  and protection is unchanged by that power — an access that no
 *  window covers, or that exceeds a window's permissions, traps.
 *  The host decides exactly what each VM may touch, one mapping at
 *  a time.
 *
 *  ISA: RV64IMF.
 *    I — base integer, 64-bit registers; 32-bit W-ops sign-extend.
 *    M — hardware multiply/divide, the W variants included
 *        (MULH* via 128-bit host arithmetic: GCC/Clang required).
 *    F — single-precision float: 32 f-registers, the usual
 *        arithmetic/convert/compare/classify set, FMA fused through
 *        the host's fmaf. Rounding is the host's round-to-nearest-
 *        even; the RTZ rounding mode is honored for the integer
 *        converts (where compiled code actually uses it) and other
 *        static modes fall back to RNE. fflags are not tracked;
 *        fcsr reads back what was written. An arithmetic result that
 *        is NaN (add, subtract, multiply, divide, square root, the
 *        fused multiply-adds) is the canonical NaN 0x7FC00000, as
 *        RISC-V specifies, never a payload the host passed through.
 *    No C (compile guests with -march=rv64imf, which emits none),
 *    no D, no A, no privilege levels, no MMU beyond the windows.
 *
 *  Dispatch: each executable window that is not also writable is
 *  PRE-DECODED on first use, once: every instruction becomes a record
 *  (a dense handler number from opcode, funct3 and funct7, register
 *  numbers as bytes, the immediate sign-extended), and the step loop
 *  runs records by index, dispatching by computed goto where the
 *  compiler has it (GCC, Clang) and by switch otherwise. Anything out of
 *  the ordinary (a pc leaving the window or misaligned, a writable code
 *  window, overlapping windows) runs through the plain decoder for that
 *  one instruction, so results, traps and counts are exactly the plain
 *  interpreter's. Code bytes must not change under a decoded window:
 *  call vm64_flush when they do. A LOCKSTEP mode runs every instruction
 *  both ways and traps on any difference (a debugging aid).
 *
 *  Stepping, traps, and the ECALL ABI follow vm_core.h: vm64_step runs to an instruction
 *  budget and reports why it stopped; ECALL advances the PC and
 *  exits for the host's router (the ecall itself does not count as
 *  retired); ebreak traps with the PC still on it; misaligned
 *  accesses trap. Registers a7/a0..a5 carry syscalls, now 64 bits
 *  wide.
 *
 *  CSRs: cycle/instret (the retired counter), mhartid (vm_id), and
 *  the fflags/frm/fcsr trio as plain storage. Unknown CSR reads
 *  return 0; unknown writes are ignored.
 *
 *  Public domain (CC0). No warranty.
 * ============================================================ */

#ifndef VM_CORE64_H
#define VM_CORE64_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Windows one VM can hold. Translation is a linear scan, so keep it
 * small; eight is plenty for code + rodata + data + a few grants. */
#define VM64_WINDOWS 8

/* General-purpose registers; x0 is hardwired zero. */
#define VM64_GP_REGS 32

/* ABI register indexes (the handful hosts touch). */
#define VM64_REG_ZERO 0
#define VM64_REG_RA   1
#define VM64_REG_SP   2
#define VM64_REG_A0   10
#define VM64_REG_A1   11
#define VM64_REG_A2   12
#define VM64_REG_A3   13
#define VM64_REG_A4   14
#define VM64_REG_A5   15
#define VM64_REG_A6   16
#define VM64_REG_A7   17

/* Why vm64_step returned (mirrors VmStepResult). */
typedef enum {
    VM64_STEP_QUANTUM_EXPIRED = 0, /* budget used; still runnable      */
    VM64_STEP_ECALL,               /* host syscall; pc already past it */
    VM64_STEP_TRAPPED,             /* see trap_cause                   */
    VM64_STEP_HALTED,              /* halted latch set                 */
} Vm64StepResult;

/* What trapped (mirrors VmTrapCause, windows flavored). */
typedef enum {
    VM64_TRAP_NONE = 0,
    VM64_TRAP_ILLEGAL,          /* unrecognized encoding              */
    VM64_TRAP_LOAD_FAULT,       /* no readable window covers it       */
    VM64_TRAP_STORE_FAULT,      /* no writable window covers it       */
    VM64_TRAP_LOAD_MISALIGNED,  /* load not naturally aligned         */
    VM64_TRAP_STORE_MISALIGNED, /* store not naturally aligned        */
    VM64_TRAP_FETCH_FAULT,      /* no executable window covers the pc */
    VM64_TRAP_FETCH_MISALIGNED, /* branch target not 4-aligned        */
    VM64_TRAP_ECALL,            /* routine exit, not an error         */
    VM64_TRAP_BREAKPOINT,       /* ebreak; pc not advanced            */
    VM64_TRAP_LOCKSTEP,         /* lockstep: the pre-decoded and plain
                                   runs of the instruction at trap_pc
                                   differed (state as before it)      */
} Vm64TrapCause;

/* How vm64_step runs instructions. */
typedef enum {
    VM64_RUN_FAST = 0,  /* pre-decoded (the default)                  */
    VM64_RUN_PLAIN,     /* decode every instruction as it runs        */
    VM64_RUN_LOCKSTEP,  /* both, compared after every instruction     */
} Vm64RunMode;

/* One window's decoded code (opaque; vm_core64.c). */
typedef struct Vm64Decoded Vm64Decoded;

/* One host-mapped window of guest address space. */
typedef struct {
    uint64_t guest;  /* guest base address                 */
    uint64_t len;    /* bytes mapped (0 = slot unused)     */
    uint8_t *host;   /* host backing for guest base        */
    bool     r;      /* loads allowed                      */
    bool     w;      /* stores allowed                     */
    bool     x;      /* instruction fetch allowed          */
} Vm64Window;

/* One virtual machine. Declare it, init it, map windows, step it. */
typedef struct Vm64Cpu {
    uint64_t regs[VM64_GP_REGS]; /* x0..x31; x0 reads zero          */
    uint64_t pc;                 /* program counter                 */
    uint32_t fregs[32];          /* f0..f31, raw single bits        */
    uint32_t fcsr;               /* fflags/frm storage              */

    Vm64Window win[VM64_WINDOWS];
    int n_win;

    Vm64TrapCause trap_cause;
    uint64_t      trap_pc;   /* faulting instruction address       */
    uint64_t      trap_addr; /* faulting memory address, if any    */
    uint32_t      trap_insn; /* raw bits, if illegal               */

    bool     halted;  /* set by the host; step returns HALTED      */
    uint16_t vm_id;   /* mhartid                                    */

    uint64_t instructions_retired;
    uint32_t trap_count;  /* traps taken (ECALL excluded)          */
    uint32_t ecall_count; /* ECALLs serviced                        */

    Vm64RunMode mode;               /* how to run (set by the host)  */
    Vm64Decoded *dec[VM64_WINDOWS]; /* decoded code per window, made
                                       on first use; vm64_free      */
    bool overlap;                   /* some windows overlap: run
                                       plain, look every access up  */
    int  dwin;                      /* the window the last data
                                       access used, or -1           */
} Vm64Cpu;

/* Zero the machine: no windows, no program, vm_id set. (A machine
 * that ran before must be vm64_free'd first, or its decoded code
 * leaks.) */
void vm64_init(Vm64Cpu *cpu, uint16_t vm_id);

/* Let the decoded code go; the machine stays usable (it decodes
 * again when run). */
void vm64_free(Vm64Cpu *cpu);

/* Code bytes under a window changed: decode again when next run. */
void vm64_flush(Vm64Cpu *cpu);

/* Clear architectural state (registers, pc, traps, counters) but
 * keep the window table and the decoded code — restart the same
 * program. */
void vm64_reset(Vm64Cpu *cpu);

/* Map a window. Returns the window index, or -1 when the table is
 * full or len is 0. Windows may not be changed while stepping; the
 * host owns ordering. Overlapping windows resolve to the first
 * match in mapping order (and are run plain). Decoded code is let
 * go. */
int vm64_map(Vm64Cpu *cpu, uint64_t guest, void *host, uint64_t len,
             bool r, bool w, bool x);

/* Run up to `budget` instructions; see Vm64StepResult. out_steps
 * (optional) receives the instructions actually retired. Matches
 * vm_step's conventions: safe on a halted VM, safe with budget 0,
 * trap state cleared on entry. */
Vm64StepResult vm64_step(Vm64Cpu *cpu, uint32_t budget, uint32_t *out_steps);

/* Translate for host-side access (ECALL handlers, loaders, tests):
 * returns a host pointer when a single window covers [addr,
 * addr+size) with the needed permission, else NULL with trap state
 * set. */
const void *vm64_translate_read(Vm64Cpu *cpu, uint64_t addr, uint64_t size);
void *vm64_translate_write(Vm64Cpu *cpu, uint64_t addr, uint64_t size);

#endif /* VM_CORE64_H */
