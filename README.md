# mgvm

A small RISC-V interpreter for running untrusted code inside a program:
plug-ins, game logic, device models, anything written in C and compiled
for RISC-V. One C file and one header, no dependencies beyond the C
library, public domain.

- **RV64IMF:** 64-bit integers, multiply and divide, single-precision
  floats. No compressed instructions (compile with `-march=rv64imf`), no
  doubles, no atomics, no privilege levels.
- **Windows into host memory:** the host maps up to eight windows (a guest
  base, a length, a host pointer, read/write/execute). Every access goes
  through them; anything outside them, or beyond a window's permissions,
  traps. The guest can touch exactly what the host maps.
- **A budget:** `vm64_step` runs at most a given number of instructions
  and says why it stopped: the budget ran out, an `ecall`, a trap, or the
  host halted it. A guest can't hang its host.
- **Ecalls for the host:** an `ecall` stops the step with the pc already
  past it. The host reads the call from `a7` and its arguments from
  `a0`..`a5`, writes a result in `a0`, and steps again.
- **Deterministic:** the same program, inputs and budget give the same
  registers, memory and counts. A NaN result is always the canonical NaN,
  never a payload the host's floating point happened to pass through.
- **Fast:** executable windows are decoded once into records and run by
  computed goto where the compiler supports it. A plain mode decodes every
  instruction as it runs, and a lockstep mode runs both and traps on any
  difference.

## Using it

Add `include/` to the include path and compile `src/vm_core64.c` (C11,
GCC or Clang), or link `libmgvm.a` from a release package.

```c
#include "vm/vm_core64.h"

static uint8_t code[65536], data[65536];   /* the guest's image, loaded by you */

int run(void) {
    Vm64Cpu vm;
    vm64_init(&vm, 0);
    vm64_map(&vm, 0x10000, code, sizeof code, true, false, true);   /* r-x */
    vm64_map(&vm, 0x20000, data, sizeof data, true, true, false);   /* rw- */
    vm.pc = 0x10000;
    vm.regs[VM64_REG_SP] = 0x20000 + sizeof data;
    for (;;) {
        Vm64StepResult r = vm64_step(&vm, 100000, NULL);
        if (r == VM64_STEP_QUANTUM_EXPIRED) continue;   /* or come back later */
        if (r != VM64_STEP_ECALL) break;                /* vm.trap_cause says why */
        if (vm.regs[VM64_REG_A7] == 0) break;           /* your exit call */
        vm.regs[VM64_REG_A0] = 0;                       /* your other calls */
    }
    vm64_free(&vm);
    return (int)vm.regs[VM64_REG_A0];
}
```

Guests are built with any RISC-V C compiler, for example
`clang --target=riscv64-unknown-elf -march=rv64imf -mabi=lp64f -ffreestanding -nostdlib`
with a linker script that puts code and data where the host maps them.
`tests/guest/` is a complete small example.

Pointers a guest passes in an ecall are guest addresses: turn them into
host pointers with `vm64_translate_read` and `vm64_translate_write`, which
check the whole range against the windows.

The header documents the rest: traps, CSRs (cycle/instret, mhartid, fcsr),
rounding modes, overlapping windows, and `vm64_flush` for code that
changes.

## Releases

Each release has `mgvm-linux-x86_64.tar.gz`, `mgvm-windows-x86_64.zip`
(`libmgvm.a`, the header, the source) and `mgvm-sha256.txt`; `nightly` is
built from the latest commit that passed the tests.

## Building and testing

With [hxide](https://github.com/MicrogarbageLabs/hxide):

```
ci/get-hxci.sh             # the tests' header, from hxci's release
hxide test -t lib
hxide test san -t lib      # under ASan and UBSan
tests/guest/build.sh       # rebuild the compiled test guests (needs clang and lld)
```

The tests encode instructions directly and also run two compiled C
programs, each in all three modes, and check that the modes agree.

## Licence

Public domain (CC0 1.0). See `LICENSE` and `PROVENANCE.md`.
