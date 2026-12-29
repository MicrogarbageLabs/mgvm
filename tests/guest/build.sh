#!/usr/bin/env bash
# tests/guest/build.sh -- builds the test guests (clang --target=riscv64,
# rv64imf, no C extension) and writes tests/guests.h: each guest's code and
# data images as byte arrays, with its entry. The output is committed, so the
# tests need no RISC-V compiler. CC and OBJCOPY pick the tools.
set -euo pipefail
cd "$(dirname "$0")"
CC=${CC:-clang}
OBJCOPY=${OBJCOPY:-$(command -v llvm-objcopy || command -v llvm-objcopy-18)}
out=build
mkdir -p $out
flags="--target=riscv64-unknown-elf -march=rv64imf -mabi=lp64f -O2 -ffreestanding -fno-builtin-printf
       -fno-pic -fno-stack-protector -fno-math-errno -mcmodel=medlow -nostdlib -fuse-ld=lld -Wall -Wextra -Werror
       -Wl,-T,guest.ld -Wl,--no-relax -Wl,--build-id=none"
hdr=../guests.h
{
    echo "/* tests/guests.h -- written by tests/guest/build.sh; don't edit. */"
    echo "#ifndef GUESTS_H"
    echo "#define GUESTS_H"
    for g in sort floats; do
        $CC $flags -o $out/$g.elf crt.c $g.c
        $OBJCOPY -O binary -j .text -j .rodata $out/$g.elf $out/$g.code
        $OBJCOPY -O binary -j .data $out/$g.elf $out/$g.data
        python3 - "$g" "$out/$g.code" "$out/$g.data" <<'PY'
import sys
name, code, data = sys.argv[1], open(sys.argv[2], "rb").read(), open(sys.argv[3], "rb").read()
def arr(tag, b):
    print("static const unsigned char guest_%s_%s[%d] = {" % (name, tag, max(len(b), 1)))
    b = b or b"\0"
    for i in range(0, len(b), 16):
        print("    " + ", ".join("0x%02x" % c for c in b[i:i + 16]) + ",")
    print("};")
arr("code", code)
arr("data", data)
print("#define guest_%s_data_len %d" % (name, len(data)))
PY
    done
    echo "#endif"
} > $hdr
echo "built: sort floats"
