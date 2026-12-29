# Provenance

`include/vm/vm_core64.h` and `src/vm_core64.c` are mgvm's RV64IMF core,
taken unchanged from the private repository where mgvm has been developed,
at its commit `2f6eea0`. Both files carry their public-domain (CC0)
dedication in their headers. From here on this repository is where the
core is developed.

The core's comments refer to `vm_core.h`, the RV32 sibling it was modelled
on. That core is not part of this repository.

The tests (`tests/`), the build (`mgvm.hxproj`), the CI and release
workflows and the documents were written for this repository.
