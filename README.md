# UnDOS legacy x86 HAL

This directory contains the x86 HAL implementation for the kernel. It targets
386 and 486 machines without PAE, long mode, or ACPI. It does not support SMP.
It only supports 4096-byte page sizes.

The HAL manages x87 state when CPUID reports an FPU on a 486-class or later
CPU. Each saved thread context contains a 108-byte x87 image on its kernel
stack. New contexts start with the initialized x87 state. Context switches
save and restore the image; kernel and interrupt code must not use x87.
Machines without CPUID, including 386 systems, report FPU support unavailable:
legacy detection and IRQ13 error handling are not implemented. MMX and SSE
state are not managed. User-mode x87 exceptions terminate the process.

The build requires sibling `toolchain/`, `kernel/`, and `undos-abi/`
directories. The `kernel/` directory can be the matching kernel header release:

```sh
bash ../toolchain/.github/actions/build-component/build.sh kernel-hal-x86-old "$(cd .. && pwd -P)"
```

GitHub Actions needs the read-only `UNDOS_DEPENDENCY_TOKEN` secret for the
private dependencies. See the toolchain README for details.
