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

For standalone development, use the [CLion Docker presets](Docs/CLion.md).
CMake downloads pinned dependencies when sibling directories are absent.
For an offline build with sibling `kernel/` and `undos-abi/` directories,
run from the parent directory. The kernel directory can contain its header release:

```sh
docker run --rm --pull always --network=none \
  --mount "type=bind,src=$(pwd -P),dst=/src" \
  -w /src ghcr.io/undos-project/toolchain:latest sh -c '
    cmake -S kernel-hal-x86-old -B build/ci/hal \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_TOOLCHAIN_FILE=/src/kernel/cmake/i686-toolchain.cmake &&
    cmake --build build/ci/hal --parallel 4
  '
```

GitHub Actions checks out the public ABI and downloads the latest kernel
release headers. If the toolchain image is private, grant the HAL repository
Actions read access. Pull requests from forks require a public toolchain image.
Local builds also need registry read access.

Tag pushes publish `hal_x86_old.elf`. Use it with the kernel release whose
headers built it; compatibility with other revisions is not yet verified.
