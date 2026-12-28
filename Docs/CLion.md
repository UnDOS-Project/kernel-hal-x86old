# CLion

Start Docker in Linux-container mode and pull
`ghcr.io/undos-project/toolchain:latest`. In CLion's Toolchains settings, create
a Docker toolchain named `UnDOS Toolchain` with that image, container CMake and
Make, and `i686-elf-gcc` / `i686-elf-g++`.
Presets select an existing toolchain; they cannot create it.
Open this repository, enable `debug` or `release`, and build its preset.
Outputs are under `build/clion-<config>`. The ELF cannot run on the host.

CMake uses sibling `kernel` and `undos-abi` checkouts if present. The kernel
directory can contain only its header release. Otherwise, CMake downloads
locked GitHub archives of `UnDOS-Project/kernel` and `UnDOS-Project/abi` into
the build tree. It does not build the kernel image.
Set `UNDOS_KERNEL_SOURCE_DIR` and `UNDOS_ABI_SOURCE_DIR` for explicit checkouts.
Initial standalone configuration needs GitHub network access.

To update the download locks, run:

```sh
cmake -P cmake/UpdateDependencies.cmake
```

Review `cmake/DependenciesLock.cmake` and reload CMake. Local checkouts are not
changed. Use matching kernel and ABI revisions; arbitrary revision compatibility
is **unverified**. Pull the image again to update the compiler; select an image
digest in CLion for reproducible builds.
