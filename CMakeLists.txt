cmake_minimum_required(VERSION 3.27)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
include(cmake/Dependencies.cmake)
if (NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${UNDOS_KERNEL_SOURCE_DIR}/cmake/i686-toolchain.cmake"
            CACHE FILEPATH "Kernel cross-toolchain")
endif ()
project(UnDOSHalX86Old VERSION 0.0.1 LANGUAGES C CXX ASM)

include("${UNDOS_KERNEL_SOURCE_DIR}/cmake/Project.cmake")
include("${UNDOS_KERNEL_SOURCE_DIR}/cmake/AddHal.cmake")
add_subdirectory("${UNDOS_ABI_SOURCE_DIR}" ABI)
add_subdirectory("${UNDOS_KERNEL_SOURCE_DIR}/KStd" KStd)
add_subdirectory("${UNDOS_KERNEL_SOURCE_DIR}/API" API)

# Match the kernel's stack-frame limit.
target_compile_options(undos_warnings INTERFACE
        $<$<COMPILE_LANGUAGE:C,CXX>:-Wframe-larger-than=4096>)

set_source_files_properties(
        intr.cpp
        PROPERTIES COMPILE_FLAGS "-mgeneral-regs-only -mno-80387 -mno-mmx -mno-sse -mno-sse2"
)

add_hal(hal_x86_old
        ia32.cpp
        ia32.hpp
        context.cpp
        structs.hpp
        intr.hpp
        intr.cpp
        gdt.cpp
        gdt.hpp
        firmware.cpp
        tss.hpp
        vmm.cpp
        vmm.hpp
        pmm.cpp
        debug_serial.cpp
        pit.cpp
        pit.hpp
        pmm.hpp
        atomics.cpp
        atomics.hpp
        cpuid.cpp
        cpuid.hpp
        v86.cpp
        v86.hpp
        v86_irq_tracking.hpp
        bootdev.cpp
        smp_up.cpp
)

file(GENERATE OUTPUT "${CMAKE_BINARY_DIR}/artifacts-$<CONFIG>.json"
        CONTENT "{ \"files\": {\"boot/hal_x86_old.elf\": \"$<TARGET_FILE:hal_x86_old>\"} }\n")
