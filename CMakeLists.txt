cmake_minimum_required(VERSION 3.27)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
project(UnDOSHalX86Old VERSION 0.0.1 LANGUAGES C CXX ASM)

include(../kernel/cmake/Project.cmake)
include(../kernel/cmake/AddHal.cmake)
add_subdirectory(../undos-abi ABI)
add_subdirectory(../kernel/KStd KStd)
add_subdirectory(../kernel/API API)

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
