#pragma once

#include <kernel/hal/x86/bios.hpp>

namespace hal::x86 {

inline void store_bios_register_result(HAL_x86_BiosRegsEx &regs,
                                       uint32_t eax, uint32_t ebx,
                                       uint32_t ecx, uint32_t edx,
                                       uint32_t esi, uint32_t edi,
                                       uint16_t es, uint16_t ds,
                                       uint16_t fs, uint16_t gs,
                                       uint32_t eflags) noexcept {
  regs.eax = eax;
  regs.ebx = ebx;
  regs.ecx = ecx;
  regs.edx = edx;
  regs.esi = esi;
  regs.edi = edi;
  regs.es = es;
  regs.ds = ds;
  regs.fs = fs;
  regs.gs = gs;
  regs.eflags = eflags;
}

}// namespace hal::x86
