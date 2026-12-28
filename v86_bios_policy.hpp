#pragma once

#include <kernel/hal/x86/firmware.hpp>

namespace hal::x86 {

inline bool bios_int_policy_allows(uint8_t interrupt_number,
                                   const HAL_x86_BiosRegsEx &regs,
                                   HAL_x86_BiosIntPolicy policy) noexcept {
  if (interrupt_number == 0x15 && !policy) return false;
  return !policy || policy(interrupt_number, regs);
}

}// namespace hal::x86
