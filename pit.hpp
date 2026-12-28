
#pragma once
#include "structs.hpp"

namespace hal::x86 {
void set_system_timer_frequency(uint32_t target_hz) noexcept;
// Channel 0 divisor the kernel programmed (PIT input clocks per kernel tick).
extern uint32_t g_pit_divisor;
}
