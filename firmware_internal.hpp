#pragma once

#include <stdint.h>

extern "C" {
extern uint8_t g_firmware_call_active;
[[noreturn]] void hal_x86_firmware_fault_recover() noexcept;
}
