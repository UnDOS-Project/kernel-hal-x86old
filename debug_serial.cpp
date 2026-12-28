
#include "debug_uart.hpp"
#include "structs.hpp"

#include <kernel/konsole.hpp>
namespace {

enum Port : uint16_t { COM1 = 0x3F8 };

void outb(uint16_t port, uint8_t val) {
  asm volatile("outb %0, %1" : : "a"(val), "Nd"(port));
}

uint8_t inb(uint16_t port) {
  uint8_t ret;
  asm volatile("inb %1, %0" : "=a"(ret) : "Nd"(port));
  return ret;
}

void init_serial() {
  outb(COM1 + 1, 0x00);// Disable all interrupts
  outb(COM1 + 3, 0x80);// Enable DLAB (set baud rate divisor)
  outb(COM1 + 0, 0x01);// Set divisor to 1 (115200 baud)
  outb(COM1 + 1, 0x00);// (hi byte)
  outb(COM1 + 3, 0x03);// 8 bits, no parity, one stop bit
  outb(COM1 + 2, 0xC7);// Enable FIFO, clear them, with 14-byte threshold
}
}// namespace

static kstd::error_code HAL_Debug_FirmwareWrite(const char* text, size_t size, size_t& transferred) noexcept {
  static bool debug_serial_initialized     = false;
  static kstd::atomic<bool> debug_writting = false;
  
  // Ensure serial port is initialized once per boot
  if (!debug_serial_initialized) {
    debug_serial_initialized = true;
    init_serial();
  }

  bool currentExpected = false;
  if (!debug_writting.compare_exchange_strong(currentExpected, true)) {
    return kernel::make_error_code(kernel::KernelError::WouldBlock);
  }

  transferred = 0;
  // Write each character in the buffer to UART COM1
  for (size_t i = 0; i < size; ++i) {
    // Wait for Transmit Holding Register Empty (Line Status Register bit 5)
    while ((inb(COM1 + 5) & 0x20) == 0) {}
    outb(COM1, static_cast<uint8_t>(text[i]));

    transferred++;
  }
  debug_writting = false;

  return {};
}

// Never reports failures through KE_Print: that path ends back here on the
// same (possibly still locked) port and recursed until the stack overflowed.
UNDOS_HAL_API_DEF void HAL_Debug_FirmwarePrint(const char* str, size_t size) noexcept {
  constexpr unsigned kMaxBusyRetries = 64;
  unsigned busyRetries               = 0;

  do {
    size_t transferred = 0;
    const auto status  = HAL_Debug_FirmwareWrite(str, size, transferred);
    if (status == kernel::KernelError::WouldBlock && !transferred) {
      // The holder may be the code this interrupted: retry briefly, then drop.
      if (++busyRetries > kMaxBusyRetries) return;
      __asm__ volatile("pause");
      continue;
    }

    if (status && (status != kernel::KernelError::BufferTooSmall || !transferred)) return;
    if (!transferred) return;

    str += transferred;
    size -= transferred;
  } while (size);
}
