#pragma once

#include <stdint.h>

// Port routing and the isolated virtual 8259 pair for v86 BIOS calls.
//
// Every IN/OUT a BIOS routine executes traps into the monitor; the route
// decides what happens to it. In an isolated session the BIOS never sees the
// real interrupt controller: real IRQs that arrive during the call stay
// un-acknowledged at the real PIC and are recorded, then replayed into the
// kernel's own handlers once the call ends. The BIOS talks to V86IsolatedPic
// instead, so its EOIs and mask writes can't disturb the kernel's state.
namespace hal::x86 {

enum class V86PortRoute : uint8_t {
  PassThrough,        // plain IN/OUT on the real port
  EmulatePic,         // virtual 8259 (isolated sessions only)
  EmulatePit,         // virtual 8254 channel 0 (isolated sessions only)
  Drop,               // write ignored, read returns 0xFF (owned by a kernel driver)
};

inline bool v86_is_pic_port(uint16_t port) noexcept {
  return port == 0x20 || port == 0x21 || port == 0xA0 || port == 0xA1;
}

// Runtime-configurable port policy for isolated v86 sessions. Ports with a
// non-PassThrough route trap into the monitor; every other port is allowed in
// the TSS I/O permission bitmap, so the guest's own IN/OUT reaches hardware
// with the guest's registers live. That is what firmware SMI triggers (ThinkPad
// `OUT DX` to 15EEh, HP `OUT E0h` with EDI=BEEF0000h, ...) expect: SMM reads and
// rewrites the interrupted registers. Future DOS-program VMs and virtual
// devices (e.g. a Sound Blaster at 22xh) add routes with set_route().
class V86PortPolicy {
 public:
  void reset_defaults() noexcept {
    for (auto &r: routes_) r = V86PortRoute::PassThrough;
    for (auto &w: hint_) w = 0;
    set_route(0x20, 0x21, V86PortRoute::EmulatePic);
    set_route(0xA0, 0xA1, V86PortRoute::EmulatePic);
    // Channel 0 drives the kernel clock; the BIOS gets its own copy. Port 43h
    // goes to the model too, which forwards commands for channels 1/2.
    set_route(0x40, 0x40, V86PortRoute::EmulatePit);
    set_route(0x43, 0x43, V86PortRoute::EmulatePit);
    // Floppy DOR: the BIOS INT 08h motor timeout would switch the kernel
    // FDC driver's motor off.
    set_route(0x3F2, 0x3F2, V86PortRoute::Drop);
    generation_++;
  }

  // Routes are only kept for ports below 400h (the ISA decode range every
  // emulated device lives in); higher ports always pass through.
  void set_route(uint16_t first, uint16_t last, V86PortRoute route) noexcept {
    for (uint32_t p = first; p <= last; ++p) {
      if (p >= kRoutedPorts) break;
      routes_[p] = route;
      if (route != V86PortRoute::PassThrough) hint_[p >> 5] |= 1u << (p & 31);
      else hint_[p >> 5] &= ~(1u << (p & 31));
    }
    generation_++;
  }

  V86PortRoute route(uint16_t port) const noexcept {
    return port < kRoutedPorts ? routes_[port] : V86PortRoute::PassThrough;
  }
  bool trapped(uint16_t port) const noexcept {
    return port < kRoutedPorts && (hint_[port >> 5] & (1u << (port & 31)));
  }
  uint32_t generation() const noexcept { return generation_; }

  // Fills an x86 I/O permission bitmap (bit set = trap) of `bytes` bytes.
  void build_bitmap(uint8_t *bitmap, uint32_t bytes) const noexcept {
    for (uint32_t i = 0; i < bytes; ++i) bitmap[i] = 0;
    for (uint32_t p = 0; p < kRoutedPorts && (p >> 3) < bytes; ++p)
      if (trapped(static_cast<uint16_t>(p))) bitmap[p >> 3] |= static_cast<uint8_t>(1u << (p & 7));
  }

 private:
  static constexpr uint32_t kRoutedPorts = 0x400;
  V86PortRoute routes_[kRoutedPorts]{};
  uint32_t hint_[kRoutedPorts / 32]{};
  uint32_t generation_{0};
};

V86PortPolicy &v86_port_policy() noexcept;
// Ticks an isolated BIOS call may run before it is aborted (0 = no limit).
void v86_set_bios_timeout(uint32_t ticks) noexcept;

// Non-isolated sessions (disk INT 13h/40h) keep every port trapped and see
// the real hardware; isolated sessions follow the policy.
inline V86PortRoute v86_route_port(uint16_t port, bool isolated) noexcept {
  return isolated ? v86_port_policy().route(port) : V86PortRoute::PassThrough;
}

// Minimal 8259 pair model: masks, the ICW1..ICW4 init sequence and OCW3
// register selection. No virtual IRQs are raised yet, so IRR/ISR read as 0
// and EOIs are accepted and dropped.
class V86IsolatedPic {
 public:
  void begin(uint8_t master_mask, uint8_t slave_mask) noexcept {
    chips_[0] = Chip{master_mask};
    chips_[1] = Chip{slave_mask};
    held_     = 0;
    ticks_    = 0;
  }

  uint8_t read(uint16_t port) noexcept {
    Chip &chip = chips_[port >= 0xA0 ? 1 : 0];
    if (port & 1) return chip.mask;
    return 0;// IRR or ISR (OCW3 select): nothing virtual pending or in service
  }

  void write(uint16_t port, uint8_t value) noexcept {
    Chip &chip = chips_[port >= 0xA0 ? 1 : 0];
    if (port & 1) {
      if (chip.init_left) {
        if (--chip.init_left == 0 && chip.need_icw4) {
          chip.need_icw4 = false;
          chip.init_left = 1;
        }
        return;
      }
      chip.mask = value;
      return;
    }
    if (value & 0x10) {// ICW1: ICW2, ICW3 follow (ICW3 is skipped when SNGL)
      chip.init_left = (value & 0x02) ? 1 : 2;
      chip.need_icw4 = (value & 0x01) != 0;
      chip.mask      = 0;
    }
    // OCW2 (EOI) and OCW3 (register select) need no state with no virtual IRQs.
  }

  void hold(uint8_t irq) noexcept { held_ |= static_cast<uint16_t>(1u << irq); }
  uint16_t held() const noexcept { return held_; }
  // IRQ0 is acknowledged on arrival and counted instead of held, so a long
  // BIOS call doesn't block every later tick behind one in-service bit.
  void count_tick() noexcept { ++ticks_; }
  uint32_t ticks() const noexcept { return ticks_; }
  bool irq_unmasked(uint8_t irq) const noexcept {
    if (irq >= 8) return !(chips_[1].mask & (1u << (irq - 8))) && !(chips_[0].mask & 0x04);
    return !(chips_[0].mask & (1u << irq));
  }

 private:
  struct Chip {
    uint8_t mask{0xFF};
    uint8_t init_left{0};
    bool need_icw4{false};
  };
  Chip chips_[2]{};
  uint16_t held_{0};
  uint32_t ticks_{0};
};

// 8254 channel 0 as the BIOS sees it. Its clock is advanced by the kernel's
// real ticks (in PIT input clocks), so virtual IRQ0 fires at the rate the
// BIOS programmed (18.2 Hz by default) while the real PIT keeps the kernel's
// rate. Commands for channels 1 and 2 are forwarded to the hardware.
class V86VirtualPit {
 public:
  static constexpr uint32_t kMaxBacklog = 4;// virtual IRQ0s kept while masked/CLI

  // Returns false when the write is for channel 1/2 and must reach hardware.
  bool write(uint16_t port, uint8_t value) noexcept {
    if (port == 0x43) {
      if ((value >> 6) != 0) return false;
      const uint8_t access = (value >> 4) & 3;
      if (access == 0) {// counter latch
        latch_       = current();
        latched_     = true;
        read_hi_     = false;
        return true;
      }
      access_   = access;
      write_hi_ = false;
      read_hi_  = false;
      return true;
    }
    if (access_ == 1 || (access_ == 3 && !write_hi_)) {
      reload_ = static_cast<uint16_t>((reload_ & 0xFF00u) | value);
      if (access_ == 3) {
        write_hi_ = true;
        return true;
      }
    } else {
      reload_   = static_cast<uint16_t>((reload_ & 0x00FFu) | (value << 8));
      write_hi_ = false;
    }
    clocks_ = 0;
    return true;
  }

  uint8_t read() noexcept {
    const uint16_t value = latched_ ? latch_ : current();
    const bool hi        = access_ == 2 || (access_ == 3 && read_hi_);
    if (access_ == 3) read_hi_ = !read_hi_;
    if (!read_hi_ || access_ != 3) latched_ = false;
    return hi ? static_cast<uint8_t>(value >> 8) : static_cast<uint8_t>(value);
  }

  void advance(uint32_t clocks) noexcept {
    clocks_ += clocks;
    const uint32_t period = divisor();
    while (clocks_ >= period) {
      clocks_ -= period;
      if (pending_ < kMaxBacklog) ++pending_;
    }
  }

  bool take_irq() noexcept {
    if (!pending_) return false;
    --pending_;
    return true;
  }

 private:
  uint32_t divisor() const noexcept { return reload_ ? reload_ : 0x10000u; }
  uint16_t current() const noexcept { return static_cast<uint16_t>(divisor() - clocks_); }

  uint16_t reload_{0};// 0 = 65536, the BIOS default
  uint32_t clocks_{0};
  uint32_t pending_{0};
  uint16_t latch_{0};
  uint8_t access_{3};
  bool write_hi_{false};
  bool read_hi_{false};
  bool latched_{false};
};

}// namespace hal::x86
