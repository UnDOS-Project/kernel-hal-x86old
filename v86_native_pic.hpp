#pragma once

#include <stdint.h>

namespace hal::x86 {

// Only proves the history of kernel-controlled writers. Platform firmware,
// chipset aliases and the execution environment require separate proof.
class NativePicHistory {
 public:
  void establish_boot_mode() noexcept {
    if (advance()) known_ = true;
  }
  void note_native_write() noexcept { (void) advance(); }
  void invalidate() noexcept {
    known_ = false;
    (void) advance();
  }
  bool snapshot(uint32_t &generation) const noexcept {
    if (!known_) return false;
    generation = generation_;
    return true;
  }
  bool matches(uint32_t generation) const noexcept {
    return known_ && generation == generation_;
  }

 private:
  bool advance() noexcept {
    if (generation_ == UINT32_MAX) {
      known_ = false;
      return false;
    }
    ++generation_;
    return true;
  }

  uint32_t generation_ = 0;
  bool known_ = false;
};

// All functions save/restore IF and are UP-only.
void native_pic_establish_boot_mode() noexcept;
void native_pic_note_write() noexcept;
void native_pic_invalidate() noexcept;
bool native_pic_snapshot(uint32_t &generation) noexcept;
bool native_pic_matches(uint32_t generation) noexcept;

}// namespace hal::x86
