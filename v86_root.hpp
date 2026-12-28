#pragma once

#include <stddef.h>
#include <stdint.h>

namespace hal::x86 {

// The private root is not an admission token. Routing, panic and scratch
// prerequisites must also be established before it can run firmware.
template<typename Ops>
uintptr_t prepare_v86_root(Ops &ops) noexcept {
  const uintptr_t state = ops.disable_interrupts();
  const uintptr_t previous = ops.current_root();
  const uintptr_t root = ops.create_root();
  if (!root) {
    ops.restore_interrupts(state);
    return 0;
  }
  ops.switch_root(root);
  bool ok = true;
  constexpr uintptr_t page_size = 4096;
  constexpr uintptr_t identity_end = 16u * 1024u * 1024u;
  constexpr uintptr_t real_mode_end = 0x110000;
  for (uintptr_t address = 0; address < identity_end; address += page_size) {
    const bool user = address < real_mode_end;
    const bool uncached = address >= 0xa0000 && address < 0xc0000;
    if (!ops.map_identity(address, user, uncached)) {
      ok = false;
      break;
    }
  }
  if (ok) {
    for (uintptr_t address = 0; address < identity_end; address += page_size) {
      const bool user = address < real_mode_end;
      const bool uncached = address >= 0xa0000 && address < 0xc0000;
      if (!ops.verify_identity(address, user, uncached)) {
        ok = false;
        break;
      }
    }
  }
  ops.switch_root(previous);
  if (!ok) ops.destroy_root(root);
  ops.restore_interrupts(state);
  return ok ? root : 0;
}

enum class V86ScratchStatus : uint8_t { Ready, ReserveFailed, MapFailed, CleanupFailed };

template<typename Ops>
V86ScratchStatus prepare_v86_scratch(Ops &ops, uintptr_t &alias) noexcept {
  constexpr uintptr_t page_size = 4096;
  constexpr uintptr_t physical_start = 0x10000;
  constexpr size_t pages = 9;
  alias = ops.reserve(pages * page_size);
  if (!alias) return V86ScratchStatus::ReserveFailed;
  size_t mapped = 0;
  for (; mapped < pages; ++mapped) {
    if (!ops.map(alias + mapped * page_size, physical_start + mapped * page_size))
      break;
  }
  bool verified = mapped == pages;
  if (verified) {
    for (size_t i = 0; i < pages; ++i) {
      if (!ops.verify(alias + i * page_size, physical_start + i * page_size)) {
        verified = false;
        break;
      }
    }
  }
  if (verified) return V86ScratchStatus::Ready;
  for (size_t i = 0; i < mapped; ++i) ops.unmap(alias + i * page_size);
  const bool freed = ops.release(alias);
  alias = 0;
  return freed ? V86ScratchStatus::MapFailed : V86ScratchStatus::CleanupFailed;
}

}// namespace hal::x86
