#pragma once

#include <stdint.h>

namespace hal::x86 {

constexpr uint8_t V86_TRACE_MAX_PREFIXES = 6;
constexpr uint8_t V86_TRACE_CAPACITY = 16;

struct V86Target {
  uint16_t ip;
  uint16_t cs;
};

inline V86Target v86_ivt_target(const volatile uint16_t *entry) noexcept {
  const uint16_t ip = entry[0];
  const uint16_t cs = entry[1];
  return {ip, cs};
}

struct V86IretFrame {
  V86Target target;
  uint16_t flags;
  uint16_t sp;
};

template<typename ReadWord>
V86IretFrame v86_read_iret_frame(uint16_t sp, ReadWord read_word) noexcept {
  const uint16_t ip = read_word(sp);
  sp = static_cast<uint16_t>(sp + 2);
  const uint16_t cs = read_word(sp);
  sp = static_cast<uint16_t>(sp + 2);
  const uint16_t flags = read_word(sp);
  sp = static_cast<uint16_t>(sp + 2);
  return {{ip, cs}, flags, sp};
}

struct V86Prefixes {
  uint8_t bytes[V86_TRACE_MAX_PREFIXES]{};
  uint8_t count = 0;
  bool operand_size = false;
  bool address_size = false;
  bool rep = false;
};

template<typename ReadByte>
V86Prefixes v86_read_prefixes(ReadByte read_byte) noexcept {
  V86Prefixes result{};
  for (uint8_t i = 0; i < V86_TRACE_MAX_PREFIXES; ++i) {
    const uint8_t b = read_byte(result.count);
    if (b == 0x66) {
      result.operand_size = true;
    } else if (b == 0x67) {
      result.address_size = true;
    } else if (b == 0xF2 || b == 0xF3) {
      result.rep = true;
    } else {
      break;
    }
    result.bytes[result.count++] = b;
  }
  return result;
}

enum class V86TraceOperation : uint8_t {
  Other,
  Int,
  Iret,
};

struct V86TraceRecord {
  uint16_t cs = 0;
  uint16_t ip = 0;
  uint8_t prefixes[V86_TRACE_MAX_PREFIXES]{};
  uint8_t prefix_count = 0;
  uint8_t opcode = 0;
  uint8_t virtual_if = 0;
  V86TraceOperation operation = V86TraceOperation::Other;
  uint8_t destination_valid = 0;
  uint16_t destination_cs = 0;
  uint16_t destination_ip = 0;
  uint32_t eax = 0;
  uint32_t ebx = 0;
  uint32_t ecx = 0;
  uint32_t edx = 0;
  uint32_t esi = 0;
  uint32_t edi = 0;

  void set_prefixes(const uint8_t *accepted, uint8_t count) noexcept {
    prefix_count = count < V86_TRACE_MAX_PREFIXES ? count : V86_TRACE_MAX_PREFIXES;
    for (uint8_t i = 0; i < V86_TRACE_MAX_PREFIXES; ++i) {
      prefixes[i] = i < prefix_count ? accepted[i] : 0;
    }
  }

  void set_int_destination(uint16_t target_cs, uint16_t target_ip) noexcept {
    operation = V86TraceOperation::Int;
    destination_valid = 1;
    destination_cs = target_cs;
    destination_ip = target_ip;
  }

  void set_iret_destination(uint16_t target_cs, uint16_t target_ip) noexcept {
    operation = V86TraceOperation::Iret;
    destination_valid = 1;
    destination_cs = target_cs;
    destination_ip = target_ip;
  }
};
static_assert(sizeof(V86TraceRecord) <= 64);

struct V86Trace {
  V86TraceRecord records[V86_TRACE_CAPACITY]{};
  uint8_t count = 0;
  bool truncated = false;

  V86TraceRecord *append(const V86TraceRecord &record) noexcept {
    if (count == V86_TRACE_CAPACITY) {
      truncated = true;
      return nullptr;
    }
    records[count] = record;
    return &records[count++];
  }
};

template<typename Context>
V86TraceRecord *v86_capture_trace(V86Trace &trace, bool enabled, const Context &ctx,
                                  uint32_t virtual_if, const V86Prefixes &prefixes,
                                  uint8_t opcode) noexcept {
  if (!enabled) {
    return nullptr;
  }
  V86TraceRecord record{};
  record.cs = static_cast<uint16_t>(ctx.cs);
  record.ip = static_cast<uint16_t>(ctx.eip);
  record.set_prefixes(prefixes.bytes, prefixes.count);
  record.opcode = opcode;
  record.virtual_if = virtual_if != 0;
  record.eax = ctx.eax;
  record.ebx = ctx.ebx;
  record.ecx = ctx.ecx;
  record.edx = ctx.edx;
  record.esi = ctx.esi;
  record.edi = ctx.edi;
  return trace.append(record);
}

constexpr bool v86_trace_enabled(uint8_t, uint16_t) noexcept {
#if defined(UNDOS_V86_TRACE_ALL) || defined(UNDOS_V86_TEST_BIOS_CLAIM) || \
    defined(UNDOS_V86_TEST_EMERGENCY_NESTED) || \
    defined(UNDOS_V86_TEST_RECOVERY_SUCCESS) || defined(UNDOS_V86_TEST_RECOVERY_FAILURE) || \
    defined(UNDOS_V86_TEST_ROUTED_IO)
  return true;
#else
  return false;
#endif
}

}// namespace hal::x86
