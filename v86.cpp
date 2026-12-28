#include "v86.hpp"

#include <Kernel.hpp>

#include <tuple.hpp>

#include "intr.hpp"
#include "tss.hpp"
#include "v86_bios_policy.hpp"
#include "v86_bios_registers.hpp"
#include "v86_irq_tracking.hpp"
#include "v86_native_pic.hpp"
#include "v86_pic.hpp"
#include "v86_port_route.hpp"
#include "pit.hpp"
#include "v86_root.hpp"
#include "vmm.hpp"

using kernel::PhysicalAddress;
using kernel::VirtualAddress;

namespace hal::x86 {

namespace {
struct PicHalPorts {
  uint8_t read(uint16_t port) noexcept { return HAL_IO_In8(port); }
  void write(uint16_t port, uint8_t value) noexcept { HAL_IO_Out8(port, value); }
  uint32_t read_width(uint16_t port, unsigned width) noexcept {
    if (width == 1) return HAL_IO_In8(port);
    if (width == 2) return HAL_IO_In16(port);
    return HAL_IO_In32(port);
  }
  void write_width(uint16_t port, unsigned width, uint32_t value) noexcept {
    if (width == 1)
      HAL_IO_Out8(port, static_cast<uint8_t>(value));
    else if (width == 2)
      HAL_IO_Out16(port, static_cast<uint16_t>(value));
    else
      HAL_IO_Out32(port, value);
  }
};
}// namespace
template class V86PhysicalPic<PicHalPorts>;
template class V86Pic<V86PhysicalPic<PicHalPorts>>;

// Mutable v86 monitor state, owned by the active session's continuation: the
// instance lives in HAL_x86_ExecBiosInt's own stack frame, so it travels with
// the suspended continuation of the calling thread instead of being
// process-wide global state. Only the CPU-local active-session pointer below
// and the assembly entry scratch (the g_v86_* register staging words and
// g_v86_resume_esp, written by name from hal_x86_v86_enter with interrupts
// disabled) remain per CPU.
struct V86Session {
  V86IrqTracking irq_tracking{};
  PicHalPorts ports{};
  V86PhysicalPic<PicHalPorts> physical_pic{ports};
  V86Pic<V86PhysicalPic<PicHalPorts>> pic{physical_pic};
  V86InterruptWindow window{};
  bool mediated_pic{false};
  // Isolated: real IRQs are held for the kernel, the BIOS sees isolated_pic.
  bool isolated{false};
  V86IsolatedPic isolated_pic{};
  bool native_recovery_proven{false};
  uint32_t native_pic_generation{0};
  BiosCallStatus result{BiosCallStatus::Completed};
  bool timed_out{false};
  HAL_x86_BiosRegsEx* regs{nullptr};
  uint32_t saved_esp0{0};
  uint32_t virtual_if{0};
  uint16_t virtual_privileged_flags{0};
  bool trace_enabled{false};
  V86Trace trace{};
  uint16_t int15_vector_ip{0};
  uint16_t int15_vector_cs{0};
  V86Session* previous{nullptr};
};

namespace {

// Per-CPU pointer to the CPU's active v86 session (this strictly-UP HAL has
// one CPU, so the single word is CPU 0's per-CPU state -- same ownership rule
// as the hardware-interrupt depth in context.cpp). The monitor dispatchers
// (#GP/IRQ) run on the same CPU as the session they interrupt, and sessions
// are synchronous, so the pointer is only ever touched by that CPU.
V86Session* g_v86_active_session        = nullptr;
bool g_v86_claimed                      = false;
// The BIOS's channel 0 persists across calls, like the real chip would.
V86VirtualPit g_v86_virtual_pit{};
HAL_x86_BiosIntPolicy g_bios_int_policy = nullptr;

bool bios_int_allowed(uint8_t interrupt_number, const HAL_x86_BiosRegsEx& regs) noexcept {
  const auto policy = g_bios_int_policy;
  return bios_int_policy_allows(interrupt_number, regs, policy);
}

inline V86Session& v86_session() noexcept { return *g_v86_active_session; }

// The v86 stub page: a permanently-resident, identity-mapped 3-byte real-mode
// code snippet `INT n; HLT`, patched per call with the target interrupt
// number. Placed well above the IVT/BDA (0x0-0x4FF) and below any Video BIOS
// ROM shadow area typically starting at 0xC0000, deep inside conventional
// memory so it never collides with real BIOS data structures.
constexpr uint16_t V86_STUB_SEGMENT = 0x2000;// linear 0x00020000
constexpr uint16_t V86_STUB_OFFSET  = 0x0000;

// A small, separate area of the same identity-mapped low-memory segment used
// as the v86 code's own real-mode stack (SS:SP) -- large enough for the
// handful of far-call/pushf frames a BIOS routine and our INT/IRET emulation
// push while running.
constexpr uint16_t V86_STACK_SEGMENT = V86_STUB_SEGMENT;
constexpr uint16_t V86_STACK_TOP     = 0xF000;

constexpr uint32_t EFLAGS_IF       = 1u << 9;
constexpr uint32_t EFLAGS_VM       = 1u << 17;
constexpr uint32_t EFLAGS_RESERVED = 1u << 1;

inline uint32_t v86_linear(uint16_t segment, uint16_t offset) noexcept {
  return (static_cast<uint32_t>(segment) << 4) + offset;
}

inline volatile uint8_t* v86_byte_ptr(uint16_t segment, uint16_t offset) noexcept {
  return reinterpret_cast<volatile uint8_t*>(v86_linear(segment, offset));
}

inline volatile uint16_t* v86_word_ptr(uint16_t segment, uint16_t offset) noexcept {
  return reinterpret_cast<volatile uint16_t*>(v86_linear(segment, offset));
}

// Idempotently identity-maps 0x00000000-0x000FFFFF (IVT, BDA, Video BIOS
// ROM) so real BIOS code, the IVT, and our own v86 stub/stack pages can be
// addressed directly through segment:offset -> linear -> identical virtual
// address, reachable from CPL3 v86 code. Uses ensure_page_user_writable()
// rather than the generic HAL_VMM_MapPage() because this range is typically
// *already* mapped supervisor-only by the Stage 1.5 boot loader's own
// transitional identity map; HAL_VMM_MapPage() leaves already-present pages
// untouched, which would silently leave those pages inaccessible at CPL3.
// ensure_page_user_writable() instead upgrades permissions in place, and is
// itself idempotent, so repeated calls across multiple HAL_x86_ExecBiosInt
// invocations are cheap after the first.
void ensure_low_memory_identity_mapped() noexcept {
  constexpr uint32_t low_memory_end = 0x00100000;
  constexpr uint32_t page_size      = 0x1000;

  for (uint32_t addr = 0; addr < low_memory_end; addr += page_size) {
    ensure_page_user_writable(VirtualAddress(addr), PhysicalAddress(addr));
  }
}

}// namespace
}// namespace hal::x86

// [[gnu::used]] throughout: these globals are only ever referenced by name
// from the raw __asm__ text in hal_x86_v86_enter/v86_gp_stub, invisible to
// the compiler's (and LTO's) dead-code analysis, so without it they would be
// optimized away even though the linker still needs them to resolve those
// assembly stubs.
extern "C" {
[[gnu::used]] uint32_t g_v86_resume_esp = 0;

[[gnu::used]] uint32_t g_v86_eax = 0, g_v86_ebx = 0, g_v86_ecx = 0, g_v86_edx = 0, g_v86_esi = 0, g_v86_edi = 0;
[[gnu::used]] uint32_t g_v86_cs = 0, g_v86_eip = 0, g_v86_eflags = 0, g_v86_esp = 0, g_v86_ss = 0;
[[gnu::used]] uint32_t g_v86_es = 0, g_v86_ds = 0, g_v86_fs = 0, g_v86_gs = 0;
alignas(16) [[gnu::used]] uint8_t g_v86_emergency_stack[16384]{};
}

extern "C" [[noreturn, gnu::used]] void v86_emergency_panic_entry() noexcept {
  HAL_PLATFORM_Panic("v86 unreconciled interrupt state", __FILE__, __LINE__);
}

__asm__(
    ".text\n\t"
    ".global v86_emergency_panic_pivot\n\t"
    ".type v86_emergency_panic_pivot, @function\n\t"
    "v86_emergency_panic_pivot:\n\t"
    "    cli\n\t"
    "    movl $0x10, %eax\n\t"
    "    movw %ax, %ds\n\t"
    "    movw %ax, %es\n\t"
    "    movw %ax, %fs\n\t"
    "    movw %ax, %gs\n\t"
    "    movw %ax, %ss\n\t"
    "    movl $(g_v86_emergency_stack + 16384), %esp\n\t"
    "    andl $-16, %esp\n\t"
    "    call v86_emergency_panic_entry\n\t"
    "1:  cli\n\t"
    "    hlt\n\t"
    "    jmp 1b\n\t"
    ".size v86_emergency_panic_pivot, . - v86_emergency_panic_pivot\n\t");

// Pushes the v86 session's iret frame (gs, fs, ds, es, ss, esp, eflags, cs,
// eip -- reading straight from the g_v86_* globals set up by
// HAL_x86_ExecBiosInt) onto the CURRENT (caller's) kernel stack, loads the
// v86 GPRs, and `iret`s. Mirrors HAL_CPU_SwitchContext's callee-saved
// register save so that, on completion, v86_gp_dispatch can restore ESP to
// the value saved in g_v86_resume_esp and simply `ret` back here, exactly as
// if this function had returned normally.
__asm__(
    ".text\n\t"
    ".global hal_x86_v86_enter\n\t"
    ".type hal_x86_v86_enter, @function\n\t"
    "hal_x86_v86_enter:\n\t"
    // Clear NT: a loader or BIOS that leaves it set turns the iret below
    // into a task return through a null TSS back-link (#TS, error 0).
    "    pushfl\n\t"
    "    andl $~0x4000, (%esp)\n\t"
    "    popfl\n\t"
    "    pushl %ebx\n\t"
    "    pushl %esi\n\t"
    "    pushl %edi\n\t"
    "    pushl %ebp\n\t"
    "    movl %esp, g_v86_resume_esp\n\t"
    "    pushl g_v86_gs\n\t"
    "    pushl g_v86_fs\n\t"
    "    pushl g_v86_ds\n\t"
    "    pushl g_v86_es\n\t"
    "    pushl g_v86_ss\n\t"
    "    pushl g_v86_esp\n\t"
    "    pushl g_v86_eflags\n\t"
    "    pushl g_v86_cs\n\t"
    "    pushl g_v86_eip\n\t"
    "    movl g_v86_ebx, %ebx\n\t"
    "    movl g_v86_ecx, %ecx\n\t"
    "    movl g_v86_edx, %edx\n\t"
    "    movl g_v86_esi, %esi\n\t"
    "    movl g_v86_edi, %edi\n\t"
    "    movl g_v86_eax, %eax\n\t"
    "    iret\n\t"
    ".size hal_x86_v86_enter, . - hal_x86_v86_enter\n\t");

// #GP outside v86. frame = {ds, es, fs, gs, error_code, eip, cs, eflags[, esp, ss]}: a ring-3
// fault ends only the faulting process; a kernel fault panics with a report.
extern "C" [[noreturn, gnu::used]] void v86_non_v86_gp_fault(const uint32_t *segments) noexcept {
  const uint32_t ds = segments[0] & 0xFFFF, es = segments[1] & 0xFFFF;
  const uint32_t fs = segments[2] & 0xFFFF, gs = segments[3] & 0xFFFF;
  const uint32_t *frame = segments + 4;
  const uint32_t error_code = frame[0], eip = frame[1], cs = frame[2], eflags = frame[3];
  if (cs & 3) {
    KE_VMM_HandleUserFault("#GP", error_code, kernel::VirtualAddress(static_cast<VirtualAddressT>(eip)),
                           kernel::VirtualAddress(static_cast<VirtualAddressT>(frame[4])));
    __builtin_unreachable();
  }
  __asm__ volatile("cli");
  char text[200];
  size_t length = 0;
  const auto sink = [&](char value) {
    if (length < sizeof(text)) text[length++] = value;
  };
  kstd::format_dst(sink, "#VEC 0d EIP {:08x} CS {:04x} EFLAGS {:08x} ESP {:08x} Exception: 0x{:x}\r\n",
                   eip, cs, eflags, reinterpret_cast<uintptr_t>(frame + 4), error_code);
  kstd::format_dst(sink, " DS {:04x} ES {:04x} FS {:04x} GS {:04x}\r\n", ds, es, fs, gs);
  HAL_Debug_FirmwarePrint(text, length);
  HAL_PLATFORM_Panic("Unhandled Exception", __FILE__, __LINE__);
}

extern "C" [[noreturn, gnu::used]] void v86_non_v86_gp_panic(uint32_t error_code, uint32_t eip) noexcept {
  __asm__ volatile("cli");
  char text[128];
  size_t length = 0;
  const auto sink = [&](char value) {
    if (length < sizeof(text)) text[length++] = value;
  };
  kstd::format_dst(
      sink,
      "#VEC 0d EIP {:08x} Exception: 0x{:x}\r\n",
      eip, error_code);
  HAL_Debug_FirmwarePrint(text, length);
  HAL_PLATFORM_Panic("Unhandled Exception", __FILE__, __LINE__);
}

namespace hal::x86 {
namespace {

[[noreturn]] void fatal_unknown_opcode(v86_context_t& ctx, uint8_t opcode) noexcept {
  __asm__ volatile("cli");
  KE_Print("v86: unemulated opcode 0x{:x} at {:x}:{:x}",
           opcode, static_cast<uint16_t>(ctx.cs), static_cast<uint16_t>(ctx.eip));
  HAL_PLATFORM_Panic("v86 monitor: unsupported opcode", __FILE__, __LINE__);
}

// Reached when the v86 stub page's HLT is executed (i.e. the BIOS interrupt
// routine returned). Writes the final register state back into the in-flight
// HAL_x86_BiosRegs, restores the caller's esp0, and redirects control
// straight back into hal_x86_v86_enter's caller (HAL_x86_ExecBiosInt) via
// g_v86_resume_esp -- exactly the mirror image of hal_x86_v86_enter's own
// callee-saved-register save. Never returns to the raw #GP stub.
[[noreturn]] void complete_v86_session(v86_context_t& ctx) noexcept {
  v86_session().irq_tracking.complete_session();
  if (auto* regs = v86_session().result == BiosCallStatus::Completed ? v86_session().regs : nullptr) {
    store_bios_register_result(*regs, ctx.eax, ctx.ebx, ctx.ecx, ctx.edx,
                               ctx.esi, ctx.edi, static_cast<uint16_t>(ctx.es),
                               static_cast<uint16_t>(ctx.ds), static_cast<uint16_t>(ctx.fs),
                               static_cast<uint16_t>(ctx.gs),
                               v86_visible_flags(ctx.eflags, v86_session().mediated_pic ? v86_session().virtual_if != 0 : (ctx.eflags & EFLAGS_IF) != 0,
                                                 v86_session().virtual_privileged_flags));
  }

  tss_set_esp0(v86_session().saved_esp0);

  const uint32_t resume_esp = g_v86_resume_esp;
  __asm__ volatile(
      "movl %0, %%esp\n\t"
      "popl %%ebp\n\t"
      "popl %%edi\n\t"
      "popl %%esi\n\t"
      "popl %%ebx\n\t"
      "ret\n\t"
      :
      : "r"(resume_esp)
      : "memory");
  __builtin_unreachable();
}

[[noreturn]] void abort_mediated_session(v86_context_t& ctx, V86IoResult result) noexcept {
  auto& session = v86_session();
  if (result != V86IoResult::Unsupported || !session.native_recovery_proven || !native_pic_matches(session.native_pic_generation) || session.irq_tracking.reflected_depth() != 0 || !session.pic.finish()) {
    v86_emergency_panic_pivot();
  }
  session.result = BiosCallStatus::MonitorFailure;
  complete_v86_session(ctx);
}

// Delivers hardware IRQ `irq` to the BIOS handler named by the real-mode IVT
// (INT 08h-0Fh for IRQ0-7, INT 70h-77h for IRQ8-15), exactly as a real-mode
// CPU would: push FLAGS/CS/IP on the v86 stack and clear IF. The BIOS handler
// sends its own EOI through the emulated OUT path.
void reflect_irq(v86_context_t& ctx, uint32_t irq) noexcept {
  if (!v86_session().irq_tracking.begin_reflected({static_cast<uint16_t>(ctx.esp), static_cast<uint16_t>(ctx.cs),
                                                   static_cast<uint16_t>(ctx.eip)})) {
    HAL_PLATFORM_Panic("V86 reflected IRQ nesting overflow", __FILE__, __LINE__);
  }
  const uint8_t vector  = irq < 8 ? static_cast<uint8_t>(0x08 + irq)
                                  : static_cast<uint8_t>(0x70 + (irq - 8));
  const auto* ivt_entry = reinterpret_cast<const volatile uint16_t*>(static_cast<uint32_t>(vector) * 4u);

  const auto flags = v86_visible_flags(ctx.eflags, v86_session().virtual_if,
                                       v86_session().virtual_privileged_flags);

  auto sp       = static_cast<uint16_t>(ctx.esp);
  const auto ss = static_cast<uint16_t>(ctx.ss);
  sp -= 2;
  *v86_word_ptr(ss, sp) = flags;
  sp -= 2;
  *v86_word_ptr(ss, sp) = static_cast<uint16_t>(ctx.cs);
  sp -= 2;
  *v86_word_ptr(ss, sp) = static_cast<uint16_t>(ctx.eip);
  ctx.esp               = (ctx.esp & 0xFFFF0000u) | sp;

  ctx.cs                   = ivt_entry[1];
  ctx.eip                  = ivt_entry[0];
  v86_session().virtual_if = 0;
  ctx.eflags |= EFLAGS_IF;
}

// Called after the BIOS sets virtual IF again (STI/POPF/IRET).
void deliver_pending_irq(v86_context_t& ctx) noexcept {
  ctx.eflags |= EFLAGS_IF;
  uint32_t irq;
  if (v86_session().virtual_if && v86_session().irq_tracking.take_pending(irq)) {
    reflect_irq(ctx, irq);
  }
}

void deliver_mediated_irq(v86_context_t& ctx) noexcept {
  auto& session        = v86_session();
  const auto old_sp    = static_cast<uint16_t>(ctx.esp);
  const auto old_cs    = static_cast<uint16_t>(ctx.cs);
  const auto old_ip    = static_cast<uint16_t>(ctx.eip);
  const auto old_flags = v86_visible_flags(ctx.eflags, session.window.enabled,
                                           session.virtual_privileged_flags);
  V86PicDelivery delivery{};
  const auto result = session.pic.deliver(session.window, {old_sp, old_cs, old_ip}, delivery);
  if (result == V86PicDeliveryResult::Unreconciled) v86_emergency_panic_pivot();
  if (result == V86PicDeliveryResult::None) return;
  if (!session.irq_tracking.begin_reflected({old_sp, old_cs, old_ip}))
    v86_emergency_panic_pivot();
  session.virtual_if = session.window.enabled ? EFLAGS_IF : 0;
  auto sp            = old_sp;
  const auto ss      = static_cast<uint16_t>(ctx.ss);
  sp -= 2;
  *v86_word_ptr(ss, sp) = old_flags;
  sp -= 2;
  *v86_word_ptr(ss, sp) = old_cs;
  sp -= 2;
  *v86_word_ptr(ss, sp) = old_ip;
  ctx.esp               = (ctx.esp & 0xFFFF0000u) | sp;
  const auto* ivt       = reinterpret_cast<const volatile uint16_t*>(
      static_cast<uint32_t>(delivery.vector) * 4u);
  ctx.eip = ivt[0];
  ctx.cs  = ivt[1];
  ctx.eflags |= EFLAGS_IF;
}

class V86ShadowStep {
  public:
  explicit V86ShadowStep(v86_context_t& context) noexcept
      : ctx_(context), active_(v86_session().mediated_pic && v86_session().window.sti_shadow) {}
  ~V86ShadowStep() {
    if (!active_) return;
    v86_session().window.instruction_completed();
    ctx_.eflags &= ~(1u << 8);
    deliver_mediated_irq(ctx_);
  }
  bool active() const noexcept { return active_; }

  private:
  v86_context_t& ctx_;
  bool active_;
};
}// namespace

// Called before scheduling from HAL_VMM_FinalizeInit, after the v86 gate and
// kernel allocator are installed.
void init_v86_monitor() noexcept {
  struct RootOps {
    uintptr_t disable_interrupts() const noexcept { return HAL_CPU_SaveAndDisableInterrupts(); }
    void restore_interrupts(uintptr_t state) const noexcept { HAL_CPU_RestoreInterrupts(state); }
    uintptr_t current_root() const noexcept {
      return static_cast<uintptr_t>(HAL_VMM_GetCurrentTranslationRoot());
    }
    uintptr_t create_root() const noexcept {
      return static_cast<uintptr_t>(HAL_VMM_CreateAddressSpace());
    }
    void switch_root(uintptr_t root) const noexcept {
      HAL_VMM_SwitchAddressSpace(PhysicalAddress(root));
    }
    void destroy_root(uintptr_t root) const noexcept {
      HAL_VMM_DestroyAddressSpace(PhysicalAddress(root));
    }
    bool map_identity(uintptr_t address, bool user, bool uncached) const noexcept {
      auto flags = kernel::vmm::ProtectFlags::READ | kernel::vmm::ProtectFlags::WRITE;
      if (user) flags = flags | kernel::vmm::ProtectFlags::USER;
      if (uncached) flags = flags | kernel::vmm::ProtectFlags::NOCACHE;
      if (!HAL_VMM_MapPage(VirtualAddress(address), PhysicalAddress(address), flags)) return false;
      HAL_VMM_Flush(VirtualAddress(address));
      return true;
    }
    bool verify_identity(uintptr_t address, bool user, bool uncached) const noexcept {
      kernel::vmm::ProtectFlags flags{};
      if (!HAL_VMM_QueryPage(VirtualAddress(address), &flags)) return false;
      return static_cast<uintptr_t>(HAL_VMM_GetPhysicalAddress(VirtualAddress(address))) == address && kernel::vmm::has_flag(flags, kernel::vmm::ProtectFlags::WRITE) && kernel::vmm::has_flag(flags, kernel::vmm::ProtectFlags::USER) == user && kernel::vmm::has_flag(flags, kernel::vmm::ProtectFlags::NOCACHE) == uncached;
    }
  } ops;
  // The candidate is not used until all routing and emergency prerequisites
  // are available. It stays registered so new kernel PDEs propagate to it.
  extern uintptr_t g_v86_candidate_root;
  extern uintptr_t g_v86_scratch_alias;
  g_v86_candidate_root = prepare_v86_root(ops);
  if (!g_v86_candidate_root) {
    KE_Print("v86: private BIOS root preparation failed");
    return;
  }
  struct ScratchOps {
    uintptr_t reserve(size_t size) const noexcept {
      const auto region = KE_VMM_AllocateRegion(
          KE_VMM_GetKernelAddressSpace(), size,
          kernel::vmm::ProtectFlags::READ | kernel::vmm::ProtectFlags::WRITE);
      return region ? region->value : 0;
    }
    bool map(uintptr_t virt, uintptr_t phys) const noexcept {
      const auto flags = kernel::vmm::ProtectFlags::READ | kernel::vmm::ProtectFlags::WRITE;
      if (!HAL_VMM_MapPage(VirtualAddress(virt), PhysicalAddress(phys), flags)) return false;
      HAL_VMM_Flush(VirtualAddress(virt));
      return true;
    }
    bool verify(uintptr_t virt, uintptr_t phys) const noexcept {
      kernel::vmm::ProtectFlags flags{};
      return HAL_VMM_QueryPage(VirtualAddress(virt), &flags) && static_cast<uintptr_t>(HAL_VMM_GetPhysicalAddress(VirtualAddress(virt))) == phys && kernel::vmm::has_flag(flags, kernel::vmm::ProtectFlags::WRITE) && !kernel::vmm::has_flag(flags, kernel::vmm::ProtectFlags::USER) && !kernel::vmm::has_flag(flags, kernel::vmm::ProtectFlags::NOCACHE);
    }
    void unmap(uintptr_t virt) const noexcept {
      HAL_VMM_UnmapPage(VirtualAddress(virt));
      HAL_VMM_Flush(VirtualAddress(virt));
    }
    bool release(uintptr_t virt) const noexcept {
      return !KE_VMM_FreeRegion(KE_VMM_GetKernelAddressSpace(),
                                VirtualAddress(virt));
    }
  } scratch;
  const auto status = prepare_v86_scratch(scratch, g_v86_scratch_alias);
  if (status != V86ScratchStatus::Ready) {
    HAL_VMM_DestroyAddressSpace(PhysicalAddress(g_v86_candidate_root));
    g_v86_candidate_root = 0;
    if (status == V86ScratchStatus::CleanupFailed)
      KE_Print("v86: failed to release BIOS scratch region");
    KE_Print("v86: private BIOS scratch preparation failed");
    return;
  }
  KE_Print("v86: private BIOS root and scratch prepared (inactive)");
}

uintptr_t g_v86_candidate_root = 0;
uintptr_t g_v86_scratch_alias  = 0;

}// namespace hal::x86

namespace hal::x86 {
namespace {
V86PortPolicy g_v86_port_policy;
bool g_v86_port_policy_ready = false;
}// namespace

V86PortPolicy &v86_port_policy() noexcept {
  auto &policy = g_v86_port_policy;
  bool &initialised = g_v86_port_policy_ready;
  if (!initialised) {
    policy.reset_defaults();
    initialised = true;
  }
  return policy;
}

// Timer ticks an isolated BIOS call may run before it is aborted with
// MonitorFailure (0 = no limit). Runtime-adjustable via v86_set_bios_timeout.
uint32_t g_v86_bios_timeout_ticks = 200;// 2 s at the 100 Hz kernel tick

void v86_set_bios_timeout(uint32_t ticks) noexcept { g_v86_bios_timeout_ticks = ticks; }
}// namespace hal::x86


// Decodes and emulates exactly the fixed opcode set a real-mode BIOS routine
// running in v86 mode issues that trap with #GP: CLI, STI, PUSHF, POPF,
// IN/OUT (8/16/32-bit forms), REP INS/OUTS string I/O, INT n, IRET, and HLT.
// Optional prefixes: 0x66 (operand-size), 0x67 (address-size), 0xF3 (REP).
// SeaBIOS INT 13h uses e.g. `67 F3 6D` (rep insw with 32-bit EDI/ECX).
extern "C" [[gnu::used]] void v86_gp_dispatch(hal::x86::v86_context_t* ctx) noexcept {
#if defined(UNDOS_V86_TEST_EMERGENCY_NESTED)
  if (hal::x86::v86_session().trace_enabled && hal::x86::v86_session().irq_tracking.reflected_depth())
    v86_emergency_panic_pivot();
#endif
  const auto cs = static_cast<uint16_t>(ctx->cs);
  const auto ip = static_cast<uint16_t>(ctx->eip);

  // Consume a run of prefixes (order and count may vary).
  const auto prefixes                = hal::x86::v86_read_prefixes([&](uint8_t offset) {
    return *hal::x86::v86_byte_ptr(cs, static_cast<uint16_t>(ip + offset));
  });
  const uint16_t prefix_len          = prefixes.count;
  const bool has_operand_size_prefix = prefixes.operand_size;
  const bool has_address_size_prefix = prefixes.address_size;
  const bool has_rep_prefix          = prefixes.rep;

  const auto opcode_off = static_cast<uint16_t>(ip + prefix_len);
  const uint8_t opcode  = *hal::x86::v86_byte_ptr(cs, opcode_off);
  hal::x86::V86ShadowStep shadow_step{*ctx};
#if defined(UNDOS_V86_TEST_ROUTED_IO)
  if (hal::x86::v86_session().mediated_pic) {
    for (unsigned i = 0; i < 10000 && !(HAL_IO_In8(0x3fd) & 0x20); ++i) {}
    HAL_IO_Out8(0x3f8, static_cast<uint8_t>('A' + (ip & 15u)));
  }
#endif
  hal::x86::V86TraceRecord* trace_entry = nullptr;
  auto capture_trace                    = [&]() {
    auto& session = hal::x86::v86_session();
    trace_entry   = hal::x86::v86_capture_trace(session.trace, session.trace_enabled,
                                                *ctx, session.virtual_if, prefixes, opcode);
  };
  const bool has_prefix = has_operand_size_prefix;// kept name for existing IN/OUT cases
  auto set_ip           = [&](uint16_t new_ip) {
    ctx->eip = new_ip;
  };

  // Direction flag: DF=1 means decrement pointer after string ops.
  const bool decrement = (ctx->eflags & (1u << 10)) != 0;
  const auto es        = static_cast<uint16_t>(ctx->es);
  const auto ds        = static_cast<uint16_t>(ctx->ds);
  const auto dx_port   = static_cast<uint16_t>(ctx->edx);

  auto read_port = [&](uint16_t port, unsigned width) -> uint32_t {
    auto& session     = hal::x86::v86_session();
    switch (hal::x86::v86_route_port(port, session.isolated)) {
      case hal::x86::V86PortRoute::EmulatePic:
        return static_cast<uint32_t>(session.isolated_pic.read(port));
      case hal::x86::V86PortRoute::EmulatePit:
        if (port == 0x40) return static_cast<uint32_t>(hal::x86::g_v86_virtual_pit.read());
        break;
      case hal::x86::V86PortRoute::Drop:
        return static_cast<uint32_t>(0xFFFFFFFFu >> (32 - 8 * width));
      default:
        break;
    }
    uint32_t value    = 0;
    const auto result = hal::x86::v86_port_read(session.mediated_pic, session.pic, session.ports,
                                                port, width, value);
    if (result != hal::x86::V86IoResult::Ok) hal::x86::abort_mediated_session(*ctx, result);
    return value;
  };
  auto write_port = [&](uint16_t port, unsigned width, uint32_t value) {
    auto& session = hal::x86::v86_session();
    switch (hal::x86::v86_route_port(port, session.isolated)) {
      case hal::x86::V86PortRoute::EmulatePic:
        session.isolated_pic.write(port, static_cast<uint8_t>(value));
        return;
      case hal::x86::V86PortRoute::EmulatePit:
        if (hal::x86::g_v86_virtual_pit.write(port, static_cast<uint8_t>(value))) return;
        break;
      case hal::x86::V86PortRoute::Drop:
        return;
      default:
        break;
    }
    if (!session.mediated_pic && hal::x86::v86_classify_pic_port(port, width) != hal::x86::V86PicPort::Other)
      hal::x86::native_pic_invalidate();
    const auto result = hal::x86::v86_port_write(session.mediated_pic, session.pic, session.ports,
                                                 port, width, value);
    if (result != hal::x86::V86IoResult::Ok) hal::x86::abort_mediated_session(*ctx, result);
  };

  auto string_count = [&]() -> uint32_t {
    if (!has_rep_prefix) {
      return 1;
    }
    // In 16-bit v86 default address size, count is CX; 0x67 selects ECX.
    return has_address_size_prefix ? ctx->ecx : (ctx->ecx & 0xFFFFu);
  };

  auto advance_di = [&](uint32_t step) {
    if (has_address_size_prefix) {
      ctx->edi = decrement ? (ctx->edi - step) : (ctx->edi + step);
    } else {
      const auto di = static_cast<uint16_t>(ctx->edi);
      ctx->edi      = (ctx->edi & 0xFFFF0000u) | (decrement ? static_cast<uint16_t>(di - static_cast<uint16_t>(step)) : static_cast<uint16_t>(di + static_cast<uint16_t>(step)));
    }
  };

  auto advance_si = [&](uint32_t step) {
    if (has_address_size_prefix) {
      ctx->esi = decrement ? (ctx->esi - step) : (ctx->esi + step);
    } else {
      const auto si = static_cast<uint16_t>(ctx->esi);
      ctx->esi      = (ctx->esi & 0xFFFF0000u) | (decrement ? static_cast<uint16_t>(si - static_cast<uint16_t>(step)) : static_cast<uint16_t>(si + static_cast<uint16_t>(step)));
    }
  };

  auto finish_rep_count = [&](uint32_t done) {
    if (!has_rep_prefix) {
      return;
    }
    if (has_address_size_prefix) {
      ctx->ecx = ctx->ecx - done;
    } else {
      const auto cx = static_cast<uint16_t>(ctx->ecx);
      ctx->ecx      = (ctx->ecx & 0xFFFF0000u) | static_cast<uint16_t>(cx - static_cast<uint16_t>(done));
    }
  };

  auto di_offset = [&]() -> uint32_t {
    return has_address_size_prefix ? ctx->edi : (ctx->edi & 0xFFFFu);
  };
  auto si_offset = [&]() -> uint32_t {
    return has_address_size_prefix ? ctx->esi : (ctx->esi & 0xFFFFu);
  };
  auto validate_string_offset = [&](uint32_t offset, unsigned width) {
    if (hal::x86::v86_session().mediated_pic && (offset > 0xffffu || width > 0x10000u - offset))
      hal::x86::abort_mediated_session(*ctx, hal::x86::V86IoResult::Unsupported);
  };
  auto visible_flags = [&]() {
    auto& session        = hal::x86::v86_session();
    const uint32_t flags = session.mediated_pic && session.window.sti_shadow
                               ? ctx->eflags & ~(1u << 8)
                               : ctx->eflags;
    return hal::x86::v86_visible_flags(flags, session.virtual_if,
                                       session.virtual_privileged_flags);
  };
  auto deliver_enabled_irq = [&]() {
    auto& session = hal::x86::v86_session();
    if (session.mediated_pic) {
      if (!shadow_step.active()) hal::x86::deliver_mediated_irq(*ctx);
    } else {
      hal::x86::deliver_pending_irq(*ctx);
    }
  };

  switch (opcode) {
    case 0xFA:// CLI
      capture_trace();
      hal::x86::v86_session().virtual_if = 0;
      if (hal::x86::v86_session().mediated_pic) hal::x86::v86_session().window.cli();
      set_ip(static_cast<uint16_t>(ip + prefix_len + 1));
      return;

    case 0xFB:// STI
      capture_trace();
      hal::x86::v86_session().virtual_if = 1;
      if (hal::x86::v86_session().mediated_pic) {
        auto& window = hal::x86::v86_session().window;
        window.sti();
        if (window.sti_shadow) {
          const uint16_t next = static_cast<uint16_t>(ip + prefix_len + 1);
          if (!hal::x86::v86_sti_next_step_supported([&](uint8_t offset) {
                return *hal::x86::v86_byte_ptr(cs, static_cast<uint16_t>(next + offset));
              }))
            hal::x86::abort_mediated_session(*ctx, hal::x86::V86IoResult::Unsupported);
          ctx->eflags |= 1u << 8;
        }
      }
      set_ip(static_cast<uint16_t>(ip + prefix_len + 1));
      deliver_enabled_irq();
      return;

    case 0x9C: {// PUSHF
      capture_trace();
      if (hal::x86::v86_session().mediated_pic && has_prefix)
        hal::x86::abort_mediated_session(*ctx, hal::x86::V86IoResult::Unsupported);
      const auto sp                                               = static_cast<uint16_t>(ctx->esp - 2);
      const auto flags                                            = visible_flags();
      *hal::x86::v86_word_ptr(static_cast<uint16_t>(ctx->ss), sp) = flags;
      ctx->esp                                                    = sp;
      set_ip(static_cast<uint16_t>(ip + prefix_len + 1));
      return;
    }

    case 0x9D: {// POPF
      capture_trace();
      if (hal::x86::v86_session().mediated_pic && has_prefix)
        hal::x86::abort_mediated_session(*ctx, hal::x86::V86IoResult::Unsupported);
      const auto sp        = static_cast<uint16_t>(ctx->esp);
      const uint16_t flags = *hal::x86::v86_word_ptr(static_cast<uint16_t>(ctx->ss), sp);
      if (hal::x86::v86_session().mediated_pic && (flags & (1u << 8)))
        hal::x86::abort_mediated_session(*ctx, hal::x86::V86IoResult::Unsupported);
      hal::x86::v86_session().virtual_if = (flags & hal::x86::EFLAGS_IF) ? 1 : 0;
      if (hal::x86::v86_session().mediated_pic)
        hal::x86::v86_session().window.restore((flags & hal::x86::EFLAGS_IF) != 0);
      hal::x86::v86_session().virtual_privileged_flags = flags & hal::x86::V86_PRIVILEGED_FLAGS;
      ctx->eflags                                      = hal::x86::v86_restore_guest_flags(ctx->eflags, flags);
      ctx->esp                                         = static_cast<uint16_t>(sp + 2);
      set_ip(static_cast<uint16_t>(ip + prefix_len + 1));
      deliver_enabled_irq();
      return;
    }

    case 0xF4: {// HLT: BIOS routine returned, complete the call.
      capture_trace();
      if (hal::x86::v86_session().mediated_pic) {
        auto& session = hal::x86::v86_session();
        if (cs != hal::x86::V86_STUB_SEGMENT || ip != hal::x86::V86_STUB_OFFSET + 2)
          hal::x86::abort_mediated_session(*ctx, hal::x86::V86IoResult::Unsupported);
        if (!session.native_recovery_proven || !hal::x86::native_pic_matches(session.native_pic_generation) || session.irq_tracking.reflected_depth() || !session.pic.finish())
          v86_emergency_panic_pivot();
        hal::x86::complete_v86_session(*ctx);
      }
      uint32_t pending_irq;
      if (hal::x86::v86_session().irq_tracking.take_pending(pending_irq)) {
        // The PIC still holds this IRQ in service. Let the BIOS handle it
        // first; its IRET returns to this HLT, which then completes.
        hal::x86::reflect_irq(*ctx, pending_irq);
        return;
      }
      hal::x86::complete_v86_session(*ctx);
      __builtin_unreachable();
    }

    case 0xCD: {// INT n
      capture_trace();
      if (hal::x86::v86_session().mediated_pic && has_prefix)
        hal::x86::abort_mediated_session(*ctx, hal::x86::V86IoResult::Unsupported);
      hal::x86::v86_session().irq_tracking.begin_dispatch(
          hal::x86::V86IrqTracking::DispatchKind::SoftwareInt);
      const uint8_t vector  = *hal::x86::v86_byte_ptr(cs, static_cast<uint16_t>(opcode_off + 1));
      const auto* ivt_entry = reinterpret_cast<const volatile uint16_t*>(static_cast<uint32_t>(vector) * 4u);
      const auto target     = hal::x86::v86_ivt_target(ivt_entry);
      if (trace_entry) {
        trace_entry->set_int_destination(target.cs, target.ip);
      }

      const auto flags = visible_flags();

      auto sp       = static_cast<uint16_t>(ctx->esp);
      const auto ss = static_cast<uint16_t>(ctx->ss);
      sp -= 2;
      *hal::x86::v86_word_ptr(ss, sp) = flags;
      sp -= 2;
      *hal::x86::v86_word_ptr(ss, sp) = cs;
      sp -= 2;
      *hal::x86::v86_word_ptr(ss, sp) = static_cast<uint16_t>(opcode_off + 2);// return address after "INT n"
      ctx->esp                        = sp;

      ctx->cs = target.cs;
      set_ip(target.ip);
      hal::x86::v86_session().virtual_if = 0;
      if (hal::x86::v86_session().mediated_pic) hal::x86::v86_session().window.cli();
      hal::x86::v86_session().irq_tracking.end_dispatch(
          hal::x86::V86IrqTracking::DispatchKind::SoftwareInt);
      return;
    }

    case 0xCF: {// IRET
      capture_trace();
      if (hal::x86::v86_session().mediated_pic && has_prefix)
        hal::x86::abort_mediated_session(*ctx, hal::x86::V86IoResult::Unsupported);
      const auto ss            = static_cast<uint16_t>(ctx->ss);
      const auto frame         = hal::x86::v86_read_iret_frame(static_cast<uint16_t>(ctx->esp), [&](uint16_t offset) {
        return *hal::x86::v86_word_ptr(ss, offset);
      });
      const uint16_t new_ip    = frame.target.ip;
      const uint16_t new_cs    = frame.target.cs;
      const uint16_t new_flags = frame.flags;
      if (hal::x86::v86_session().mediated_pic && (new_flags & (1u << 8)))
        hal::x86::abort_mediated_session(*ctx, hal::x86::V86IoResult::Unsupported);
      if (trace_entry) {
        trace_entry->set_iret_destination(new_cs, new_ip);
      }

      ctx->esp                           = frame.sp;
      ctx->cs                            = new_cs;
      hal::x86::v86_session().virtual_if = (new_flags & hal::x86::EFLAGS_IF) ? 1 : 0;
      if (hal::x86::v86_session().mediated_pic)
        hal::x86::v86_session().window.restore((new_flags & hal::x86::EFLAGS_IF) != 0);
      hal::x86::v86_session().virtual_privileged_flags = new_flags & hal::x86::V86_PRIVILEGED_FLAGS;
      ctx->eflags                                      = hal::x86::v86_restore_guest_flags(ctx->eflags, new_flags);
      set_ip(new_ip);
      const bool reflected = hal::x86::v86_session().irq_tracking.complete_iret({static_cast<uint16_t>(ctx->esp), new_cs, new_ip});
      if (hal::x86::v86_session().mediated_pic && hal::x86::v86_session().pic.complete_iret({static_cast<uint16_t>(ctx->esp), new_cs, new_ip}) != reflected)
        v86_emergency_panic_pivot();
#if defined(UNDOS_V86_TEST_ROUTED_IO)
      if (hal::x86::v86_session().mediated_pic && reflected) {
        for (unsigned i = 0; i < 10000 && !(HAL_IO_In8(0x3fd) & 0x20); ++i) {}
        HAL_IO_Out8(0x3f8, 'R');
        v86_emergency_panic_pivot();
      }
#endif
      deliver_enabled_irq();
      return;
    }

    // IN/OUT -- 8/16-bit immediate-port and DX-port forms, plus a 32-bit
    // variant selected by the 0x66 operand-size prefix.
    case 0xE4: {// IN AL, imm8
      capture_trace();
      const uint8_t port = *hal::x86::v86_byte_ptr(cs, static_cast<uint16_t>(opcode_off + 1));
      ctx->eax           = (ctx->eax & 0xFFFFFF00u) | read_port(port, 1);
      set_ip(static_cast<uint16_t>(ip + prefix_len + 2));
      return;
    }
    case 0xE5: {// IN AX/EAX, imm8
      capture_trace();
      const uint8_t port = *hal::x86::v86_byte_ptr(cs, static_cast<uint16_t>(opcode_off + 1));
      if (has_prefix) {
        ctx->eax = read_port(port, 4);
      } else {
        ctx->eax = (ctx->eax & 0xFFFF0000u) | read_port(port, 2);
      }
      set_ip(static_cast<uint16_t>(ip + prefix_len + 2));
      return;
    }
    case 0xE6: {// OUT imm8, AL
      capture_trace();
      const uint8_t port = *hal::x86::v86_byte_ptr(cs, static_cast<uint16_t>(opcode_off + 1));
      write_port(port, 1, static_cast<uint8_t>(ctx->eax));
      set_ip(static_cast<uint16_t>(ip + prefix_len + 2));
      return;
    }
    case 0xE7: {// OUT imm8, AX/EAX
      capture_trace();
      const uint8_t port = *hal::x86::v86_byte_ptr(cs, static_cast<uint16_t>(opcode_off + 1));
      if (has_prefix) {
        write_port(port, 4, ctx->eax);
      } else {
        write_port(port, 2, static_cast<uint16_t>(ctx->eax));
      }
      set_ip(static_cast<uint16_t>(ip + prefix_len + 2));
      return;
    }
    case 0xEC: {// IN AL, DX
      capture_trace();
      const auto port = static_cast<uint16_t>(ctx->edx);
      ctx->eax        = (ctx->eax & 0xFFFFFF00u) | read_port(port, 1);
      set_ip(static_cast<uint16_t>(ip + prefix_len + 1));
      return;
    }
    case 0xED: {// IN AX/EAX, DX
      capture_trace();
      const auto port = static_cast<uint16_t>(ctx->edx);
      if (has_prefix) {
        ctx->eax = read_port(port, 4);
      } else {
        ctx->eax = (ctx->eax & 0xFFFF0000u) | read_port(port, 2);
      }
      set_ip(static_cast<uint16_t>(ip + prefix_len + 1));
      return;
    }
    case 0xEE: {// OUT DX, AL
      capture_trace();
      const auto port = static_cast<uint16_t>(ctx->edx);
      write_port(port, 1, static_cast<uint8_t>(ctx->eax));
      set_ip(static_cast<uint16_t>(ip + prefix_len + 1));
      return;
    }
    case 0xEF: {// OUT DX, AX/EAX
      capture_trace();
      const auto out_port = static_cast<uint16_t>(ctx->edx);
      if (has_prefix) {
        write_port(out_port, 4, ctx->eax);
      } else {
        write_port(out_port, 2, static_cast<uint16_t>(ctx->eax));
      }
      set_ip(static_cast<uint16_t>(ip + prefix_len + 1));
      return;
    }

    // String I/O — SeaBIOS disk transfers use `rep insw` heavily.
    case 0x6C: {// INSB
      capture_trace();
      const uint32_t n = string_count();
      for (uint32_t i = 0; i < n; ++i) {
        validate_string_offset(di_offset(), 1);
        const uint8_t val                                               = static_cast<uint8_t>(read_port(dx_port, 1));
        *hal::x86::v86_byte_ptr(es, static_cast<uint16_t>(di_offset())) = val;
        advance_di(1);
        if (hal::x86::v86_session().mediated_pic) finish_rep_count(1);
      }
      if (!hal::x86::v86_session().mediated_pic) finish_rep_count(n);
      set_ip(static_cast<uint16_t>(ip + prefix_len + 1));
      return;
    }
    case 0x6D: {// INSW / INSD
      capture_trace();
      const uint32_t width = has_operand_size_prefix ? 4u : 2u;
      const uint32_t n     = string_count();
      for (uint32_t i = 0; i < n; ++i) {
        validate_string_offset(di_offset(), width);
        if (width == 4) {
          const uint32_t val                                          = read_port(dx_port, 4);
          const auto off                                              = static_cast<uint16_t>(di_offset());
          *hal::x86::v86_byte_ptr(es, off)                            = static_cast<uint8_t>(val);
          *hal::x86::v86_byte_ptr(es, static_cast<uint16_t>(off + 1)) = static_cast<uint8_t>(val >> 8);
          *hal::x86::v86_byte_ptr(es, static_cast<uint16_t>(off + 2)) = static_cast<uint8_t>(val >> 16);
          *hal::x86::v86_byte_ptr(es, static_cast<uint16_t>(off + 3)) = static_cast<uint8_t>(val >> 24);
        } else {
          const uint16_t val                                              = static_cast<uint16_t>(read_port(dx_port, 2));
          *hal::x86::v86_word_ptr(es, static_cast<uint16_t>(di_offset())) = val;
        }
        advance_di(width);
        if (hal::x86::v86_session().mediated_pic) finish_rep_count(1);
      }
      if (!hal::x86::v86_session().mediated_pic) finish_rep_count(n);
      set_ip(static_cast<uint16_t>(ip + prefix_len + 1));
      return;
    }
    case 0x6E: {// OUTSB
      capture_trace();
      const uint32_t n = string_count();
      for (uint32_t i = 0; i < n; ++i) {
        validate_string_offset(si_offset(), 1);
        const uint8_t val = *hal::x86::v86_byte_ptr(ds, static_cast<uint16_t>(si_offset()));
        write_port(dx_port, 1, val);
        advance_si(1);
        if (hal::x86::v86_session().mediated_pic) finish_rep_count(1);
      }
      if (!hal::x86::v86_session().mediated_pic) finish_rep_count(n);
      set_ip(static_cast<uint16_t>(ip + prefix_len + 1));
      return;
    }
    case 0x6F: {// OUTSW / OUTSD
      capture_trace();
      const uint32_t width = has_operand_size_prefix ? 4u : 2u;
      const uint32_t n     = string_count();
      for (uint32_t i = 0; i < n; ++i) {
        validate_string_offset(si_offset(), width);
        if (width == 4) {
          const auto off     = static_cast<uint16_t>(si_offset());
          const uint32_t val = static_cast<uint32_t>(*hal::x86::v86_byte_ptr(ds, off)) | (static_cast<uint32_t>(*hal::x86::v86_byte_ptr(ds, static_cast<uint16_t>(off + 1))) << 8) | (static_cast<uint32_t>(*hal::x86::v86_byte_ptr(ds, static_cast<uint16_t>(off + 2))) << 16) | (static_cast<uint32_t>(*hal::x86::v86_byte_ptr(ds, static_cast<uint16_t>(off + 3))) << 24);
          write_port(dx_port, 4, val);
        } else {
          const uint16_t val = *hal::x86::v86_word_ptr(ds, static_cast<uint16_t>(si_offset()));
          write_port(dx_port, 2, val);
        }
        advance_si(width);
        if (hal::x86::v86_session().mediated_pic) finish_rep_count(1);
      }
      if (!hal::x86::v86_session().mediated_pic) finish_rep_count(n);
      set_ip(static_cast<uint16_t>(ip + prefix_len + 1));
      return;
    }

    default:
      if (hal::x86::v86_session().mediated_pic)
        hal::x86::abort_mediated_session(*ctx, hal::x86::V86IoResult::Unsupported);
      hal::x86::fatal_unknown_opcode(*ctx, opcode);
  }
}

// Hardware IRQ taken while EFLAGS.VM==1 (see the IRQ stubs in intr.cpp).
// ctx->error_code holds the IRQ line pushed by the stub.
extern "C" [[gnu::used]] void v86_irq_dispatch(hal::x86::v86_context_t* ctx) noexcept {
  const uint32_t irq = ctx->error_code;
  auto& session      = hal::x86::v86_session();
  if (session.mediated_pic) {
#if defined(UNDOS_V86_TEST_ROUTED_IO)
    for (unsigned i = 0; i < 10000 && !(HAL_IO_In8(0x3fd) & 0x20); ++i) {}
    HAL_IO_Out8(0x3f8, 'H');
#endif
    session.irq_tracking.begin_dispatch(hal::x86::V86IrqTracking::DispatchKind::HardwareIrq);
    if (irq >= 16 || session.pic.accept_irq(static_cast<uint8_t>(irq)) != hal::x86::V86PicResult::Ok)
      v86_emergency_panic_pivot();
    session.irq_tracking.end_dispatch(hal::x86::V86IrqTracking::DispatchKind::HardwareIrq);
    hal::x86::deliver_mediated_irq(*ctx);
    ctx->eflags |= hal::x86::EFLAGS_IF;
    return;
  }
  if (session.isolated) {
    if (irq == 0) {
      // Timer: acknowledge now so no later tick is blocked, count it for
      // the kernel, and advance the BIOS's own virtual PIT by the same time.
      hal::x86::native_pic_note_write();
      HAL_IO_Out8(0x20, 0x20);
      session.isolated_pic.count_tick();
      if (hal::x86::g_v86_bios_timeout_ticks &&
          session.isolated_pic.ticks() >= hal::x86::g_v86_bios_timeout_ticks &&
          session.irq_tracking.reflected_depth() == 0) {
        // Runaway firmware (e.g. a spin on an SMM result that never comes):
        // end the call with an error instead of freezing the machine.
        session.timed_out = true;
        session.result    = hal::x86::BiosCallStatus::MonitorFailure;
        hal::x86::complete_v86_session(*ctx);
      }
      hal::x86::g_v86_virtual_pit.advance(hal::x86::g_pit_divisor);
      // Virtual IRQ0 goes to the BIOS's INT 08h when it would on real
      // hardware: unmasked at the virtual PIC and interrupts enabled.
      if (session.virtual_if && session.isolated_pic.irq_unmasked(0) &&
          session.irq_tracking.reflected_depth() == 0 && hal::x86::g_v86_virtual_pit.take_irq())
        hal::x86::reflect_irq(*ctx, 0);
      return;
    }
    // Leave it in service at the real PIC (no EOI) so the device keeps its
    // state; exec_bios_int_claimed replays it into the kernel handler.
    if (irq < 16) session.isolated_pic.hold(static_cast<uint8_t>(irq));
    return;
  }
  const bool reflect = hal::x86::v86_session().irq_tracking.begin_hardware_dispatch(
      hal::x86::v86_session().virtual_if != 0, irq);
  if (reflect) {
    hal::x86::reflect_irq(*ctx, irq);
    hal::x86::v86_session().irq_tracking.end_hardware_dispatch();
    return;
  }
  // BIOS has interrupts virtually disabled: hold the IRQ (still in service
  // at the PIC) and block further ones until STI/POPF/IRET or completion.
  ctx->eflags &= ~hal::x86::EFLAGS_IF;
  hal::x86::v86_session().irq_tracking.end_hardware_dispatch();
}

extern "C" [[gnu::used]] bool v86_debug_dispatch(hal::x86::v86_context_t* ctx) noexcept {
  if (!hal::x86::g_v86_active_session) return false;
  auto& session = hal::x86::v86_session();
  uint32_t dr6;
  asm volatile("mov %%dr6, %0" : "=r"(dr6));
  constexpr uint32_t kDebugBreakpointsAndStep = 0xe00fu;
  constexpr uint32_t kSingleStep = 1u << 14;
  if (!session.mediated_pic ||
      !session.window.sti_shadow ||
      (dr6 & kDebugBreakpointsAndStep) != kSingleStep) {
    uint32_t zero = 0;
    asm volatile(
        "mov %0, %%dr0\n\t"
        "mov %0, %%dr1\n\t"
        "mov %0, %%dr2\n\t"
        "mov %0, %%dr3\n\t"
        "mov %0, %%dr7\n\t"
        :
        : "r"(zero)
        : "memory");
    asm volatile("mov %0, %%dr6" : : "r"(static_cast<uint32_t>(0xffff0ff0u)));
    session.result = hal::x86::BiosCallStatus::MonitorFailure;
    hal::x86::complete_v86_session(*ctx);
  }
  asm volatile(
      "mov %0, %%dr6"
      :
      : "r"(dr6 & ~kSingleStep));
  session.window.instruction_completed();
  ctx->eflags &= ~(1u << 8);
#if defined(UNDOS_V86_TEST_ROUTED_IO)
  for (unsigned i = 0; i < 10000 && !(HAL_IO_In8(0x3fd) & 0x20); ++i) {}
  HAL_IO_Out8(0x3f8, '!');
#endif
  hal::x86::deliver_mediated_irq(*ctx);
  return true;
}

hal::x86::BiosClaim::BiosClaim() noexcept {
  const uintptr_t state = HAL_CPU_SaveAndDisableInterrupts();
  owned_                = !g_v86_claimed && !HAL_CPU_InHardwareInterrupt();
  if (owned_) g_v86_claimed = true;
  HAL_CPU_RestoreInterrupts(state);
}

hal::x86::BiosClaim::~BiosClaim() { release(); }

void hal::x86::BiosClaim::release() noexcept {
  if (!owned_) return;
  const uintptr_t state = HAL_CPU_SaveAndDisableInterrupts();
  g_v86_claimed         = false;
  owned_                = false;
  HAL_CPU_RestoreInterrupts(state);
}

namespace hal::x86 {
namespace {
// Disk services (INT 13h, floppy INT 40h) wait for IRQ14/15/6 through their
// own handlers, so they keep IRQ reflection until virtual disk IRQs exist.
bool v86_isolate_bios_int(uint8_t interrupt_number) noexcept {
  return interrupt_number != 0x13 && interrupt_number != 0x40;
}

// Runs the kernel handler of each IRQ held during an isolated session, as if
// it had arrived now. Each handler sends its own EOI, which retires the
// in-service bit the held IRQ still occupies at the real PIC.
void v86_replay_held_irqs(uint16_t held, uint32_t ticks) noexcept {
  held &= static_cast<uint16_t>(~1u);// IRQ0 was acknowledged and counted
#define UNDOS_V86_REPLAY(n) \
  if (held & (1u << n)) __asm__ volatile("int $" #n " + 32" ::: "memory");
  UNDOS_V86_REPLAY(0) UNDOS_V86_REPLAY(1) UNDOS_V86_REPLAY(2) UNDOS_V86_REPLAY(3)
  UNDOS_V86_REPLAY(4) UNDOS_V86_REPLAY(5) UNDOS_V86_REPLAY(6) UNDOS_V86_REPLAY(7)
  UNDOS_V86_REPLAY(8) UNDOS_V86_REPLAY(9) UNDOS_V86_REPLAY(10) UNDOS_V86_REPLAY(11)
  UNDOS_V86_REPLAY(12) UNDOS_V86_REPLAY(13) UNDOS_V86_REPLAY(14) UNDOS_V86_REPLAY(15)
#undef UNDOS_V86_REPLAY
  // Then every timer tick of the call reaches the kernel clock (after the
  // held IRQs, whose in-service bits the ticks' EOIs must not retire).
  // Bounded so a runaway call can't stall here; the clock then lags.
  if (ticks > 1000) ticks = 1000;
  while (ticks--) __asm__ volatile("int $32" ::: "memory");
}

BiosCallStatus exec_bios_int_claimed(BiosClaim& claim, uint8_t interrupt_number,
                                     HAL_x86_BiosRegsEx& regs, bool release_before_trace) noexcept {
  if (!bios_int_allowed(interrupt_number, regs)) return BiosCallStatus::Unavailable;
  if (!claim.owns()) return BiosCallStatus::Busy;
  hal::x86::ensure_low_memory_identity_mapped();

  const uintptr_t caller_flags = HAL_CPU_SaveAndDisableInterrupts();
  // Patch the permanently-resident stub page: INT <interrupt_number>; HLT
  *hal::x86::v86_byte_ptr(hal::x86::V86_STUB_SEGMENT, hal::x86::V86_STUB_OFFSET + 0) = 0xCD;
  *hal::x86::v86_byte_ptr(hal::x86::V86_STUB_SEGMENT, hal::x86::V86_STUB_OFFSET + 1) = interrupt_number;
  *hal::x86::v86_byte_ptr(hal::x86::V86_STUB_SEGMENT, hal::x86::V86_STUB_OFFSET + 2) = 0xF4;

  // Session state is continuation-owned: it lives in this call's own stack
  // frame and travels with this thread's suspended continuation. Only the
  // CPU-local active-session pointer (saved/restored here for robustness
  // against a future nested session) names it.
  hal::x86::V86Session session_state;
  session_state.previous         = hal::x86::g_v86_active_session;
  hal::x86::g_v86_active_session = &session_state;

  session_state.regs          = &regs;
  session_state.trace_enabled = hal::x86::v86_trace_enabled(interrupt_number, static_cast<uint16_t>(regs.eax));
#if defined(UNDOS_V86_TEST_EMERGENCY_NESTED)
  if (session_state.trace_enabled) {
    *hal::x86::v86_byte_ptr(hal::x86::V86_STUB_SEGMENT, 0) = 0xFB;
    *hal::x86::v86_byte_ptr(hal::x86::V86_STUB_SEGMENT, 1) = 0x90;
    *hal::x86::v86_byte_ptr(hal::x86::V86_STUB_SEGMENT, 2) = 0xEB;
    *hal::x86::v86_byte_ptr(hal::x86::V86_STUB_SEGMENT, 3) = 0xFD;
  }
#endif
#if defined(UNDOS_V86_TEST_ROUTED_IO)
  if (session_state.trace_enabled) {
    // Test-only guest program: remap the virtual master, verify its mask,
    // execute STI and one instruction, then await the timer IRQ.
    constexpr uint8_t code[] = {
        0xfa, 0xba, 0x20, 0x00, 0xb0, 0x11, 0xee,
        0xba, 0x21, 0x00, 0xb0, 0x20, 0xee,
        0xb0, 0x04, 0xee, 0xb0, 0x01, 0xee,
        0xb0, 0xfe, 0xee, 0xec, 0x3c, 0xfe,
        0x75, 0x04, 0xfb, 0x90, 0xeb, 0xfe, 0xcc};
    for (uint16_t i = 0; i < sizeof(code); ++i)
      *hal::x86::v86_byte_ptr(hal::x86::V86_STUB_SEGMENT, i) = code[i];
    constexpr uint8_t irq_code[] = {0xb0, 0x20, 0xe6, 0x20, 0xcf};
    for (uint16_t i = 0; i < sizeof(irq_code); ++i)
      *hal::x86::v86_byte_ptr(hal::x86::V86_STUB_SEGMENT, static_cast<uint16_t>(0x100 + i)) = irq_code[i];
    *hal::x86::v86_word_ptr(0, 0x80) = 0x100;
    *hal::x86::v86_word_ptr(0, 0x82) = hal::x86::V86_STUB_SEGMENT;
  }
#endif
#if defined(UNDOS_V86_TEST_RECOVERY_SUCCESS) || defined(UNDOS_V86_TEST_RECOVERY_FAILURE)
  if (session_state.trace_enabled) {
#if defined(UNDOS_V86_TEST_RECOVERY_SUCCESS)
    constexpr uint8_t code[] = {0x90, 0x90, 0xf4};
#else
    // Non-PIC output occurs before an unsupported wide PIC input.
    constexpr uint8_t code[] = {0xb0, 0x7f, 0xe6, 0x80, 0xe5, 0x20};
#endif
    for (uint16_t i = 0; i < sizeof(code); ++i)
      *hal::x86::v86_byte_ptr(hal::x86::V86_STUB_SEGMENT, i) = code[i];
  }
#endif
  if (session_state.trace_enabled) {
    const auto* ivt               = reinterpret_cast<const volatile uint16_t*>(0x54u);
    const auto target             = hal::x86::v86_ivt_target(ivt);
    session_state.int15_vector_ip = target.ip;
    session_state.int15_vector_cs = target.cs;
  }
  session_state.virtual_if               = (regs.eflags & (1u << 9)) ? 1u : 0u;
  session_state.virtual_privileged_flags = static_cast<uint16_t>(regs.eflags) & hal::x86::V86_PRIVILEGED_FLAGS;
  g_v86_eax                              = regs.eax;
  g_v86_ebx                              = regs.ebx;
  g_v86_ecx                              = regs.ecx;
  g_v86_edx                              = regs.edx;
  g_v86_esi                              = regs.esi;
  g_v86_edi                              = regs.edi;

  g_v86_cs  = hal::x86::V86_STUB_SEGMENT;
  g_v86_eip = hal::x86::V86_STUB_OFFSET;
  g_v86_ss  = hal::x86::V86_STACK_SEGMENT;
  g_v86_esp = hal::x86::V86_STACK_TOP;
  g_v86_es  = regs.es ? regs.es : hal::x86::V86_STUB_SEGMENT;
  g_v86_ds  = regs.ds ? regs.ds : hal::x86::V86_STUB_SEGMENT;
  g_v86_fs  = regs.fs ? regs.fs : hal::x86::V86_STUB_SEGMENT;
  g_v86_gs  = regs.gs ? regs.gs : hal::x86::V86_STUB_SEGMENT;
  // Real IF is set so hardware IRQs reach the BIOS (e.g. Award INT 13h waits
  // for IRQ14). The IRQ stubs reflect them into the real-mode IVT; the BIOS
  // sees only the virtual IF tracked in the session's virtual_if.
  g_v86_eflags = hal::x86::EFLAGS_VM | hal::x86::EFLAGS_IF | hal::x86::EFLAGS_RESERVED | (regs.eflags & 0x0CD5u);

  // Point esp0 at a dedicated trap stack, carved out of this call's own
  // stack frame, for the duration of this nested call so a #GP raised by the
  // v86 session doesn't clobber this thread's live kernel stack; the normal
  // esp0 (maintained by the scheduler via HAL_CPU_SetKernelStack) is restored
  // once the call completes. Allocated on demand here rather than as a
  // permanently-resident global, since it is only ever needed for the
  // duration of this function.
  alignas(16) uint8_t trap_stack[4096];
  session_state.saved_esp0 = hal::x86::tss_get_esp0();
  hal::x86::tss_set_esp0(reinterpret_cast<uintptr_t>(trap_stack + sizeof(trap_stack)));

  // BIOS disk services need the IDE lines (IRQ14/15, via cascade IRQ2).
  const uint8_t saved_master_mask = HAL_IO_In8(0x21);
  const uint8_t saved_slave_mask  = HAL_IO_In8(0xA1);
#if defined(UNDOS_V86_TEST_ROUTED_IO) || defined(UNDOS_V86_TEST_RECOVERY_SUCCESS) || defined(UNDOS_V86_TEST_RECOVERY_FAILURE)
  if (session_state.trace_enabled) {
#if defined(UNDOS_V86_TEST_ROUTED_IO)
    for (unsigned i = 0; i < 10000 && !(HAL_IO_In8(0x3fd) & 0x20); ++i) {}
    HAL_IO_Out8(0x3f8, '<');
#endif
    if (session_state.pic.begin(true, saved_master_mask, saved_slave_mask) != hal::x86::V86PicBeginResult::Ready) {
#if defined(UNDOS_V86_TEST_ROUTED_IO)
      for (unsigned i = 0; i < 10000 && !(HAL_IO_In8(0x3fd) & 0x20); ++i) {}
      HAL_IO_Out8(0x3f8, '?');
#endif
      v86_emergency_panic_pivot();
    }
    session_state.window.restore(session_state.virtual_if != 0);
    session_state.mediated_pic = true;
#if defined(UNDOS_V86_TEST_RECOVERY_SUCCESS) || defined(UNDOS_V86_TEST_RECOVERY_FAILURE)
    hal::x86::native_pic_establish_boot_mode();
    if (!hal::x86::native_pic_snapshot(session_state.native_pic_generation))
      v86_emergency_panic_pivot();
    session_state.native_recovery_proven = true;
    if (session_state.pic.write(0x21, 0xff) != hal::x86::V86PicResult::Ok || session_state.pic.write(0xa1, 0xff) != hal::x86::V86PicResult::Ok)
      v86_emergency_panic_pivot();
#endif
  } else
#endif
  if (v86_isolate_bios_int(interrupt_number)) {
    // The real masks stay as the kernel set them; the BIOS gets a copy.
    session_state.isolated = true;
    session_state.isolated_pic.begin(saved_master_mask, saved_slave_mask);
    // Untrapped ports run natively on the guest's registers (SMI triggers).
    hal::x86::tss_load_io_bitmap(hal::x86::v86_port_policy());
    hal::x86::tss_enable_io_bitmap(true);
  } else {
    hal::x86::native_pic_note_write();
    HAL_IO_Out8(0x21, static_cast<uint8_t>(saved_master_mask & ~0x04u));
    HAL_IO_Out8(0xA1, static_cast<uint8_t>(saved_slave_mask & ~0xC0u));
  }
  hal_x86_v86_enter();// returns only once the v86 session has completed
  hal::x86::tss_enable_io_bitmap(false);
  if (!session_state.mediated_pic && !session_state.isolated) {
    hal::x86::native_pic_note_write();
    HAL_IO_Out8(0xA1, saved_slave_mask);
    HAL_IO_Out8(0x21, saved_master_mask);
  }
  session_state.regs             = nullptr;
  hal::x86::g_v86_active_session = session_state.previous;
  if (release_before_trace) claim.release();
  v86_replay_held_irqs(session_state.isolated_pic.held(), session_state.isolated_pic.ticks());
  HAL_CPU_RestoreInterrupts(caller_flags);
  if (session_state.timed_out)
    KE_Print("v86: INT {:02x}h AX={:04x} timed out after {} ticks; aborted", interrupt_number,
             static_cast<uint16_t>(regs.eax), session_state.isolated_pic.ticks());

  if (session_state.trace_enabled) {
    KE_Print("v86 trace: INT 15h vector {:04x}:{:04x}", session_state.int15_vector_cs,
             session_state.int15_vector_ip);
    KE_Print("v86 trace: {} record(s){}", session_state.trace.count,
             session_state.trace.truncated ? " (truncated)" : "");
    for (uint8_t i = 0; i < session_state.trace.count; ++i) {
      const auto& record = session_state.trace.records[i];
      KE_Print("v86 trace[{}] {:04x}:{:04x} prefixes {} [{:02x} {:02x} {:02x} {:02x} {:02x} {:02x}] "
               "opcode {:02x} eax {:08x} ebx {:08x} ecx {:08x} edx {:08x} esi {:08x} edi {:08x} vif {}",
               i, record.cs, record.ip, record.prefix_count, record.prefixes[0],
               record.prefixes[1], record.prefixes[2], record.prefixes[3], record.prefixes[4],
               record.prefixes[5], record.opcode, record.eax, record.ebx, record.ecx,
               record.edx, record.esi, record.edi, record.virtual_if);
      if (record.destination_valid) {
        KE_Print("v86 trace[{}] target {:04x}:{:04x} ({})", i, record.destination_cs,
                 record.destination_ip,
                 record.operation == hal::x86::V86TraceOperation::Int ? "INT" : "IRET");
      }
    }
  }
  return session_state.result;
}

BiosCallStatus exec_bios_int_claimed(BiosClaim& claim, uint8_t interrupt_number,
                                     HAL_x86_BiosRegs& regs, bool release_before_trace) noexcept {
  HAL_x86_BiosRegsEx wide{};
  wide.eax          = regs.ax;
  wide.ebx          = regs.bx;
  wide.ecx          = regs.cx;
  wide.edx          = regs.dx;
  wide.esi          = regs.si;
  wide.edi          = regs.di;
  wide.es           = regs.es;
  wide.ds           = regs.ds;
  wide.eflags       = regs.flags;
  const auto status = exec_bios_int_claimed(claim, interrupt_number, wide, release_before_trace);
  if (status == BiosCallStatus::Completed) {
    regs.ax    = static_cast<uint16_t>(wide.eax);
    regs.bx    = static_cast<uint16_t>(wide.ebx);
    regs.cx    = static_cast<uint16_t>(wide.ecx);
    regs.dx    = static_cast<uint16_t>(wide.edx);
    regs.si    = static_cast<uint16_t>(wide.esi);
    regs.di    = static_cast<uint16_t>(wide.edi);
    regs.es    = wide.es;
    regs.ds    = wide.ds;
    regs.flags = static_cast<uint16_t>(wide.eflags);
  }
  return status;
}
}// namespace

BiosCallStatus exec_bios_int(uint8_t interrupt_number, HAL_x86_BiosRegsEx& regs) noexcept {
#if defined(UNDOS_V86_TEST_RECOVERY_SUCCESS) || defined(UNDOS_V86_TEST_RECOVERY_FAILURE)
  const bool fixture = v86_trace_enabled(interrupt_number, static_cast<uint16_t>(regs.eax));
#if defined(UNDOS_V86_TEST_RECOVERY_FAILURE)
  const auto original_regs = regs;
#endif
  const auto root_before       = HAL_VMM_GetCurrentTranslationRoot();
  const uint32_t esp0_before   = tss_get_esp0();
  const uintptr_t flags_before = HAL_CPU_SaveAndDisableInterrupts();
  const uint8_t master_before  = HAL_IO_In8(0x21);
  const uint8_t slave_before   = HAL_IO_In8(0xa1);
  HAL_CPU_RestoreInterrupts(flags_before);
#endif
  BiosClaim claim;
#if defined(UNDOS_V86_TEST_BIOS_CLAIM)
  if (claim.owns() && v86_trace_enabled(interrupt_number, static_cast<uint16_t>(regs.eax))) {
    HAL_x86_BiosRegsEx nested{};
    if (exec_bios_int(0x10, nested) != BiosCallStatus::Busy)
      v86_emergency_panic_pivot();
  }
#endif
  const auto result = exec_bios_int_claimed(claim, interrupt_number, regs, true);
#if defined(UNDOS_V86_TEST_RECOVERY_SUCCESS) || defined(UNDOS_V86_TEST_RECOVERY_FAILURE)
  if (fixture) {
    const uintptr_t flags_after = HAL_CPU_SaveAndDisableInterrupts();
    const bool restored         = ((flags_before ^ flags_after) & 0x200u) == 0 && HAL_VMM_GetCurrentTranslationRoot() == root_before && tss_get_esp0() == esp0_before && HAL_IO_In8(0x21) == master_before && HAL_IO_In8(0xa1) == slave_before && !g_v86_claimed && !g_v86_active_session;
#if defined(UNDOS_V86_TEST_RECOVERY_SUCCESS)
    const bool expected = result == BiosCallStatus::Completed;
#else
    const bool expected = result == BiosCallStatus::MonitorFailure && regs.eax == original_regs.eax && regs.eflags == original_regs.eflags;
#endif
    if (!restored || !expected) v86_emergency_panic_pivot();
    HAL_CPU_RestoreInterrupts(flags_after);
    KE_Print("v86 fixture: recovered status and caller state");
  }
#endif
  return result;
}

BiosCallStatus exec_bios_int(uint8_t interrupt_number, HAL_x86_BiosRegs& regs) noexcept {
  HAL_x86_BiosRegsEx wide{};
  wide.eax          = regs.ax;
  wide.ebx          = regs.bx;
  wide.ecx          = regs.cx;
  wide.edx          = regs.dx;
  wide.esi          = regs.si;
  wide.edi          = regs.di;
  wide.es           = regs.es;
  wide.ds           = regs.ds;
  wide.eflags       = regs.flags;
  const auto result = exec_bios_int(interrupt_number, wide);
  if (result == BiosCallStatus::Completed) {
    regs.ax    = static_cast<uint16_t>(wide.eax);
    regs.bx    = static_cast<uint16_t>(wide.ebx);
    regs.cx    = static_cast<uint16_t>(wide.ecx);
    regs.dx    = static_cast<uint16_t>(wide.edx);
    regs.si    = static_cast<uint16_t>(wide.esi);
    regs.di    = static_cast<uint16_t>(wide.edi);
    regs.es    = wide.es;
    regs.ds    = wide.ds;
    regs.flags = static_cast<uint16_t>(wide.eflags);
  }
  return result;
}

BiosCallStatus exec_bios_disk_int(BiosClaim& claim, HAL_x86_BiosRegs& regs) noexcept {
  return exec_bios_int_claimed(claim, 0x13, regs, false);
}

volatile uint8_t* bios_scratch_alias() noexcept {
  return reinterpret_cast<volatile uint8_t*>(g_v86_scratch_alias);
}
}// namespace hal::x86

UNDOS_HAL_API_DEF void HAL_x86_ExecBiosInt(uint8_t interrupt_number, HAL_x86_BiosRegs& regs) noexcept {
  if (hal::x86::exec_bios_int(interrupt_number, regs) != hal::x86::BiosCallStatus::Completed)
    regs.flags |= 1u;
}

UNDOS_HAL_API_DEF HAL_x86_BiosCallStatus HAL_x86_ExecBiosIntEx(
    uint8_t interrupt_number, HAL_x86_BiosRegsEx& regs) noexcept {
  switch (hal::x86::exec_bios_int(interrupt_number, regs)) {
    case hal::x86::BiosCallStatus::Completed: return HAL_x86_BiosCallStatus::Completed;
    case hal::x86::BiosCallStatus::Busy: return HAL_x86_BiosCallStatus::Busy;
    case hal::x86::BiosCallStatus::Unavailable: return HAL_x86_BiosCallStatus::Unavailable;
    case hal::x86::BiosCallStatus::MonitorFailure: return HAL_x86_BiosCallStatus::MonitorFailure;
  }
  return HAL_x86_BiosCallStatus::Unavailable;
}

UNDOS_HAL_API_DEF bool HAL_x86_RegisterBiosIntPolicy(HAL_x86_BiosIntPolicy policy) noexcept {
  if (!policy) return false;
  const uintptr_t state = HAL_CPU_SaveAndDisableInterrupts();
  const bool accepted   = !hal::x86::g_bios_int_policy || hal::x86::g_bios_int_policy == policy;
  if (accepted) hal::x86::g_bios_int_policy = policy;
  HAL_CPU_RestoreInterrupts(state);
  return accepted;
}
