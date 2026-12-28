#include <kernel/hal_interface.hpp>

#include "tss.hpp"

// Per-CPU active hardware-IRQ continuation depth, owned by the HAL. This HAL
// is strictly uniprocessor (HAL_PLATFORM_GetCpuCount reports one CPU and no
// application processor is ever started), so the single word below *is* CPU
// 0's per-CPU state. HAL_CPU_SwitchContext saves the outgoing continuation's
// depth in its saved frame and restores the incoming one's before it resumes,
// so the value always describes the current continuation on the calling CPU;
// the scheduler never sets, clears, or infers it. An SMP-capable HAL must
// replace this with genuinely per-CPU storage indexed by the executing CPU.
extern "C" {
[[gnu::used]] uint32_t g_hal_x86_hardware_interrupt_depth = 0;
[[gnu::used]] uint32_t g_hal_x86_fpu_managed = 0;
}

namespace {
constexpr size_t x87_state_words = 27;
static_assert(x87_state_words * sizeof(uint32_t) == 108);
uint32_t initial_x87_state[x87_state_words]{};

uint32_t *initialize_x87_frame(uint32_t *sp) noexcept {
  sp -= x87_state_words;
  for (size_t i = 0; i < x87_state_words; ++i)
    sp[i] = initial_x87_state[i];
  return sp;
}
}// namespace

// Low-level x86 (i386) CPU context primitives for the platform-agnostic
// scheduler. The kernel core stores only a saved stack pointer per thread;
// here we frame new kernel stacks and swap the callee-saved register set + ESP.

UNDOS_HAL_API_DEF bool HAL_CPU_InHardwareInterrupt() noexcept {
  return g_hal_x86_hardware_interrupt_depth != 0;
}

UNDOS_HAL_API_DEF bool HAL_CPU_HasNativeFpu() noexcept {
  return g_hal_x86_fpu_managed != 0;
}

namespace hal::x86 {

void initialize_fpu(bool available) noexcept {
  constexpr uint32_t cr0_mp = 1u << 1;
  constexpr uint32_t cr0_em = 1u << 2;
  constexpr uint32_t cr0_ts = 1u << 3;
  constexpr uint32_t cr0_ne = 1u << 5;
  uint32_t cr0;
  asm volatile("mov %%cr0, %0" : "=r"(cr0));
  if (!available) {
    cr0 |= cr0_em;
    asm volatile("mov %0, %%cr0" : : "r"(cr0) : "memory");
    return;
  }
  cr0 = (cr0 & ~(cr0_em | cr0_ts)) | cr0_mp | cr0_ne;
  asm volatile("mov %0, %%cr0" : : "r"(cr0) : "memory");
  asm volatile("fninit\n\tfnsave %0\n\tfwait"
               : "=m"(initial_x87_state) : : "memory");
  g_hal_x86_fpu_managed = 1;
}

void begin_hardware_interrupt() noexcept {
  if (g_hal_x86_hardware_interrupt_depth == UINT32_MAX)
    HAL_PLATFORM_Panic("Hardware IRQ nesting depth overflow", __FILE__, __LINE__);
  ++g_hal_x86_hardware_interrupt_depth;
}

void end_hardware_interrupt() noexcept {
  if (!g_hal_x86_hardware_interrupt_depth)
    HAL_PLATFORM_Panic("Hardware IRQ nesting depth underflow", __FILE__, __LINE__);
  --g_hal_x86_hardware_interrupt_depth;
}

}// namespace hal::x86

UNDOS_HAL_API_DEF void HAL_CPU_EnableInterrupts() noexcept {
  __asm__ volatile("sti" ::: "memory");
}

UNDOS_HAL_API_DEF void HAL_CPU_DisableInterrupts() noexcept {
  __asm__ volatile("cli" ::: "memory");
}

// Build the initial kernel stack for a brand-new thread so that the first
// HAL_CPU_SwitchContext into it pops zeroed callee-saved registers and then
// "returns" (ret) into `trampoline`.
//
// Stack layout built downward from the 16-byte aligned top:
//   [top-4 ]  padding (acts as trampoline's unused return slot; keeps 16-align)
//   [top-8 ]  trampoline address        <- popped by `ret`
//   [top-12]  saved EBX (0)
//   [top-16]  saved ESI (0)
//   [top-20]  saved EDI (0)
//   [top-24]  saved EBP (0)
//   [top-28]  hardware IRQ depth (0)
//   [top-136] 108-byte x87 image       <- the returned saved stack pointer
//
// With this layout the trampoline runs with (ESP+4) 16-byte aligned, matching
// the i386 System V ABI expected at a function entry point.
UNDOS_HAL_API_DEF kernel::VirtualAddress HAL_CPU_InitThreadContext(
    kernel::VirtualAddress stack_top,
    kernel::cfunc<void()> trampoline) noexcept {
  const auto top = static_cast<uintptr_t>(stack_top.value) & ~static_cast<uintptr_t>(0xF);
  auto *sp = reinterpret_cast<uint32_t *>(top);

  *(--sp) = 0;                                                  // padding / trampoline return slot
  *(--sp) = reinterpret_cast<uintptr_t>(trampoline.fn);         // ret target -> trampoline
  *(--sp) = 0;                                                  // EBX
  *(--sp) = 0;                                                  // ESI
  *(--sp) = 0;                                                  // EDI
  *(--sp) = 0;                                                  // EBP
  *(--sp) = 0;                                                  // hardware IRQ depth

  return {reinterpret_cast<uintptr_t>(initialize_x87_frame(sp))};
}

// Tiny trampoline used as the "return address" HAL_CPU_SwitchContext lands on
// the very first time a brand-new ring-3 thread is scheduled in. It calls the
// supplied switch-completion callback on the kernel stack, then enters user
// mode through the iret frame.
extern "C" void hal_x86_ring3_entry_trampoline();
__asm__(
    ".text\n\t"
    ".global hal_x86_ring3_entry_trampoline\n\t"
    ".type hal_x86_ring3_entry_trampoline, @function\n\t"
    "hal_x86_ring3_entry_trampoline:\n\t"
    "    movl 20(%esp), %eax\n\t"
    "    testl %eax, %eax\n\t"
    "    jz 1f\n\t"
    "    subl $8, %esp\n\t"
    "    call *%eax\n\t"
    "    addl $8, %esp\n\t"
    "1:\n\t"
    "    movw 16(%esp), %ax\n\t"
    "    movw %ax, %ds\n\t"
    "    movw %ax, %es\n\t"
    "    movw %ax, %fs\n\t"
    "    movw %ax, %gs\n\t"
    "    iret\n\t"
    ".size hal_x86_ring3_entry_trampoline, . - hal_x86_ring3_entry_trampoline\n\t");

// Build a brand-new kernel stack that, once loaded via HAL_CPU_SwitchContext,
// pops zeroed callee-saved registers and then `ret`s straight into an `iret`
// that drops the CPU into ring 3 at `user_entry` with `user_stack_top` as ESP
// and interrupts enabled (matching HAL_CPU_InitThreadContext's stack shape,
// but with an iret frame beneath the trampoline instead of a plain return).
UNDOS_HAL_API_DEF kernel::VirtualAddress HAL_CPU_InitUserThreadContext(
    kernel::VirtualAddress kernel_stack_top,
    kernel::VirtualAddress user_entry,
    kernel::VirtualAddress user_stack_top,
    kernel::cfunc<void()> before_user_entry) noexcept {
  const auto top = static_cast<uintptr_t>(kernel_stack_top.value) & ~static_cast<uintptr_t>(0xF);
  auto *sp = reinterpret_cast<uint32_t *>(top);

  constexpr uint32_t user_code_selector = hal::x86::GDT_SELECTOR_USER_CODE | 3;
  constexpr uint32_t user_data_selector = hal::x86::GDT_SELECTOR_USER_DATA | 3;
  constexpr uint32_t eflags_if = 0x202;// reserved bit 1 + IF

  *(--sp) = reinterpret_cast<uintptr_t>(before_user_entry.fn);      // callback after first switch
  *(--sp) = user_data_selector;                                     // SS (ring 3)
  *(--sp) = static_cast<uint32_t>(user_stack_top.value);             // ESP (ring 3)
  *(--sp) = eflags_if;                                               // EFLAGS
  *(--sp) = user_code_selector;                                      // CS (ring 3)
  *(--sp) = static_cast<uint32_t>(user_entry.value);                 // EIP
  *(--sp) = reinterpret_cast<uintptr_t>(&hal_x86_ring3_entry_trampoline);// ret target
  *(--sp) = 0;                                                       // EBX
  *(--sp) = 0;                                                       // ESI
  *(--sp) = 0;                                                       // EDI
  *(--sp) = 0;                                                       // EBP
  *(--sp) = 0;                                                       // hardware IRQ depth

  return {reinterpret_cast<uintptr_t>(initialize_x87_frame(sp))};
}

// HAL_CPU_SwitchContext(VirtualAddress& save_sp_out, VirtualAddress load_sp)
//
// The fixed-size x87 image belongs to this HAL's stack frame, not the scheduler.
// FNSAVE resets the FPU after saving; FRSTOR loads the incoming thread's state.
__asm__(
    ".text\n\t"
    ".global HAL_CPU_SwitchContext\n\t"
    ".type HAL_CPU_SwitchContext, @function\n\t"
    "HAL_CPU_SwitchContext:\n\t"
    "    movl 4(%esp), %eax\n\t"   // eax = &save_sp_out
    "    movl 8(%esp), %edx\n\t"   // edx = load_sp
    "    pushl %ebx\n\t"
    "    pushl %esi\n\t"
    "    pushl %edi\n\t"
    "    pushl %ebp\n\t"
    "    pushl g_hal_x86_hardware_interrupt_depth\n\t"
    "    subl $108, %esp\n\t"
    "    cmpl $0, g_hal_x86_fpu_managed\n\t"
    "    je 1f\n\t"
    "    fnsave (%esp)\n\t"
    "    fwait\n\t"
    "1:\n\t"
    "    movl %esp, (%eax)\n\t"    // *save_sp_out = current ESP
    "    movl %edx, %esp\n\t"      // load incoming ESP
    "    cmpl $0, g_hal_x86_fpu_managed\n\t"
    "    je 2f\n\t"
    "    frstor (%esp)\n\t"
    "2:\n\t"
    "    addl $108, %esp\n\t"
    "    popl %eax\n\t"
    "    movl %eax, g_hal_x86_hardware_interrupt_depth\n\t"
    "    popl %ebp\n\t"
    "    popl %edi\n\t"
    "    popl %esi\n\t"
    "    popl %ebx\n\t"
    "    ret\n\t"
    ".size HAL_CPU_SwitchContext, . - HAL_CPU_SwitchContext\n\t");
