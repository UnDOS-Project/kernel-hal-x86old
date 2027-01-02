
#include "intr.hpp"

#include <kernel/dispatch.hpp>
#include <kernel/hal_interface.hpp>
#include <kernel/kobject/KInterruptServiceRoutineObject.hpp>
#include <kernel/syscall.hpp>
#include <kernel/scheduler.hpp>
#include <kernel/time.hpp>
#include <kernel/virtual_memory.hpp>

#include "__tuple/ignore.hpp"
#include "kernel/konsole.hpp"
#include "strfmt.hpp"
#include "structs.hpp"
#include "tss.hpp"
#include "v86.hpp"
#include "firmware_internal.hpp"
#include "v86_native_pic.hpp"

namespace hal::x86 {
using uword_t = unsigned int;

static ISR<256> idt;
static constexpr uint16_t KERNEL_GDT_SELECTOR = 0x8;

// An array of pointers to our KINTERRUPT-style objects for hardware lines (IRQs 0-15)
// Remapped to vectors 32 through 47. Only entry 0 (the PIT clock hook, invoked
// directly by pit_irq_handler) ever stores an ISR pointer; non-timer lines are
// dispatched through KE_DISPATCH_EnqueueInterrupt records, so for IRQ1-15 only
// the occupancy flags below are kept -- storing a raw ISR pointer there would
// dangle as soon as a shared line's first handler disconnects while others
// remain (the HAL stays connected until the final handler leaves).
static kstd::array<kernel::KInterruptServiceRoutineObject *, 16> g_hardware_interrupts;
static kstd::array<bool, 16> g_hardware_interrupt_connected;
static NativePicHistory g_native_pic_history;

void native_pic_establish_boot_mode() noexcept {
  const uintptr_t state = HAL_CPU_SaveAndDisableInterrupts();
  g_native_pic_history.establish_boot_mode();
  HAL_CPU_RestoreInterrupts(state);
}
void native_pic_note_write() noexcept {
  const uintptr_t state = HAL_CPU_SaveAndDisableInterrupts();
  g_native_pic_history.note_native_write();
  HAL_CPU_RestoreInterrupts(state);
}
void native_pic_invalidate() noexcept {
  const uintptr_t state = HAL_CPU_SaveAndDisableInterrupts();
  g_native_pic_history.invalidate();
  HAL_CPU_RestoreInterrupts(state);
}
bool native_pic_snapshot(uint32_t &generation) noexcept {
  const uintptr_t state = HAL_CPU_SaveAndDisableInterrupts();
  const bool known = g_native_pic_history.snapshot(generation);
  HAL_CPU_RestoreInterrupts(state);
  return known;
}
bool native_pic_matches(uint32_t generation) noexcept {
  const uintptr_t state = HAL_CPU_SaveAndDisableInterrupts();
  const bool matches = g_native_pic_history.matches(generation);
  HAL_CPU_RestoreInterrupts(state);
  return matches;
}

// Helper to tell the PIC chips that we finished handling an interrupt
inline void pic_send_eoi(uint8_t irq_line) noexcept {
  native_pic_note_write();
  if (irq_line >= 8) {
    asm volatile("outb %0, %1" ::"a"(static_cast<uint8_t>(0x20)), "Nd"(static_cast<uint16_t>(0xA0)));// Slave PIC
  }
  asm volatile("outb %0, %1" ::"a"(static_cast<uint8_t>(0x20)), "Nd"(static_cast<uint16_t>(0x20)));// Master PIC
}

// Low-level hardware configuration to remap the PIC away from CPU Exceptions
void remap_pic() noexcept {
  native_pic_invalidate();
  // ICW1: Start initialization in cascade mode
  asm volatile("outb %0, %1" ::"a"(static_cast<uint8_t>(0x11)), "Nd"(static_cast<uint16_t>(0x20)));
  asm volatile("outb %0, %1" ::"a"(static_cast<uint8_t>(0x11)), "Nd"(static_cast<uint16_t>(0xA0)));

  // ICW2: Vector Offsets. Map Master PIC to 0x20 (32) and Slave to 0x28 (40)
  asm volatile("outb %0, %1" ::"a"(static_cast<uint8_t>(0x20)), "Nd"(static_cast<uint16_t>(0x21)));
  asm volatile("outb %0, %1" ::"a"(static_cast<uint8_t>(0x28)), "Nd"(static_cast<uint16_t>(0xA1)));

  // ICW3: Tell Master PIC that there is a slave PIC at IRQ2 (0x04)
  asm volatile("outb %0, %1" ::"a"(static_cast<uint8_t>(0x04)), "Nd"(static_cast<uint16_t>(0x21)));
  // Tell Slave PIC its cascade identity (0x02)
  asm volatile("outb %0, %1" ::"a"(static_cast<uint8_t>(0x02)), "Nd"(static_cast<uint16_t>(0xA1)));

  // ICW4: Set 8086 mode
  asm volatile("outb %0, %1" ::"a"(static_cast<uint8_t>(0x01)), "Nd"(static_cast<uint16_t>(0x21)));
  asm volatile("outb %0, %1" ::"a"(static_cast<uint8_t>(0x01)), "Nd"(static_cast<uint16_t>(0xA1)));

  // Interrupt masks (IMR). Every hardware line now gets a real IDT stub
  // (hw_irq_handler<IRQ> below) that no-ops when nothing is connected, so
  // there is no longer a need to keep lines masked "just in case" -- a
  // driver unmasks its own line on demand via HAL_INTR_ConnectInterrupt.
  // Unmask only IRQ0 (PIT, always running) and the cascade line (IRQ2,
  // required for any slave-PIC line 8-15 to ever reach the CPU); mask
  // everything else by default.
  //   Master mask 0xFA = 1111 1010b -> IRQ0,2 enabled, IRQ1,3-7 masked.
  //   Slave  mask 0xFF -> IRQ8-15 all masked.
  asm volatile("outb %0, %1" ::"a"(static_cast<uint8_t>(0xFA)), "Nd"(static_cast<uint16_t>(0x21)));
  asm volatile("outb %0, %1" ::"a"(static_cast<uint8_t>(0xFF)), "Nd"(static_cast<uint16_t>(0xA1)));
}

// Vector 32: The System PIT Timer (IRQ 0)
[[gnu::interrupt]] void pit_irq_handler(stack_frame *stub) {
  begin_hardware_interrupt();
  // hal_x86_irq_stub_0 calls this through a kernel frame of its own. The frame
  // of the interrupted code is above the four segment registers it saved.
  const auto *f = reinterpret_cast<const stack_frame *>(reinterpret_cast<const uint32_t *>(stub + 1) + 4);
  // Ring 3 and virtual-8086 code are both user mode; V86 frames carry a
  // real-mode CS whose low bits are not a privilege level.
  constexpr uint32_t kEflagsVm = 1u << 17;
  const bool user = (f->eflags & kEflagsVm) || (f->cs & 3) == 3;
  KE_SCHED_ChargeTimerTick(user ? kernel::InterruptedMode::User
                                : kernel::InterruptedMode::Kernel);

  // 1. Acknowledge the hardware first. KE_TIME_UpdateSystemTime may perform a
  //    scheduler context switch and not return to this handler until this
  //    thread is rescheduled, so the EOI (and any clock driver work) must have
  //    already happened.
  pic_send_eoi(0);

  // Deferred kill: a user thread of an exiting process retires here instead
  // of returning to ring 3. The interrupt frame is abandoned, so the IRQ
  // depth is closed first.
  if (user && KE_SCHED_IsExitPending()) {
    end_hardware_interrupt();
    KE_SCHED_RetireIfExiting();
  }

  // 2. Clear down any registered drivers listening to the clock via kinterrupt_t
  if (g_hardware_interrupts[0]) {
    auto *intro_obj = g_hardware_interrupts[0];
    intro_obj->service_routine(intro_obj, intro_obj->service_context);
  }

  // 3. Call the executive kernel timekeeper (drives preemption). This may switch
  //    away to another thread; control resumes here when we are scheduled again.
  KE_TIME_UpdateSystemTime();
  end_hardware_interrupt();
}

// GCC interrupt gates cannot call aggregate-returning functions directly.
[[gnu::noinline, gnu::noclone]] static void enqueue_interrupt(const kernel::HalInterruptRecord &record) noexcept {
  (void) KE_DISPATCH_EnqueueInterrupt(record);
}

// Vectors 33-47: Generic Hardware IRQ 1-15 Dispatchers.
//
// IRQ0 keeps its bespoke pit_irq_handler above (EOI first, then
// KE_TIME_UpdateSystemTime, preserved verbatim). Every other hardware line
// shares this template-instantiated stub: acknowledge the PIC(s) immediately,
// capture an interrupt record, push it to the kernel dispatch service, and
// return immediately without running driver routines inside the IDT gate.
template<uint8_t IRQ>
[[gnu::interrupt]] void hw_irq_handler(stack_frame *f) {
  kstd::ignore = f;
  begin_hardware_interrupt();
  pic_send_eoi(IRQ);

  kernel::HalInterruptRecord record{};
  record.vector = 32 + IRQ;
  record.irq = IRQ;
  record.timestamp = 0;
  record.flags = 0;
  enqueue_interrupt(record);
  end_hardware_interrupt();
}

// [Exception and Page Fault Handlers remain exactly as you wrote them]
[[gnu::interrupt]] void interrupt_handler(stack_frame *f) {
  __asm__ volatile("cli");
  KE_Print("Unhandled Interrupt/Exception at EIP: 0x{:x}", f->eip);
  HAL_PLATFORM_Panic("Unhandled Interrupt/Exception", __FILE__, __LINE__);
}
template<uint8_t VEC>
[[gnu::interrupt]] void vector_handler(stack_frame *f) {
  __asm__ volatile("cli");
  if (f->cs & 3) {
    // Ring 3: the program's bug. The CPU pushed the user ESP after EFLAGS.
    const auto *words = reinterpret_cast<const uword_t *>(f);
    char name[8] = {'#', 'V', 'E', 'C', ' ', "0123456789abcdef"[VEC >> 4], "0123456789abcdef"[VEC & 15], 0};
    KE_VMM_HandleUserFault(name, 0, kernel::VirtualAddress(static_cast<VirtualAddressT>(f->eip)),
                           kernel::VirtualAddress(static_cast<VirtualAddressT>(words[3])));
  }
  KE_Print("#VEC {:02x} EIP {:08x} CS {:04x}", VEC, f->eip, f->cs);
  HAL_PLATFORM_Panic("Unhandled Interrupt/Exception", __FILE__, __LINE__);
}

template<uint8_t... V>
static void set_vector_handlers(kstd::integer_sequence<uint8_t, V...>) {
  (idt.set(V, KERNEL_GDT_SELECTOR, &vector_handler<V>, GateType::INTERRUPT_32, IDTFlags::PRESENT), ...);
}

[[gnu::interrupt]] void exception_handler(stack_frame *frame, uword_t error_code) {
  __asm__ volatile("cli");
  if (frame->cs & 3) {
    const auto *words = reinterpret_cast<const uword_t *>(frame);
    KE_VMM_HandleUserFault("Exception", error_code, kernel::VirtualAddress(static_cast<VirtualAddressT>(frame->eip)),
                           kernel::VirtualAddress(static_cast<VirtualAddressT>(words[3])));
  }
  KE_Print("Exception: 0x{:x} EIP {:08x} CS {:04x}", error_code, frame->eip, frame->cs);
  HAL_PLATFORM_Panic("Unhandled Exception", __FILE__, __LINE__);
}

[[gnu::interrupt]] void page_fault_handler(stack_frame *frame, uword_t error_code) {
  // Decode CR2 (faulting virtual address) and the error code pushed by the
  // CPU, then immediately hand off to the generic, architecture-agnostic
  // kernel page-fault dispatcher. Bit layout of the i386 page-fault error
  // code:
  //   bit 0 - Present (0 = non-present page, 1 = protection violation)
  //   bit 1 - Write (0 = read, 1 = write)
  //   bit 2 - User (0 = supervisor mode, 1 = user mode)
  //   bit 4 - Instruction fetch (requires NX support)
  uint32_t faulting_address;
  __asm__ volatile("mov %%cr2, %0" : "=r"(faulting_address));

  const kernel::PageFaultInfo info{
      .fault_addr = kernel::VirtualAddress(static_cast<VirtualAddressT>(faulting_address)),
      .present = (error_code & 0x1) != 0,
      .write = (error_code & 0x2) != 0,
      .user = (error_code & 0x4) != 0,
      .exec = (error_code & 0x10) != 0,
      .ip = kernel::VirtualAddress(static_cast<VirtualAddressT>(frame->eip)),
      // A ring-3 fault pushes the user ESP and SS after EFLAGS.
      .sp = kernel::VirtualAddress((error_code & 0x4) ? reinterpret_cast<const uword_t *>(frame)[3] : 0),
  };

  KE_VMM_HandlePagefault(info);
}

// Vector 13: #GP entry stub.
//
// A #GP raised while EFLAGS.VM==1 (virtual-8086 mode, used by the v86
// monitor -- see v86.cpp/v86.hpp) pushes 4 *extra* segment registers
// (ES, DS, FS, GS) beyond the usual privilege-change exception frame
// (error code, EIP, CS, EFLAGS, ESP, SS). [[gnu::interrupt]]-generated
// prologues/epilogues have no notion of this extended v86 frame shape (they
// would neither read nor restore ES/DS/FS/GS, and the compiler-emitted
// `iret` would consume the wrong number of stack words), so vector 13 is a
// hand-written assembly stub, styled like syscall_handler above.
//
// EFLAGS is always at a fixed offset (12 bytes) above the incoming ESP
// regardless of whether SS/ESP/segment registers were also pushed, so its
// VM bit (0x20000) can be tested immediately to pick a path:
//   - VM==0: today's panic behavior, preserved via v86_non_v86_gp_panic.
//   - VM==1: `pushad` (its layout exactly matches hal::x86::v86_context_t)
//     then dispatch to v86_gp_dispatch, which either emulates the trapped
//     instruction in place (so `popad` + `iret` resumes v86), or -- on the
//     stub page's HLT -- completes the in-flight HAL_x86_ExecBiosInt call
//     and never returns here at all.
extern "C" void v86_gp_stub();
__asm__(
    ".text\n\t"
    ".global v86_gp_stub\n\t"
    ".type v86_gp_stub, @function\n\t"
    "v86_gp_stub:\n\t"
    "    cmpb  $0, %cs:g_firmware_call_active\n\t"
    "    jne   hal_x86_firmware_fault_recover\n\t"
    "    testl $0x20000, 12(%esp)\n\t"
    "    jz    1f\n\t"
    "    pushal\n\t"
    // Leaving v86 loads null DS/ES/FS/GS; real CPUs #GP on data access
    // through them. iret restores the v86 segments from the saved frame.
    "    movl  $0x10, %eax\n\t"
    "    movw  %ax, %ds\n\t"
    "    movw  %ax, %es\n\t"
    "    movw  %ax, %fs\n\t"
    "    movw  %ax, %gs\n\t"
    "    pushl %esp\n\t"
    "    call  v86_gp_dispatch\n\t"
    "    addl  $4, %esp\n\t"
    "    popal\n\t"
    "    addl  $4, %esp\n\t"// skip the error code, leaving ESP at EIP
    "    iret\n\t"
    "1:\n\t"
    "    pushl %gs\n\t"// keep the faulting selectors for the report
    "    pushl %fs\n\t"
    "    pushl %es\n\t"
    "    pushl %ds\n\t"
    "    movl  $0x10, %eax\n\t"// kernel data segments: DS may hold a bad selector
    "    movw  %ax, %ds\n\t"
    "    movw  %ax, %es\n\t"
    "    movw  %ax, %fs\n\t"
    "    movw  %ax, %gs\n\t"
    "    pushl %esp\n\t"// &{ds, es, fs, gs, error_code, eip, cs, eflags[, esp, ss]}
    "    call  v86_non_v86_gp_fault\n\t"
    ".size v86_gp_stub, . - v86_gp_stub\n\t");

extern "C" void v86_debug_stub();
__asm__(
    ".text\n\t"
    ".global v86_debug_stub\n\t"
    ".type v86_debug_stub, @function\n\t"
    "v86_debug_stub:\n\t"
    // Disable hardware breakpoints before touching the stack or branching:
    // a BIOS/debugger breakpoint on this handler would otherwise recursively
    // enter vector 1 before C code gets a chance to sanitize DR7.
    "    pushl %eax\n\t"
    "    xorl  %eax, %eax\n\t"
    "    movl  %eax, %dr7\n\t"
    "    popl  %eax\n\t"
    "    cmpb $0, %cs:g_firmware_call_active\n\t"
    "    jne  hal_x86_firmware_fault_recover\n\t"
    // A few x86 steppings can report a pending TF #DB again while the
    // handler is executing native instructions. Clear the current register;
    // the trap frame's saved EFLAGS remains intact for v86_debug_dispatch.
    "    pushfl\n\t"
    "    andl $~0x100, (%esp)\n\t"
    "    popfl\n\t"
    "    testl $0x20000, 8(%esp)\n\t"
    "    jz 2f\n\t"
    "    pushl $0\n\t"
    "    pushal\n\t"
    "    movl $0x10, %eax\n\t"
    "    movw %ax, %ds\n\t"
    "    movw %ax, %es\n\t"
    "    movw %ax, %fs\n\t"
    "    movw %ax, %gs\n\t"
    "    pushl %esp\n\t"
    "    call v86_debug_dispatch\n\t"
    "    addl $4, %esp\n\t"
    "    testl %eax, %eax\n\t"
    "    jz 1f\n\t"
    "    popal\n\t"
    "    addl $4, %esp\n\t"
    "    iret\n\t"
    "1:  popal\n\t"
    "    addl $4, %esp\n\t"
    "2:  jmp hal_x86_fault_stub_1\n\t"
    ".size v86_debug_stub, . - v86_debug_stub\n\t");

// Vectors 32-47: IRQ0-15 entry stubs.
//
// An IRQ taken while EFLAGS.VM==1 (a BIOS call in progress) belongs to the
// BIOS: the stub loads kernel data segments (leaving v86 loads null ones)
// and v86_irq_dispatch reflects it into the real-mode IVT. Otherwise the
// stub saves DS/ES/FS/GS, loads kernel segments and calls the unchanged
// kernel handler in g_irq_native_handlers through a same-ring iret frame.
// Without an error code, EFLAGS sits at 8(%esp); the pushed IRQ number takes
// the error-code slot so the frame matches hal::x86::v86_context_t.
extern "C" {
[[gnu::used]] uintptr_t g_irq_native_handlers[16] = {};
void hal_x86_v86_irq_common();
#define UNDOS_IRQ_STUB_DECL(n) void hal_x86_irq_stub_##n();
UNDOS_IRQ_STUB_DECL(0) UNDOS_IRQ_STUB_DECL(1) UNDOS_IRQ_STUB_DECL(2) UNDOS_IRQ_STUB_DECL(3)
UNDOS_IRQ_STUB_DECL(4) UNDOS_IRQ_STUB_DECL(5) UNDOS_IRQ_STUB_DECL(6) UNDOS_IRQ_STUB_DECL(7)
UNDOS_IRQ_STUB_DECL(8) UNDOS_IRQ_STUB_DECL(9) UNDOS_IRQ_STUB_DECL(10) UNDOS_IRQ_STUB_DECL(11)
UNDOS_IRQ_STUB_DECL(12) UNDOS_IRQ_STUB_DECL(13) UNDOS_IRQ_STUB_DECL(14) UNDOS_IRQ_STUB_DECL(15)
#undef UNDOS_IRQ_STUB_DECL
}

#define UNDOS_IRQ_STUB_ASM(n)                          \
  ".global hal_x86_irq_stub_" #n "\n\t"               \
  ".type hal_x86_irq_stub_" #n ", @function\n\t"      \
  "hal_x86_irq_stub_" #n ":\n\t"                      \
  "    testl $0x20000, 8(%esp)\n\t"                   \
  "    jnz   1f\n\t"                                  \
  "    pushl %ds\n\t"                                 \
  "    pushl %es\n\t"                                 \
  "    pushl %fs\n\t"                                 \
  "    pushl %gs\n\t"                                 \
  "    pushl %eax\n\t"                                \
  "    movl  $0x10, %eax\n\t"                         \
  "    movw  %ax, %ds\n\t"                            \
  "    movw  %ax, %es\n\t"                            \
  "    movw  %ax, %fs\n\t"                            \
  "    movw  %ax, %gs\n\t"                            \
  "    popl  %eax\n\t"                                \
  "    pushfl\n\t"                                    \
  "    pushl %cs\n\t"                                 \
  "    call  *g_irq_native_handlers + 4 * " #n "\n\t" \
  "    popl  %gs\n\t"                                 \
  "    popl  %fs\n\t"                                 \
  "    popl  %es\n\t"                                 \
  "    popl  %ds\n\t"                                 \
  "    iret\n\t"                                      \
  "1:\n\t"                                            \
  "    pushl $" #n "\n\t"                             \
  "    jmp   hal_x86_v86_irq_common\n\t"

__asm__(
    ".text\n\t"
    ".global hal_x86_v86_irq_common\n\t"
    ".type hal_x86_v86_irq_common, @function\n\t"
    "hal_x86_v86_irq_common:\n\t"
    "    pushal\n\t"
    "    movl  $0x10, %eax\n\t"
    "    movw  %ax, %ds\n\t"
    "    movw  %ax, %es\n\t"
    "    movw  %ax, %fs\n\t"
    "    movw  %ax, %gs\n\t"
    "    pushl %esp\n\t"
    "    call  v86_irq_dispatch\n\t"
    "    addl  $4, %esp\n\t"
    "    popal\n\t"
    "    addl  $4, %esp\n\t"// drop the IRQ number
    "    iret\n\t"
    ".size hal_x86_v86_irq_common, . - hal_x86_v86_irq_common\n\t"
    UNDOS_IRQ_STUB_ASM(0) UNDOS_IRQ_STUB_ASM(1) UNDOS_IRQ_STUB_ASM(2) UNDOS_IRQ_STUB_ASM(3)
    UNDOS_IRQ_STUB_ASM(4) UNDOS_IRQ_STUB_ASM(5) UNDOS_IRQ_STUB_ASM(6) UNDOS_IRQ_STUB_ASM(7)
    UNDOS_IRQ_STUB_ASM(8) UNDOS_IRQ_STUB_ASM(9) UNDOS_IRQ_STUB_ASM(10) UNDOS_IRQ_STUB_ASM(11)
    UNDOS_IRQ_STUB_ASM(12) UNDOS_IRQ_STUB_ASM(13) UNDOS_IRQ_STUB_ASM(14) UNDOS_IRQ_STUB_ASM(15));
#undef UNDOS_IRQ_STUB_ASM

// Vector 0x80: int 0x80 syscall gate (DPL3, callable from ring 3).
//
// gnu::interrupt handlers don't expose general-purpose registers, but the
// syscall ABI here is EAX=number, EBX/ECX/EDX=args, so this vector is a raw
// assembly stub: save the caller-visible GPRs, call into the C++ dispatcher
// with cdecl args, stash the i32 result back into EAX, restore GPRs, iret.
extern "C" void syscall_handler();
__asm__(
    ".text\n\t"
    ".global syscall_handler\n\t"
    ".type syscall_handler, @function\n\t"
    "syscall_handler:\n\t"
    "    pushl %ds\n\t"// kernel C code needs kernel data segments
    "    pushl %es\n\t"
    "    pushl %fs\n\t"
    "    pushl %gs\n\t"
    "    pushl %eax\n\t"
    "    movl  $0x10, %eax\n\t"
    "    movw  %ax, %ds\n\t"
    "    movw  %ax, %es\n\t"
    "    movw  %ax, %fs\n\t"
    "    movw  %ax, %gs\n\t"
    "    popl  %eax\n\t"
    "    pushl %ebx\n\t"
    "    pushl %ecx\n\t"
    "    pushl %edx\n\t"
    "    pushl %esi\n\t"
    "    pushl %edi\n\t"
    "    pushl %ebp\n\t"
    "    pushl %edx\n\t"// flags
    "    pushl %ecx\n\t"// pointer to __SYS_CALL_DATA
    "    pushl %ebx\n\t"// size
    "    pushl %eax\n\t"// number
    "    sti\n\t"// blocking syscalls require timer and device interrupts
    "    call KE_SCHED_RetireIfExiting\n\t"// deferred kill on entry
    "    call KE_SYSCALL_Dispatch\n\t"
    "    addl $16, %esp\n\t"
    "    pushl %eax\n\t"
    "    call KE_SCHED_RetireIfExiting\n\t"// ...and on the way back out
    "    popl %eax\n\t"
    "    cli\n\t"// restore user segments without an intervening interrupt
    "    popl %ebp\n\t"
    "    popl %edi\n\t"
    "    popl %esi\n\t"
    "    popl %edx\n\t"
    "    popl %ecx\n\t"
    "    popl %ebx\n\t"
    "    popl %gs\n\t"
    "    popl %fs\n\t"
    "    popl %es\n\t"
    "    popl %ds\n\t"
    "    iret\n\t"
    ".size syscall_handler, . - syscall_handler\n\t");

// Diagnostic exception stubs (vectors 0-31 except 13).
//
// [[gnu::interrupt]] handlers assume valid kernel DS/ES. An exception taken
// in v86 mode (a BIOS call) arrives with null data segments, so those
// handlers fault again and the machine triple-faults without a word. These
// stubs push a uniform frame (dummy error code where the CPU pushes none,
// then the vector), save the GPRs, load kernel segments and report
// everything -- vector, error code, CS:EIP, EFLAGS, registers and, for a
// v86 fault, the real-mode CS:IP and SS:SP -- before halting.
// #PF outside v86 mode still goes to page_fault_handler.
struct fault_frame {
  uint32_t edi, esi, ebp, esp_dummy, ebx, edx, ecx, eax;
  uint32_t vector, error;
  uint32_t eip, cs, eflags;
  uint32_t user_esp, user_ss;
  uint32_t v86_es, v86_ds, v86_fs, v86_gs;
};

extern "C" uintptr_t g_pf_native_handler;
[[gnu::used]] uintptr_t g_pf_native_handler = 0;

extern "C" [[noreturn, gnu::used]] void hal_x86_fault_report(const fault_frame *f) noexcept {
  __asm__ volatile("cli");
  if (!(f->eflags & 0x20000) && (f->cs & 3) &&
      (f->vector == 7 || f->vector == 16)) {
    if (f->vector == 16) asm volatile("fnclex" ::: "memory");
    KE_VMM_HandleUserFault(f->vector == 16 ? "x87 exception" : "FPU unavailable",
                           0, kernel::VirtualAddress(static_cast<VirtualAddressT>(f->eip)),
                           kernel::VirtualAddress(static_cast<VirtualAddressT>(f->user_esp)));
  }
  uint32_t cr0, cr2, cr3;
  __asm__ volatile("mov %%cr0, %0" : "=r"(cr0));
  __asm__ volatile("mov %%cr2, %0" : "=r"(cr2));
  __asm__ volatile("mov %%cr3, %0" : "=r"(cr3));
  char text[256];
  size_t length = 0;
  const auto sink = [&](char c) {
    if (length < sizeof(text)) text[length++] = c;
  };
  kstd::format_dst(sink, "FAULT #VEC {:02x} ERR {:08x} EIP {:08x} CS {:04x} EFLAGS {:08x}\r\n",
                   f->vector, f->error, f->eip, f->cs & 0xFFFF, f->eflags);
  kstd::format_dst(sink, " EAX {:08x} EBX {:08x} ECX {:08x} EDX {:08x}\r\n",
                   f->eax, f->ebx, f->ecx, f->edx);
  kstd::format_dst(sink, " ESI {:08x} EDI {:08x} EBP {:08x} CR0 {:08x} CR2 {:08x} CR3 {:08x}",
                   f->esi, f->edi, f->ebp, cr0, cr2, cr3);
  if (f->eflags & 0x20000) {
    kstd::format_dst(sink, "\r\n v86 CS:IP {:04x}:{:04x} SS:SP {:04x}:{:04x} DS {:04x} ES {:04x}",
                     f->cs & 0xFFFF, f->eip & 0xFFFF, f->user_ss & 0xFFFF,
                     f->user_esp & 0xFFFF, f->v86_ds & 0xFFFF, f->v86_es & 0xFFFF);
  } else if (f->cs & 3) {
    kstd::format_dst(sink, "\r\n user SS:ESP {:04x}:{:08x}",
                     f->user_ss & 0xFFFF, f->user_esp);
  }
  const kstd::string_view message(text, length);
  KE_Print("{}", message);
  HAL_PLATFORM_Panic(message, __FILE__, __LINE__);
}

#define UNDOS_FAULT_STUB_NOERR(n)                       \
  ".global hal_x86_fault_stub_" #n "\n\t"              \
  "hal_x86_fault_stub_" #n ":\n\t"                     \
  "    cmpb $0, %cs:g_firmware_call_active\n\t"         \
  "    jne hal_x86_firmware_fault_recover\n\t"         \
  "    pushl $0\n\t"                                    \
  "    pushl $" #n "\n\t"                               \
  "    jmp hal_x86_fault_common\n\t"
#define UNDOS_FAULT_STUB_ERR(n)                         \
  ".global hal_x86_fault_stub_" #n "\n\t"              \
  "hal_x86_fault_stub_" #n ":\n\t"                     \
  "    cmpb $0, %cs:g_firmware_call_active\n\t"         \
  "    jne hal_x86_firmware_fault_recover\n\t"         \
  "    pushl $" #n "\n\t"                               \
  "    jmp hal_x86_fault_common\n\t"

__asm__(
    ".text\n\t"
    UNDOS_FAULT_STUB_NOERR(0) UNDOS_FAULT_STUB_NOERR(1) UNDOS_FAULT_STUB_NOERR(2)
    UNDOS_FAULT_STUB_NOERR(3) UNDOS_FAULT_STUB_NOERR(4) UNDOS_FAULT_STUB_NOERR(5)
    UNDOS_FAULT_STUB_NOERR(6) UNDOS_FAULT_STUB_NOERR(7) UNDOS_FAULT_STUB_ERR(8)
    UNDOS_FAULT_STUB_NOERR(9) UNDOS_FAULT_STUB_ERR(10) UNDOS_FAULT_STUB_ERR(11)
    UNDOS_FAULT_STUB_ERR(12) UNDOS_FAULT_STUB_NOERR(15) UNDOS_FAULT_STUB_NOERR(16)
    UNDOS_FAULT_STUB_ERR(17) UNDOS_FAULT_STUB_NOERR(18) UNDOS_FAULT_STUB_NOERR(19)
    UNDOS_FAULT_STUB_NOERR(20) UNDOS_FAULT_STUB_NOERR(21) UNDOS_FAULT_STUB_NOERR(22)
    UNDOS_FAULT_STUB_NOERR(23) UNDOS_FAULT_STUB_NOERR(24) UNDOS_FAULT_STUB_NOERR(25)
    UNDOS_FAULT_STUB_NOERR(26) UNDOS_FAULT_STUB_NOERR(27) UNDOS_FAULT_STUB_NOERR(28)
    UNDOS_FAULT_STUB_NOERR(29) UNDOS_FAULT_STUB_ERR(30) UNDOS_FAULT_STUB_NOERR(31)
    // #PF: outside v86 jump to the normal handler; in v86 report and halt.
    ".global hal_x86_fault_stub_14\n\t"
    "hal_x86_fault_stub_14:\n\t"
    "    cmpb $0, %cs:g_firmware_call_active\n\t"
    "    jne  hal_x86_firmware_fault_recover\n\t"
    "    testl $0x20000, 12(%esp)\n\t"
    "    jnz   1f\n\t"
    "    jmp   *g_pf_native_handler\n\t"
    "1:  pushl $14\n\t"
    "hal_x86_fault_common:\n\t"
    "    pushal\n\t"
    "    movl  $0x10, %eax\n\t"
    "    movw  %ax, %ds\n\t"
    "    movw  %ax, %es\n\t"
    "    movw  %ax, %fs\n\t"
    "    movw  %ax, %gs\n\t"
    "    cld\n\t"
    "    pushl %esp\n\t"
    "    call  hal_x86_fault_report\n\t");
#undef UNDOS_FAULT_STUB_NOERR
#undef UNDOS_FAULT_STUB_ERR

#define UNDOS_FAULT_DECL(n) extern "C" void hal_x86_fault_stub_##n();
UNDOS_FAULT_DECL(0) UNDOS_FAULT_DECL(1) UNDOS_FAULT_DECL(2) UNDOS_FAULT_DECL(3)
UNDOS_FAULT_DECL(4) UNDOS_FAULT_DECL(5) UNDOS_FAULT_DECL(6) UNDOS_FAULT_DECL(7)
UNDOS_FAULT_DECL(8) UNDOS_FAULT_DECL(9) UNDOS_FAULT_DECL(10) UNDOS_FAULT_DECL(11)
UNDOS_FAULT_DECL(12) UNDOS_FAULT_DECL(14) UNDOS_FAULT_DECL(15)
UNDOS_FAULT_DECL(16) UNDOS_FAULT_DECL(17) UNDOS_FAULT_DECL(18) UNDOS_FAULT_DECL(19)
UNDOS_FAULT_DECL(20) UNDOS_FAULT_DECL(21) UNDOS_FAULT_DECL(22) UNDOS_FAULT_DECL(23)
UNDOS_FAULT_DECL(24) UNDOS_FAULT_DECL(25) UNDOS_FAULT_DECL(26) UNDOS_FAULT_DECL(27)
UNDOS_FAULT_DECL(28) UNDOS_FAULT_DECL(29) UNDOS_FAULT_DECL(30) UNDOS_FAULT_DECL(31)
#undef UNDOS_FAULT_DECL

void init_idt() {
  // Remap hardware lines away from the Exception vector zones
  remap_pic();
  // Keep the command-port read selection known for guarded ISR/IRR sampling.
  HAL_IO_Out8(0x20, 0x0a);
  HAL_IO_Out8(0xa0, 0x0a);
  native_pic_establish_boot_mode();

  // 1. Flood the entire IDT with the baseline handler as a safety net
  for (uint16_t i = 0; i < 256; ++i) {
    idt.set(
        static_cast<uint8_t>(i),
        KERNEL_GDT_SELECTOR,
        &interrupt_handler,
        GateType::INTERRUPT_32,
        IDTFlags::PRESENT);
  }

  // Per-vector stubs for 0-31 so the first exception reports its number.
  set_vector_handlers(kstd::make_integer_sequence<uint8_t, 32>{});

  // Map the exceptions
  idt.set(8, KERNEL_GDT_SELECTOR, &exception_handler, GateType::INTERRUPT_32, IDTFlags::PRESENT);
  idt.set(10, KERNEL_GDT_SELECTOR, &exception_handler, GateType::INTERRUPT_32, IDTFlags::PRESENT);
  idt.set(11, KERNEL_GDT_SELECTOR, &exception_handler, GateType::INTERRUPT_32, IDTFlags::PRESENT);
  idt.set(12, KERNEL_GDT_SELECTOR, &exception_handler, GateType::INTERRUPT_32, IDTFlags::PRESENT);
  idt.set(14, KERNEL_GDT_SELECTOR, &page_fault_handler, GateType::INTERRUPT_32, IDTFlags::PRESENT);
  idt.set(17, KERNEL_GDT_SELECTOR, &exception_handler, GateType::INTERRUPT_32, IDTFlags::PRESENT);
  idt.set(30, KERNEL_GDT_SELECTOR, &exception_handler, GateType::INTERRUPT_32, IDTFlags::PRESENT);

  // Diagnostic stubs replace 0-31 (except #GP, set below): they work from
  // v86 mode too and print the full fault frame before halting.
  g_pf_native_handler = reinterpret_cast<uintptr_t>(&page_fault_handler);
  const uintptr_t fault_stubs[32] = {
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_0), reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_1),
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_2), reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_3),
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_4), reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_5),
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_6), reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_7),
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_8), reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_9),
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_10), reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_11),
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_12), 0,
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_14), reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_15),
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_16), reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_17),
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_18), reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_19),
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_20), reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_21),
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_22), reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_23),
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_24), reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_25),
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_26), reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_27),
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_28), reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_29),
      reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_30), reinterpret_cast<uintptr_t>(&hal_x86_fault_stub_31),
  };
  for (uint8_t v = 0; v < 32; ++v) {
    if (v == 13) continue;
    idt.idt[v] = idt_entry_t(fault_stubs[v], KERNEL_GDT_SELECTOR, GateType::INTERRUPT_32, IDTFlags::PRESENT);
  }
  // #DF: task gate onto its own TSS/stack (gdt.cpp), so it is reported even
  // when the faulting stack is unusable instead of triple-faulting.
  idt.idt[8] = idt_entry_t(0, GDT_SELECTOR_DOUBLE_FAULT_TSS, GateType::TASK, IDTFlags::PRESENT);
  idt.idt[1] = idt_entry_t(
      reinterpret_cast<uintptr_t>(&v86_debug_stub),
      KERNEL_GDT_SELECTOR, GateType::INTERRUPT_32, IDTFlags::PRESENT);

  // 2. Register Remapped Hardware Vectors (32+). IRQ0 keeps its dedicated
  //    handler; IRQ1-15 each get a template-instantiated hw_irq_handler<N>
  //    stub dispatching through g_hardware_interrupts[N]. The IDT points at
  //    the v86-aware entry stubs, which jump to these handlers outside v86.
  //    remap_pic() above still masks everything except IRQ0/IRQ2, so most
  //    lines are inert until HAL_INTR_ConnectInterrupt unmasks them.
  g_irq_native_handlers[0] = reinterpret_cast<uintptr_t>(&pit_irq_handler);
  g_irq_native_handlers[1] = reinterpret_cast<uintptr_t>(&hw_irq_handler<1>);
  g_irq_native_handlers[2] = reinterpret_cast<uintptr_t>(&hw_irq_handler<2>);
  g_irq_native_handlers[3] = reinterpret_cast<uintptr_t>(&hw_irq_handler<3>);
  g_irq_native_handlers[4] = reinterpret_cast<uintptr_t>(&hw_irq_handler<4>);
  g_irq_native_handlers[5] = reinterpret_cast<uintptr_t>(&hw_irq_handler<5>);
  g_irq_native_handlers[6] = reinterpret_cast<uintptr_t>(&hw_irq_handler<6>);
  g_irq_native_handlers[7] = reinterpret_cast<uintptr_t>(&hw_irq_handler<7>);
  g_irq_native_handlers[8] = reinterpret_cast<uintptr_t>(&hw_irq_handler<8>);
  g_irq_native_handlers[9] = reinterpret_cast<uintptr_t>(&hw_irq_handler<9>);
  g_irq_native_handlers[10] = reinterpret_cast<uintptr_t>(&hw_irq_handler<10>);
  g_irq_native_handlers[11] = reinterpret_cast<uintptr_t>(&hw_irq_handler<11>);
  g_irq_native_handlers[12] = reinterpret_cast<uintptr_t>(&hw_irq_handler<12>);
  g_irq_native_handlers[13] = reinterpret_cast<uintptr_t>(&hw_irq_handler<13>);
  g_irq_native_handlers[14] = reinterpret_cast<uintptr_t>(&hw_irq_handler<14>);
  g_irq_native_handlers[15] = reinterpret_cast<uintptr_t>(&hw_irq_handler<15>);
  const uintptr_t irq_stubs[16] = {
      reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_0), reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_1),
      reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_2), reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_3),
      reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_4), reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_5),
      reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_6), reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_7),
      reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_8), reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_9),
      reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_10), reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_11),
      reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_12), reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_13),
      reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_14), reinterpret_cast<uintptr_t>(&hal_x86_irq_stub_15),
  };
  for (uint8_t irq = 0; irq < 16; ++irq) {
    idt.idt[32 + irq] = idt_entry_t(irq_stubs[irq], KERNEL_GDT_SELECTOR, GateType::INTERRUPT_32, IDTFlags::PRESENT);
  }

  // Vector 13: #GP. Raw-assembly stub (see above) so v86-mode faults with
  // their extended (ES/DS/FS/GS) frame can be handled by the v86 monitor;
  // non-v86 #GPs still panic exactly as before.
  idt.idt[13] = idt_entry_t(
      reinterpret_cast<uintptr_t>(&v86_gp_stub),
      KERNEL_GDT_SELECTOR,
      GateType::INTERRUPT_32,
      IDTFlags::PRESENT);

  // Vector 0x80: syscall gate. DPL3 so ring-3 user code may trigger it directly.
  idt.idt[0x80] = idt_entry_t(
      reinterpret_cast<uintptr_t>(&syscall_handler),
      KERNEL_GDT_SELECTOR,
      GateType::INTERRUPT_32,
      IDTFlags::PRESENT | IDTFlags::DPL3);

  idt.set();// Load IDTR



  // Turn interrupts on globally now that the safety net is built!
  //asm volatile("sti");
}
}// namespace hal::x86

// HAL_INTR_SetIrqMask: read-modify-write the Interrupt Mask Register of
// whichever PIC owns `irq` (master 0x21 for IRQ 0-7, slave 0xA1 for IRQ
// 8-15). Unmasking a slave line (8-15) also unmasks the master's cascade
// line (IRQ2), since a slave IRQ can never reach the CPU while IRQ2 is
// masked.
//
// Defined at global scope (matching hal_interface.hpp's asm-named
// declarations) rather than inside namespace hal::x86 -- see HAL_IO_In8 and
// friends in ia32.cpp for the same pattern -- so the plain, unmangled
// symbol name is what actually gets exported and cross-stitched by Stage
// 1.5 into kernel_core's undefined references.
UNDOS_HAL_API_DEF void HAL_INTR_SetIrqMask(uint32_t irq, bool masked) noexcept {
  if (irq >= 16) return;

  const uintptr_t state = HAL_CPU_SaveAndDisableInterrupts();
  hal::x86::native_pic_note_write();
  const uint16_t port = irq < 8 ? 0x21 : 0xA1;
  const auto bit = static_cast<uint8_t>(1u << (irq % 8));

  uint8_t imr = HAL_IO_In8(port);
  if (masked) {
    imr |= bit;
  } else {
    imr &= static_cast<uint8_t>(~bit);
  }
  HAL_IO_Out8(port, imr);

  if (irq >= 8 && !masked) {
    constexpr auto cascade_bit = static_cast<uint8_t>(1u << 2);
    uint8_t master_imr = HAL_IO_In8(0x21);
    master_imr &= static_cast<uint8_t>(~cascade_bit);
    HAL_IO_Out8(0x21, master_imr);
  }
  HAL_CPU_RestoreInterrupts(state);
}

// HAL_INTR_ConnectInterrupt: activate hardware line `irq`. Rejects an
// already-occupied line (returns false) so two drivers can never silently
// clobber each other's source. Only IRQ0 stores the ISR pointer (the PIT
// handler dereferences it directly); the caller (the kernel dispatch
// registry) keeps that KObjectPtr alive for as long as the line stays
// connected. Non-timer lines keep only an occupancy flag -- their callbacks
// live in the kernel registry's snapshot, never in the HAL, so no raw pointer
// can dangle when a shared line's first handler disconnects.
UNDOS_HAL_API_DEF bool HAL_INTR_ConnectInterrupt(
    uint32_t irq,
    const kernel::KObjectPtr<kernel::KInterruptServiceRoutineObject> &isr) noexcept {
  if (irq >= 16 || !isr) return false;
  if (irq == 0) {
    if (hal::x86::g_hardware_interrupts[0] != nullptr) return false;
    hal::x86::g_hardware_interrupts[0] = isr.get();
  } else {
    if (hal::x86::g_hardware_interrupt_connected[irq]) return false;
    hal::x86::g_hardware_interrupt_connected[irq] = true;
  }

  isr->vector = 32 + irq;
  HAL_INTR_SetIrqMask(irq, false);
  return true;
}

// HAL_INTR_DisconnectInterrupt: detach whatever is connected to `irq` (if
// anything) and re-mask the line.
UNDOS_HAL_API_DEF void HAL_INTR_DisconnectInterrupt(uint32_t irq) noexcept {
  if (irq >= 16) return;

  if (irq == 0) {
    hal::x86::g_hardware_interrupts[0] = nullptr;
  } else {
    hal::x86::g_hardware_interrupt_connected[irq] = false;
  }
  HAL_INTR_SetIrqMask(irq, true);
}

// HAL_INTR_CompleteInterrupt: deferred-service completion point, called by
// the kernel dispatcher after every callback in a dequeue snapshot for `irq`
// has returned. The 8259 PIC path is edge-triggered (hw_irq_handler already
// sent the EOI in the gate and never masked the line), so there is nothing to
// unmask here. A level-capable HAL must unmask the line it masked before EOI
// so a still-asserted level is re-presented.
UNDOS_HAL_API_DEF void HAL_INTR_CompleteInterrupt(uint32_t irq) noexcept {
  (void) irq;
}
