#include <kernel/hal/x86/firmware.hpp>
#include <kernel/hal_interface.hpp>
#include <Kernel.hpp>

#include "gdt.hpp"
#include "firmware_internal.hpp"
#include "v86.hpp"
#include "v86_native_pic.hpp"

extern "C" {
struct [[gnu::packed]] FirmwareFarPointer {
  uint32_t offset;
  uint16_t selector;
};
[[gnu::used]] FirmwareFarPointer g_firmware_entry{};
// The BIOS claim serializes this scratch state; CS remains usable while DS
// points at firmware data and all general-purpose registers carry BIOS values.
[[gnu::used]] uint32_t g_firmware_data_selector = 0;
[[gnu::used]] uint32_t g_firmware_eflags = 0;
[[gnu::used]] uint8_t g_firmware_call_active = 0;
[[gnu::used]] uint8_t g_firmware_call_faulted = 0;
[[gnu::used]] uint32_t g_firmware_resume_esp = 0;
[[gnu::used]] uint32_t g_firmware_return_esp = 0;
[[gnu::used]] uint32_t g_firmware_return_ds = 0;
[[gnu::used]] uint32_t g_firmware_return_es = 0;
[[gnu::used]] uint32_t g_firmware_return_fs = 0;
[[gnu::used]] uint32_t g_firmware_return_gs = 0;
[[gnu::used]] uint32_t g_firmware_resume_eip = 0;
[[gnu::used]] uint32_t g_firmware_resume_eax = 0;
[[gnu::used]] uint32_t g_firmware_resume_ebx = 0;
[[gnu::used]] uint32_t g_firmware_resume_ecx = 0;
[[gnu::used]] uint32_t g_firmware_resume_edx = 0;
[[gnu::used]] uint32_t g_firmware_resume_esi = 0;
[[gnu::used]] uint32_t g_firmware_resume_edi = 0;
}

__asm__(
    ".text\n\t"
    ".global hal_x86_firmware_fault_recover\n\t"
    ".type hal_x86_firmware_fault_recover, @function\n\t"
    "hal_x86_firmware_fault_recover:\n\t"
    "    cli\n\t"
    "    movl $0x10, %eax\n\t"
    "    movw %ax, %ds\n\t"
    "    movw %ax, %es\n\t"
    "    movw %ax, %fs\n\t"
    "    movw %ax, %gs\n\t"
    "    movb $1, g_firmware_call_faulted\n\t"
    "    movb $0, g_firmware_call_active\n\t"
    "    movl g_firmware_resume_esp, %esp\n\t"
    "    movl g_firmware_resume_eax, %eax\n\t"
    "    movl g_firmware_resume_ebx, %ebx\n\t"
    "    movl g_firmware_resume_ecx, %ecx\n\t"
    "    movl g_firmware_resume_edx, %edx\n\t"
    "    movl g_firmware_resume_esi, %esi\n\t"
    "    movl g_firmware_resume_edi, %edi\n\t"
    "    cld\n\t"
    "    jmp *g_firmware_resume_eip\n\t"
    ".size hal_x86_firmware_fault_recover, . - hal_x86_firmware_fault_recover\n\t");

UNDOS_HAL_API_DEF bool HAL_x86_SetFirmwareDescriptor(
    uint8_t slot, const HAL_x86_GdtDescriptor &descriptor) noexcept {
  if (slot < 6 || slot > 9 || !(descriptor.access & 0x80u) ||
      !(descriptor.access & 0x10u) || (descriptor.access & 0x60u) ||
      (descriptor.granularity & 0x0Fu) || descriptor.limit > 0xFFFFFu)
    return false;
  const auto entry = hal::x86::gdt_entry_t{
      descriptor.base, descriptor.limit,
      static_cast<hal::x86::Descriptor>(descriptor.access),
      static_cast<hal::x86::Granularity>(descriptor.granularity)};
  return hal::x86::gdt_set_entry(slot, entry);
}

UNDOS_HAL_API_DEF HAL_x86_FirmwareCallStatus HAL_x86_ProtectedFarCall(
    uint16_t code_selector, uint32_t entry_offset, uint16_t data_selector,
    HAL_x86_BiosRegsEx &regs) noexcept {
  if (!hal::x86::gdt_is_firmware_code_selector(code_selector) ||
      !hal::x86::gdt_is_firmware_data_selector(data_selector))
    return HAL_x86_FirmwareCallStatus::Unavailable;

  hal::x86::BiosClaim claim;
  if (!claim.owns()) return HAL_x86_FirmwareCallStatus::Busy;

  uint32_t eax = regs.eax, ebx = regs.ebx, ecx = regs.ecx, edx = regs.edx;
  uint32_t esi = regs.esi, edi = regs.edi;
  g_firmware_entry.offset = entry_offset;
  g_firmware_entry.selector = code_selector;
  g_firmware_data_selector = data_selector;
  g_firmware_call_faulted = 0;

  const uintptr_t caller_flags = HAL_CPU_SaveAndDisableInterrupts();
  hal::x86::native_pic_invalidate();
  __asm__ volatile(
      "pushl %%ebp\n\t"
      "pushl %%ds\n\t"
      "pushl %%es\n\t"
      "pushl %%fs\n\t"
      "pushl %%gs\n\t"
      "pushl %%ss:g_firmware_data_selector\n\t"
      "popl %%ds\n\t"
      "movl %%eax, %%ss:g_firmware_resume_eax\n\t"
      "movl %%ebx, %%ss:g_firmware_resume_ebx\n\t"
      "movl %%ecx, %%ss:g_firmware_resume_ecx\n\t"
      "movl %%edx, %%ss:g_firmware_resume_edx\n\t"
      "movl %%esi, %%ss:g_firmware_resume_esi\n\t"
      "movl %%edi, %%ss:g_firmware_resume_edi\n\t"
      "movl %%esp, %%ss:g_firmware_resume_esp\n\t"
      "movl $2f, %%ss:g_firmware_resume_eip\n\t"
      "movb $1, %%ss:g_firmware_call_active\n\t"
      "lcall *%%ss:g_firmware_entry\n\t"
      "2:\n\t"
      // Diagnostics: record the BIOS's ESP and segments, then force ESP back
      // so the pops below never read a stack the firmware moved. The flags
      // are captured before any compare so the BIOS carry survives.
      "movl %%esp, %%ss:g_firmware_return_esp\n\t"
      "movl %%ss:g_firmware_resume_esp, %%esp\n\t"
      "pushfl\n\t"
      "popl %%ss:g_firmware_eflags\n\t"
      "movw %%ds, %%ss:g_firmware_return_ds\n\t"
      "movw %%es, %%ss:g_firmware_return_es\n\t"
      "movw %%fs, %%ss:g_firmware_return_fs\n\t"
      "movw %%gs, %%ss:g_firmware_return_gs\n\t"
      "cli\n\t"
      "popl %%gs\n\t"
      "popl %%fs\n\t"
      "popl %%es\n\t"
      "popl %%ds\n\t"
      "popl %%ebp\n\t"
      "cld\n\t"
      : [eax] "+a"(eax), [ebx] "+b"(ebx), [ecx] "+c"(ecx),
        [edx] "+d"(edx), [esi] "+S"(esi), [edi] "+D"(edi)
      :
      : "memory", "cc");
  hal::x86::native_pic_invalidate();
  __asm__ volatile("pushl %0\n\tpopfl" : : "r"(caller_flags) : "memory", "cc");
  g_firmware_call_active = 0;

  static uint32_t s_logged_calls = 0;
  const bool esp_moved = !g_firmware_call_faulted && g_firmware_return_esp != g_firmware_resume_esp;
  if (s_logged_calls < 8 || esp_moved) {
    ++s_logged_calls;
    KE_Print("fwcall: in AX={:04x} out EAX={:08x} EBX={:08x} ECX={:08x} EDX={:08x} ESI={:08x} EDI={:08x} "
             "EFL={:08x} fault={} ESP {:08x}->{:08x} DS={:04x} ES={:04x} FS={:04x} GS={:04x}",
             regs.eax & 0xFFFFu, eax, ebx, ecx, edx, esi, edi, g_firmware_eflags,
             g_firmware_call_faulted, g_firmware_resume_esp, g_firmware_return_esp,
             g_firmware_return_ds & 0xFFFFu, g_firmware_return_es & 0xFFFFu,
             g_firmware_return_fs & 0xFFFFu, g_firmware_return_gs & 0xFFFFu);
  }

  if (g_firmware_call_faulted)
    return HAL_x86_FirmwareCallStatus::MonitorFailure;

  regs.eax = eax;
  regs.ebx = ebx;
  regs.ecx = ecx;
  regs.edx = edx;
  regs.esi = esi;
  regs.edi = edi;
  regs.eflags = g_firmware_eflags;
  return HAL_x86_FirmwareCallStatus::Completed;
}
