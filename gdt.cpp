#include "gdt.hpp"
#include "structs.hpp"
#include "tss.hpp"
#include "v86_port_route.hpp"
#include "firmware_internal.hpp"

#include <kernel/hal_interface.hpp>
#include <strfmt.hpp>

namespace hal::x86 {

template<size_t N>
struct GDT {
  static constexpr Descriptor BASIC_DESCRIPTOR =
      Descriptor::PRESENT |
      Descriptor::READWRITE |
      Descriptor::CODE_DATA |
      Descriptor::ACCESS;

  static constexpr uint16_t OFFSET_KERNEL_CODE = (0x01u * 0x08u);// 0x08
  static constexpr uint16_t OFFSET_KERNEL_DATA = (0x02u * 0x08u);// 0x10
  static constexpr uint16_t OFFSET_USER_DATA = (0x03u * 0x08u);  // 0x18
  static constexpr uint16_t OFFSET_USER_CODE = (0x04u * 0x08u);  // 0x20
  static constexpr uint16_t OFFSET_TSS = (0x05u * 0x08u);        // 0x28

  enum {
    GDT_MAX_DESCRIPTORS = N,
  };

  [[gnu::aligned(4096)]] gdt_entry_t gdt[N];
  gdtr_t gdtr;

  constexpr GDT() : gdt{}, gdtr(0, sizeof(gdt_entry_t) * N - 1) {}

  [[nodiscard]] static constexpr bool is_valid_descriptor(Descriptor d) noexcept {
    return d == static_cast<Descriptor>(0) || has_flag(d, Descriptor::PRESENT);
  }

  constexpr void set_entry(size_t idx,
                           uint32_t base,
                           uint32_t limit,
                           Descriptor access,
                           Granularity gran) noexcept {
    if (idx >= N) return;
    if (!is_valid_descriptor(access)) return;

    gdt[idx] = gdt_entry_t(base, limit, access, gran);
  }

  [[nodiscard]] constexpr const gdt_entry_t *data() const noexcept { return gdt; }
  [[nodiscard]] constexpr size_t size() const noexcept { return N; }

  void install() noexcept {
    gdtr.base = reinterpret_cast<uint32_t>(&gdt[0]);

    __asm__ volatile("lgdt %0" : : "m"(gdtr));

    __asm__ volatile(
        "mov %w0, %%ds\n"
        "mov %w0, %%es\n"
        "mov %w0, %%fs\n"
        "mov %w0, %%gs\n"
        "mov %w0, %%ss\n"
        "pushl %1\n"
        "pushl $1f\n"
        "lret\n"
        "1:\n"
        :
        : "r"(OFFSET_KERNEL_DATA), "r"(static_cast<uint32_t>(OFFSET_KERNEL_CODE))
        : "memory");
  }
};

// Slots 6..9 are caller-owned firmware descriptor slots and stay null until
// a trusted kernel firmware client fills them. Slot 10 is the double-fault TSS.
constexpr size_t FIRMWARE_SLOT_END = 10;
constexpr size_t DOUBLE_FAULT_SLOT = 10;
GDT<11> kernel_gdt;

// TSS followed by the I/O permission bitmap (65536 ports) and the required
// all-ones terminator byte.
struct [[gnu::packed]] KernelTssBlock {
  tss_entry_t tss;
  uint8_t io_bitmap[8192];
  uint8_t terminator;
};
KernelTssBlock kernel_tss_block;
tss_entry_t &kernel_tss = kernel_tss_block.tss;
constexpr uint16_t kIoBitmapOn  = sizeof(tss_entry_t);
constexpr uint16_t kIoBitmapOff = sizeof(KernelTssBlock);// beyond the limit
uint32_t g_io_bitmap_generation = ~0u;

namespace {
// #DF is delivered through a task gate: the CPU switches to this TSS, its
// stack and its CR3 by itself, so a broken kernel stack (the usual cause of
// a double fault) produces a report instead of a triple-fault reset.
tss_entry_t double_fault_tss;
[[gnu::aligned(16)]] uint8_t double_fault_stack[8192];

// Polls COM1 directly: the console lock may be held by the faulting code.
void double_fault_write(const char *text, size_t length) noexcept {
  for (size_t i = 0; i < length; ++i) {
    for (unsigned spin = 0; spin < 100000 && !(HAL_IO_In8(0x3FD) & 0x20); ++spin) {}
    HAL_IO_Out8(0x3F8, static_cast<uint8_t>(text[i]));
  }
}

[[noreturn, gnu::used]] void double_fault_task() noexcept {
  if (g_firmware_call_active)
    hal_x86_firmware_fault_recover();

  // The interrupted state was saved into kernel_tss by the task switch.
  uint32_t cr2;
  __asm__ volatile("mov %%cr2, %0" : "=r"(cr2));
  const tss_entry_t &f = kernel_tss;
  char text[640];
  size_t length = 0;
  const auto sink = [&](char c) {
    if (length < sizeof(text)) text[length++] = c;
  };
  kstd::format_dst(sink, "\r\nDOUBLE FAULT EIP {:08x} CS {:04x} EFLAGS {:08x} ESP {:08x} SS {:04x}\r\n",
                   f.eip, f.cs & 0xFFFF, f.eflags, f.esp, f.ss & 0xFFFF);
  kstd::format_dst(sink, " EAX {:08x} EBX {:08x} ECX {:08x} EDX {:08x} ESI {:08x} EDI {:08x}\r\n",
                   f.eax, f.ebx, f.ecx, f.edx, f.esi, f.edi);
  kstd::format_dst(sink, " EBP {:08x} CR2 {:08x} CR3 {:08x} ESP0 {:08x}\r\nBacktrace:",
                   f.ebp, cr2, f.cr3, f.esp0);
  // Walk the EBP chain only while frames stay inside [EBP, ESP0) of the
  // faulting stack, strictly ascending: that range is known to be mapped,
  // so a corrupt chain cannot fault this task too.
  uint32_t ebp = f.ebp;
  const uint32_t top = f.esp0;
  for (int depth = 0; depth < 12; ++depth) {
    if ((ebp & 3u) || ebp < f.ebp || ebp + 8 > top) break;
    const auto *frame = reinterpret_cast<const uint32_t *>(ebp);
    const uint32_t ret = frame[1];
    if (!ret) break;
    kstd::format_dst(sink, " {:08x}", ret);
    if (frame[0] <= ebp) break;
    ebp = frame[0];
  }
  // Reference point so backtrace addresses can be mapped against `nm hal.elf`.
  kstd::format_dst(sink, "\r\nHAL double_fault_task at {:08x}\r\nSystem halted.\r\n",
                   reinterpret_cast<uintptr_t>(&double_fault_task));
  double_fault_write(text, length);
  for (;;) __asm__ volatile("cli; hlt");
}

void init_double_fault_tss() noexcept {
  for (auto &b: reinterpret_cast<uint8_t (&)[sizeof(tss_entry_t)]>(double_fault_tss)) b = 0;
  uint32_t cr3;
  __asm__ volatile("mov %%cr3, %0" : "=r"(cr3));
  // Kernel-half page tables are shared by every address space, so the boot
  // directory reaches this code, stack and the TSSs whatever CR3 faulted.
  double_fault_tss.cr3 = cr3;
  double_fault_tss.eip = reinterpret_cast<uint32_t>(&double_fault_task);
  double_fault_tss.eflags = 0x2;// IF clear
  double_fault_tss.esp = reinterpret_cast<uint32_t>(double_fault_stack + sizeof(double_fault_stack)) & ~15u;
  double_fault_tss.esp0 = double_fault_tss.esp;
  double_fault_tss.cs = GDT_SELECTOR_KERNEL_CODE;
  double_fault_tss.ss = double_fault_tss.ss0 = GDT_SELECTOR_KERNEL_DATA;
  double_fault_tss.ds = double_fault_tss.es = GDT_SELECTOR_KERNEL_DATA;
  double_fault_tss.fs = double_fault_tss.gs = GDT_SELECTOR_KERNEL_DATA;
  double_fault_tss.iomap_base = sizeof(tss_entry_t);

  kernel_gdt.set_entry(DOUBLE_FAULT_SLOT,
                       reinterpret_cast<uint32_t>(&double_fault_tss), sizeof(tss_entry_t) - 1,
                       Descriptor::PRESENT | Descriptor::ACCESS | Descriptor::EXECUTABLE,
                       static_cast<Granularity>(0));
}
}// namespace

void init_gdt() {
  // Slot 0: Null Descriptor
  kernel_gdt.set_entry(0, 0, 0, static_cast<Descriptor>(0), static_cast<Granularity>(0));

  // Flat memory model rules for 386/486:
  // Base = 0, Limit = 0xFFFFF. Combined with 4K Granularity, this spans the full 4GB space.
  constexpr uint32_t base = 0x00000000;
  constexpr uint32_t limit = 0xFFFFF;
  constexpr Granularity flags = Granularity::BIG_PAGES_4K | Granularity::X32;

  // Slot 1: Kernel Code
  kernel_gdt.set_entry(1, base, limit,
                       Descriptor::PRESENT | Descriptor::CODE_DATA | Descriptor::EXECUTABLE | Descriptor::READWRITE,
                       flags);

  // Slot 2: Kernel Data
  kernel_gdt.set_entry(2, base, limit,
                       Descriptor::PRESENT | Descriptor::CODE_DATA | Descriptor::READWRITE,
                       flags);

  // Slot 3: User Data (DPL bits are set via Descriptor::DPL)
  kernel_gdt.set_entry(3, base, limit,
                       Descriptor::PRESENT | Descriptor::CODE_DATA | Descriptor::READWRITE | Descriptor::DPL3,
                       flags);

  // Slot 4: User Code
  kernel_gdt.set_entry(4, base, limit,
                       Descriptor::PRESENT | Descriptor::CODE_DATA | Descriptor::EXECUTABLE | Descriptor::READWRITE | Descriptor::DPL3,
                       flags);

  // Slot 5: Task State Segment (32-bit TSS, byte granularity)
  for (auto &b: reinterpret_cast<uint8_t (&)[sizeof(tss_entry_t)]>(kernel_tss)) b = 0;
  kernel_tss.ss0 = GDT_SELECTOR_KERNEL_DATA;
  kernel_tss.iomap_base = kIoBitmapOff;
  for (auto &b: kernel_tss_block.io_bitmap) b = 0xFF;
  kernel_tss_block.terminator = 0xFF;

  kernel_gdt.set_entry(5,
                       reinterpret_cast<uint32_t>(&kernel_tss_block), sizeof(KernelTssBlock) - 1,
                       Descriptor::PRESENT | Descriptor::ACCESS | Descriptor::EXECUTABLE,
                       static_cast<Granularity>(0));

  init_double_fault_tss();

  kernel_gdt.install();

  __asm__ volatile("ltr %w0" ::"r"(GDT_SELECTOR_TSS));
}

bool gdt_set_entry(size_t idx, const gdt_entry_t &entry) noexcept {
  // Slots 0..5 belong to the kernel's flat model and the TSS.
  if (idx < 6 || idx >= FIRMWARE_SLOT_END) return false;
  kernel_gdt.gdt[idx] = entry;
  return true;
}

bool gdt_is_firmware_code_selector(uint16_t selector) noexcept {
  if ((selector & 7u) != 0) return false;
  const size_t idx = selector >> 3;
  if (idx < 6 || idx >= FIRMWARE_SLOT_END) return false;
  const uint8_t access = kernel_gdt.gdt[idx].access;
  return (access & 0x9Au) == 0x9Au && (access & 0x60u) == 0;
}

bool gdt_is_firmware_data_selector(uint16_t selector) noexcept {
  if ((selector & 7u) != 0) return false;
  const size_t idx = selector >> 3;
  if (idx < 6 || idx >= FIRMWARE_SLOT_END) return false;
  const uint8_t access = kernel_gdt.gdt[idx].access;
  return (access & 0x92u) == 0x92u && (access & 0x08u) == 0 && (access & 0x60u) == 0;
}

void tss_set_esp0(uint32_t esp0) noexcept {
  kernel_tss.esp0 = esp0;
}

uint32_t tss_get_esp0() noexcept {
  return kernel_tss.esp0;
}

void tss_load_io_bitmap(const V86PortPolicy &policy) noexcept {
  if (policy.generation() == g_io_bitmap_generation) return;
  policy.build_bitmap(kernel_tss_block.io_bitmap, sizeof(kernel_tss_block.io_bitmap));
  g_io_bitmap_generation = policy.generation();
}

void tss_enable_io_bitmap(bool enable) noexcept {
  kernel_tss.iomap_base = enable ? kIoBitmapOn : kIoBitmapOff;
}

void reload_gdt() {
  kernel_gdt.install();
}
}// namespace hal::x86

UNDOS_HAL_API_DEF void HAL_CPU_SetKernelStack(kernel::VirtualAddress kernel_stack_top) noexcept {
  hal::x86::tss_set_esp0(static_cast<uint32_t>(kernel_stack_top.value));
}

UNDOS_HAL_API_DEF kernel::VirtualAddress HAL_CPU_GetKernelStack() noexcept {
  return kernel::VirtualAddress(hal::x86::tss_get_esp0());
}
