#pragma once

#include <stddef.h>
#include <stdint.h>

namespace hal::x86 {

enum class V86PicPort : uint8_t { Other, Pic, Unsupported };
enum class V86PicResult : uint8_t { Ok, Unsupported, Unreconciled };
enum class V86PicDeliveryResult : uint8_t { Delivered, None, Unreconciled };
enum class V86PicBeginResult : uint8_t { Ready, Busy, Unavailable, Unreconciled };
enum class V86IoResult : uint8_t { Ok, Unsupported, Unreconciled };

// ISA chipsets may decode the neighboring port ranges incompletely.
constexpr V86PicPort v86_classify_pic_port(uint16_t port, unsigned width) noexcept {
  if ((width != 1 && width != 2 && width != 4) ||
      static_cast<uint32_t>(port) + width > 0x10000u)
    return V86PicPort::Unsupported;
  for (unsigned i = 0; i < width; ++i) {
    const uint32_t p = static_cast<uint32_t>(port) + i;
    if ((p >= 0x20 && p <= 0x3f) || (p >= 0xa0 && p <= 0xbf)) {
      if (width == 1 && (p == 0x20 || p == 0x21 || p == 0xa0 || p == 0xa1))
        return V86PicPort::Pic;
      return V86PicPort::Unsupported;
    }
  }
  return V86PicPort::Other;
}

struct V86InterruptWindow {
  bool enabled = false;
  bool sti_shadow = false;

  void cli() noexcept { enabled = false; sti_shadow = false; }
  void sti() noexcept { sti_shadow = !enabled; enabled = true; }
  void restore(bool value) noexcept { enabled = value; sti_shadow = false; }
  void instruction_completed() noexcept { sti_shadow = false; }
  bool permits_irq() const noexcept { return enabled && !sti_shadow; }
};

// Do not arm an internal single-step where x86 may defer #DB or report it
// between iterations. This is intentionally narrower than the instruction set.
template<typename ReadByte>
bool v86_sti_next_step_supported(ReadByte read_byte) noexcept {
  for (uint8_t offset = 0; offset < 15; ++offset) {
    const uint8_t opcode = read_byte(offset);
    if (opcode == 0xf0 || opcode == 0xf2 || opcode == 0xf3) return false;
    if (opcode == 0x26 || opcode == 0x2e || opcode == 0x36 || opcode == 0x3e ||
        opcode == 0x64 || opcode == 0x65 || opcode == 0x66 || opcode == 0x67)
      continue;
    if (opcode == 0x17 || opcode == 0xcc || opcode == 0xf1) return false;
    if (opcode == 0x8e) {
      if (offset == 14) return false;
      return (read_byte(static_cast<uint8_t>(offset + 1)) & 0x38u) != 0x10u;
    }
    if (opcode == 0x0f) {
      if (offset == 14) return false;
      if (read_byte(static_cast<uint8_t>(offset + 1)) == 0xb2) return false;
    }
    return true;
  }
  return false;
}

struct V86PicFrame {
  uint16_t stack;
  uint16_t cs;
  uint16_t ip;
};

struct V86PicDelivery {
  uint8_t vector = 0;
  uint8_t irq = 0;
  bool spurious = false;
};

template<typename PortIo>
class V86PhysicalPic {
 public:
  explicit V86PhysicalPic(PortIo &io) noexcept : io_(io) {}
  uint8_t read_isr(bool slave) noexcept {
    const uint16_t port = slave ? 0xa0 : 0x20;
    io_.write(port, 0x0b);
    const uint8_t value = io_.read(port);
    io_.write(port, 0x0a);
    return value;
  }
  uint8_t read_irr(bool slave) noexcept {
    const uint16_t port = slave ? 0xa0 : 0x20;
    io_.write(port, 0x0a);
    return io_.read(port);
  }
  uint8_t read_mask(bool slave) noexcept { return io_.read(slave ? 0xa1 : 0x21); }
  void set_masks(uint8_t master, uint8_t slave) noexcept {
    io_.write(0x21, master);
    io_.write(0xa1, slave);
  }
  void specific_eoi(bool slave, uint8_t line) noexcept {
    io_.write(slave ? 0xa0 : 0x20, static_cast<uint8_t>(0x60 | line));
  }

 private:
  PortIo &io_;
};

// Hardware supplies read_isr, read_irr, read_mask, set_masks and specific_eoi.
// Callers serialize all operations with IF clear. routing_proven includes a
// known native OCW3 IRR read selection, which the hardware adapter restores.
template<typename Hardware>
class V86Pic {
 public:
  explicit V86Pic(Hardware &hardware) noexcept : hardware_(hardware) {}

  V86PicBeginResult begin(bool routing_proven, uint8_t native_master_mask,
                          uint8_t native_slave_mask) noexcept {
    if (!routing_proven) return V86PicBeginResult::Unavailable;
    if (active_ ||
        hardware_.read_mask(false) != native_master_mask ||
        hardware_.read_mask(true) != native_slave_mask ||
        hardware_.read_isr(false) || hardware_.read_isr(true) ||
        hardware_.read_irr(false) || hardware_.read_irr(true) ||
        hardware_.read_mask(false) != native_master_mask ||
        hardware_.read_mask(true) != native_slave_mask)
      return V86PicBeginResult::Busy;
    saved_master_mask_ = native_master_mask;
    saved_slave_mask_ = native_slave_mask;
    master_ = Controller{};
    slave_ = Controller{};
    master_.base = 0x08;
    slave_.base = 0x70;
    master_.mask = static_cast<uint8_t>(native_master_mask & ~0x04u);
    slave_.mask = static_cast<uint8_t>(native_slave_mask & ~0xc0u);
    active_ = true;
    return update_masks() ? V86PicBeginResult::Ready : V86PicBeginResult::Unreconciled;
  }

  V86PicResult read(uint16_t port, uint8_t &value) const noexcept {
    if (!active_ || v86_classify_pic_port(port, 1) != V86PicPort::Pic)
      return V86PicResult::Unsupported;
    const bool slave = port >= 0xa0;
    const auto &pic = slave ? slave_ : master_;
    if (pic.init != Init::Ready) return V86PicResult::Unsupported;
    if (port & 1u) {
      value = pic.mask;
    } else if (pic.read_isr) {
      value = pic.isr;
    } else {
      value = pic.pending;
      if (!slave && first_eligible(slave_.pending, slave_.mask, slave_.isr) >= 0)
        value |= 0x04;
    }
    return V86PicResult::Ok;
  }

  V86PicResult write(uint16_t port, uint8_t value) noexcept {
    if (!active_ || v86_classify_pic_port(port, 1) != V86PicPort::Pic)
      return V86PicResult::Unsupported;
    const bool slave = port >= 0xa0;
    auto &pic = slave ? slave_ : master_;
    if (port & 1u) return write_data(pic, slave, value);
    if (pic.init != Init::Ready) return V86PicResult::Unsupported;
    if (value == 0x11) {
      if (owned_master_ || owned_slave_ || master_.pending || slave_.pending ||
          spurious_master_ || spurious_slave_ || master_.isr || slave_.isr ||
          depth_)
        return V86PicResult::Unsupported;
      pic.init = Init::Vector;
      return update_masks() ? V86PicResult::Ok : V86PicResult::Unreconciled;
    }
    if (value == 0x0a || value == 0x0b) {
      pic.read_isr = value == 0x0b;
      return V86PicResult::Ok;
    }
    if (value == 0x20 || (value >= 0x60 && value <= 0x67))
      return eoi(pic, slave, value);
    return V86PicResult::Unsupported;
  }

  V86PicResult accept_irq(uint8_t irq) noexcept {
    if (!active_ || irq >= 16 || irq == 2 || !physical_masks_intact())
      return V86PicResult::Unreconciled;
    const uint8_t master_isr = hardware_.read_isr(false);
    const uint8_t slave_isr = hardware_.read_isr(true);
    if (irq < 8) {
      const auto bit = static_cast<uint8_t>(1u << irq);
      if (irq == 7 && !(master_isr & bit)) {
        if (spurious_master_ || master_isr != owned_master_ || slave_isr != owned_slave_)
          return V86PicResult::Unreconciled;
        spurious_master_ = true;
        return V86PicResult::Ok;
      }
      if ((owned_master_ & bit) || master_isr != static_cast<uint8_t>(owned_master_ | bit) ||
          slave_isr != owned_slave_)
        return V86PicResult::Unreconciled;
      owned_master_ |= bit;
      master_.pending |= bit;
      return V86PicResult::Ok;
    }
    const auto bit = static_cast<uint8_t>(1u << (irq - 8));
    if (!(master_isr & 0x04u) || (owned_master_ & 0x04u))
      return V86PicResult::Unreconciled;
    if (irq == 15 && !(slave_isr & bit)) {
      if (spurious_slave_ || master_isr != static_cast<uint8_t>(owned_master_ | 0x04u) ||
          slave_isr != owned_slave_)
        return V86PicResult::Unreconciled;
      owned_master_ |= 0x04;
      spurious_slave_ = true;
      return V86PicResult::Ok;
    }
    if ((owned_slave_ & bit) ||
        master_isr != static_cast<uint8_t>(owned_master_ | 0x04u) ||
        slave_isr != static_cast<uint8_t>(owned_slave_ | bit))
      return V86PicResult::Unreconciled;
    owned_master_ |= 0x04;
    owned_slave_ |= bit;
    slave_.pending |= bit;
    return V86PicResult::Ok;
  }

  // Returns false if no IRQ is currently eligible. The caller must not enter
  // the guest until it has successfully pushed the matching frame.
  V86PicDeliveryResult deliver(V86InterruptWindow &window, V86PicFrame frame,
                               V86PicDelivery &delivery) noexcept {
    if (!active_ || !window.permits_irq() ||
        master_.init != Init::Ready || slave_.init != Init::Ready)
      return V86PicDeliveryResult::None;
    if (!physical_masks_intact()) return V86PicDeliveryResult::Unreconciled;
    uint8_t slave_pending = slave_.pending;
    if (spurious_slave_) slave_pending |= 0x80;
    const int slave_line = first_eligible(slave_pending, slave_.mask, slave_.isr);
    uint8_t master_pending = master_.pending;
    if (spurious_master_) master_pending |= 0x80;
    if (slave_line >= 0) master_pending |= 0x04;
    const int master_line = first_eligible(master_pending, master_.mask, master_.isr);
    if (master_line < 0) return V86PicDeliveryResult::None;
    if (depth_ == MaxFrames) return V86PicDeliveryResult::Unreconciled;

    delivery = {};
    if (master_line == 2) {
      const auto bit = static_cast<uint8_t>(1u << slave_line);
      delivery.irq = static_cast<uint8_t>(8 + slave_line);
      delivery.vector = static_cast<uint8_t>(slave_.base + slave_line);
      delivery.spurious = slave_line == 7 && spurious_slave_;
      if (delivery.spurious) spurious_slave_ = false;
      else { slave_.pending &= static_cast<uint8_t>(~bit); slave_.isr |= bit; }
      master_.isr |= 0x04;
    } else {
      const auto bit = static_cast<uint8_t>(1u << master_line);
      delivery.irq = static_cast<uint8_t>(master_line);
      delivery.vector = static_cast<uint8_t>(master_.base + master_line);
      delivery.spurious = master_line == 7 && spurious_master_;
      if (delivery.spurious) spurious_master_ = false;
      else { master_.pending &= static_cast<uint8_t>(~bit); master_.isr |= bit; }
    }
    frames_[depth_++] = {frame, delivery.irq, delivery.spurious, false};
    window.cli();
    return V86PicDeliveryResult::Delivered;
  }

  bool complete_iret(V86PicFrame frame) noexcept {
    if (!depth_) return false;
    const auto &top = frames_[depth_ - 1].frame;
    if (top.stack != frame.stack || top.cs != frame.cs || top.ip != frame.ip)
      return false;
    --depth_;
    return true;
  }

  bool reconciled() noexcept {
    return active_ && !depth_ && !owned_master_ && !owned_slave_ &&
           !master_.pending && !slave_.pending && !master_.isr && !slave_.isr &&
           !spurious_master_ && !spurious_slave_ &&
           master_.init == Init::Ready && slave_.init == Init::Ready &&
           hardware_.read_mask(false) == physical_master_mask_ &&
           hardware_.read_mask(true) == physical_slave_mask_ &&
           !hardware_.read_isr(false) && !hardware_.read_isr(true);
  }

  bool finish() noexcept {
    if (!reconciled()) return false;
    hardware_.set_masks(saved_master_mask_, saved_slave_mask_);
    if (hardware_.read_mask(false) != saved_master_mask_ ||
        hardware_.read_mask(true) != saved_slave_mask_)
      return false;
    active_ = false;
    physical_masks_owned_ = false;
    return true;
  }

 private:
  enum class Init : uint8_t { Ready, Vector, Cascade, Mode };
  struct Controller {
    uint8_t base = 0;
    uint8_t mask = 0xff;
    uint8_t pending = 0;
    uint8_t isr = 0;
    bool read_isr = false;
    Init init = Init::Ready;
  };
  struct Frame {
    V86PicFrame frame{};
    uint8_t irq = 0;
    bool spurious = false;
    bool spurious_eoi = false;
  };
  static constexpr size_t MaxFrames = 32;

  static int first_eligible(uint8_t pending, uint8_t mask, uint8_t isr) noexcept {
    for (int line = 0; line < 8; ++line) {
      const auto bit = static_cast<uint8_t>(1u << line);
      if (isr & bit) return -1;
      if ((pending & bit) && !(mask & bit)) return line;
    }
    return -1;
  }

  bool update_masks() noexcept {
    if (physical_masks_owned_ && !physical_masks_intact()) return false;
    physical_master_mask_ = master_.init != Init::Ready || slave_.init != Init::Ready ? 0xff : master_.mask;
    physical_slave_mask_ = master_.init != Init::Ready || slave_.init != Init::Ready ? 0xff : slave_.mask;
    physical_masks_owned_ = true;
    hardware_.set_masks(physical_master_mask_, physical_slave_mask_);
    return physical_masks_intact();
  }

  bool physical_masks_intact() noexcept {
    return hardware_.read_mask(false) == physical_master_mask_ &&
           hardware_.read_mask(true) == physical_slave_mask_;
  }

  V86PicResult write_data(Controller &pic, bool slave, uint8_t value) noexcept {
    switch (pic.init) {
      case Init::Vector:
        if (value & 7u) return V86PicResult::Unsupported;
        pic.base = value;
        pic.init = Init::Cascade;
        return V86PicResult::Ok;
      case Init::Cascade:
        if (value != (slave ? 0x02 : 0x04)) return V86PicResult::Unsupported;
        pic.init = Init::Mode;
        return V86PicResult::Ok;
      case Init::Mode:
        if (value != 0x01) return V86PicResult::Unsupported;
        pic.init = Init::Ready;
        pic.mask = 0;
        pic.read_isr = false;
        return update_masks() ? V86PicResult::Ok : V86PicResult::Unreconciled;
      case Init::Ready:
        pic.mask = value;
        return update_masks() ? V86PicResult::Ok : V86PicResult::Unreconciled;
    }
    return V86PicResult::Unsupported;
  }

  V86PicResult eoi(Controller &pic, bool slave, uint8_t command) noexcept {
    if (!physical_masks_intact() ||
        hardware_.read_isr(false) != owned_master_ ||
        hardware_.read_isr(true) != owned_slave_)
      return V86PicResult::Unreconciled;
    if (depth_) {
      auto &top = frames_[depth_ - 1];
      if (top.spurious && ((top.irq == 7 && !slave) ||
                           (top.irq == 15 && slave))) {
        if ((command != 0x20 && command != 0x67) || top.spurious_eoi)
          return V86PicResult::Unsupported;
        top.spurious_eoi = true;
        return V86PicResult::Ok;
      }
    }
    int line = -1;
    for (int i = 0; i < 8; ++i) {
      if (pic.isr & (1u << i)) { line = i; break; }
    }
    if (line < 0 || (command != 0x20 && (command & 7u) != static_cast<unsigned>(line)))
      return V86PicResult::Unsupported;
    const auto bit = static_cast<uint8_t>(1u << line);
    if (!slave && line == 2 && (slave_.isr || owned_slave_))
      return V86PicResult::Unsupported;
    if (!slave && line == 2 && hardware_.read_isr(true))
      return V86PicResult::Unreconciled;
    auto &owned = slave ? owned_slave_ : owned_master_;
    if (!(owned & bit) || !(hardware_.read_isr(slave) & bit))
      return V86PicResult::Unreconciled;
    hardware_.specific_eoi(slave, static_cast<uint8_t>(line));
    owned &= static_cast<uint8_t>(~bit);
    pic.isr &= static_cast<uint8_t>(~bit);
    if (hardware_.read_isr(false) != owned_master_ ||
        hardware_.read_isr(true) != owned_slave_)
      return V86PicResult::Unreconciled;
    return V86PicResult::Ok;
  }

  Hardware &hardware_;
  Controller master_{};
  Controller slave_{};
  Frame frames_[MaxFrames]{};
  size_t depth_ = 0;
  uint8_t owned_master_ = 0;
  uint8_t owned_slave_ = 0;
  uint8_t saved_master_mask_ = 0;
  uint8_t saved_slave_mask_ = 0;
  uint8_t physical_master_mask_ = 0xff;
  uint8_t physical_slave_mask_ = 0xff;
  bool spurious_master_ = false;
  bool spurious_slave_ = false;
  bool active_ = false;
  bool physical_masks_owned_ = false;
};

template<typename Pic, typename Io>
V86IoResult v86_port_read(bool mediated, Pic &pic, Io &io, uint16_t port,
                          unsigned width, uint32_t &value) noexcept {
  if (mediated) {
    const auto classification = v86_classify_pic_port(port, width);
    if (classification == V86PicPort::Unsupported) return V86IoResult::Unsupported;
    if (classification == V86PicPort::Pic) {
      uint8_t byte = 0;
      const auto result = pic.read(port, byte);
      if (result == V86PicResult::Unreconciled) return V86IoResult::Unreconciled;
      if (result != V86PicResult::Ok) return V86IoResult::Unsupported;
      value = byte;
      return V86IoResult::Ok;
    }
  }
  value = io.read_width(port, width);
  return V86IoResult::Ok;
}

template<typename Pic, typename Io>
V86IoResult v86_port_write(bool mediated, Pic &pic, Io &io, uint16_t port,
                           unsigned width, uint32_t value) noexcept {
  if (mediated) {
    const auto classification = v86_classify_pic_port(port, width);
    if (classification == V86PicPort::Unsupported) return V86IoResult::Unsupported;
    if (classification == V86PicPort::Pic) {
      const auto result = pic.write(port, static_cast<uint8_t>(value));
      if (result == V86PicResult::Unreconciled) return V86IoResult::Unreconciled;
      return result == V86PicResult::Ok ? V86IoResult::Ok : V86IoResult::Unsupported;
    }
  }
  io.write_width(port, width, value);
  return V86IoResult::Ok;
}

}// namespace hal::x86
