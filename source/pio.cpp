/**
 * pio.cpp
 *
 * Copyright (c) 2024 Mateusz Stadnik <matgla@live.com>
 *
 * Distributed under the terms of the MIT License.
 */
#include "pio.hpp"
#include "gpio.hpp"
#include "renode_log.hpp"

#include <algorithm>
#include <format>
#include <limits>
#include <stdexcept>

namespace piosim
{

namespace
{

constexpr uint32_t sm_stride = 0x18;
constexpr uint64_t synchronizer_latency = 2;
// A pin set by the program is visible to it after 4 cycles, 2 with the synchronizer bypassed. The output register and
// the synchronizer give 3 and 1, so there is one more register. Measured on RP2350
constexpr uint64_t input_latency = 1;

enum Address : uint32_t
{
  CTRL = 0x000,
  FSTAT = 0x004,
  FDEBUG = 0x008,
  FLEVEL = 0x00c,
  TXF0 = 0x010,
  RXF0 = 0x020,
  IRQ = 0x030,
  IRQ_FORCE = 0x034,
  INPUT_SYNC_BYPASS = 0x038,
  DBG_PADOUT = 0x03c,
  DBG_PADOE = 0x040,
  DBG_CFGINFO = 0x044,
  INSTR_MEM0 = 0x048,
  SM0_CLKDIV = 0x0c8,
  SM0_EXECCTRL = 0x0cc,
  SM0_SHIFTCTRL = 0x0d0,
  SM0_ADDR = 0x0d4,
  SM0_INSTR = 0x0d8,
  SM0_PINCTRL = 0x0dc,
  INTR = 0x128,
  IRQ0_INTE = 0x12c,
  IRQ0_INTF = 0x130,
  IRQ0_INTS = 0x134,
  IRQ1_INTE = 0x138,
  IRQ1_INTF = 0x13c,
  IRQ1_INTS = 0x140,
};

} // namespace

std::unique_ptr<PioSimulator> &PioSimulator::slot(int id)
{
  if (id < 0 || static_cast<std::size_t>(id) >= self_.size())
  {
    throw std::out_of_range(std::format("PIO id {} out of range", id));
  }
  return self_[static_cast<std::size_t>(id)];
}

// Every entry point tolerates a closed or never opened instance: Renode may access or dispose a PIO block of a new
// machine after the previous machine with the same id was already closed.
PioSimulator &PioSimulator::get(int id)
{
  auto &instance = slot(id);
  if (instance == nullptr)
  {
    init(id);
  }
  return *instance;
}

void PioSimulator::init(int id)
{
  slot(id) = std::unique_ptr<PioSimulator>(new PioSimulator(static_cast<uint32_t>(id), 0));
}

void PioSimulator::reset(int id)
{
  // Cycles are counted from the start of the emulation, a reset does not turn the time back
  if (slot(id) != nullptr)
  {
    Stream *streams = slot(id)->streams_;
    slot(id) = std::unique_ptr<PioSimulator>(new PioSimulator(static_cast<uint32_t>(id), slot(id)->cycle()));
    slot(id)->attach_streams(streams);
  }
}

void PioSimulator::close(int id)
{
  slot(id).reset();
}

bool PioSimulator::is_open(int id)
{
  return slot(id) != nullptr;
}

PioSimulator::PioSimulator(uint32_t id, uint64_t cycle)
  : id_{id}
  , shared_{}
  , sm_{
      PioStatemachine{0, shared_},
      PioStatemachine{1, shared_},
      PioStatemachine{2, shared_},
      PioStatemachine{3, shared_},
    }
{
  shared_.cycle = cycle;
  renode_log(LogLevel::Debug, "Created PIOSIM emulator");
}

// ---- Registers ----

void PioSimulator::write_memory(uint32_t address, uint32_t value)
{
  run_forced();
  if (address >= Address::TXF0 && address < Address::RXF0)
  {
    sm_[(address - Address::TXF0) / 4].push_tx(value);
    return;
  }
  if (address >= Address::INSTR_MEM0 && address < Address::SM0_CLKDIV)
  {
    shared_.program[(address - Address::INSTR_MEM0) / 4] = static_cast<uint16_t>(value);
    for (auto &sm : sm_)
    {
      sm.resume(shared_.cycle);
    }
    return;
  }
  if (address >= Address::SM0_CLKDIV && address < Address::INTR)
  {
    const uint32_t index = (address - Address::SM0_CLKDIV) / sm_stride;
    auto &sm = sm_[index];
    switch (address - index * sm_stride)
    {
    case Address::SM0_CLKDIV:
      sm.clock_divider_register(value);
      return;
    case Address::SM0_EXECCTRL:
      sm.exec_control_register(value);
      return;
    case Address::SM0_SHIFTCTRL:
      sm.shift_control_register(value);
      return;
    case Address::SM0_INSTR:
      forced_[index] = static_cast<uint16_t>(value);
      any_forced_ = true;
      return;
    case Address::SM0_PINCTRL:
      sm.pin_control_register(value);
      return;
    }
  }
  switch (address)
  {
  case Address::CTRL:
    write_control(value);
    return;
  case Address::FDEBUG:
    shared_.fdebug &= ~value;
    return;
  case Address::IRQ:
    shared_.irq &= static_cast<uint8_t>(~value);
    wake_all(Stall::Irq, shared_.cycle);
    return;
  case Address::IRQ_FORCE:
    shared_.irq |= static_cast<uint8_t>(value);
    wake_all(Stall::Irq, shared_.cycle);
    return;
  case Address::INPUT_SYNC_BYPASS:
    sync_bypass_ = value;
    return;
  case Address::IRQ0_INTE:
  case Address::IRQ1_INTE:
    irq_enable_[address == Address::IRQ1_INTE] = value & 0xfff;
    return;
  case Address::IRQ0_INTF:
  case Address::IRQ1_INTF:
    irq_force_[address == Address::IRQ1_INTF] = value & 0xfff;
    return;
  }

  renode_log(
    LogLevel::Warning,
    std::format("unhandled write at: 0x{:x}, value: 0x{:x}", address, value));
}

uint32_t PioSimulator::read_memory(uint32_t address)
{
  if (any_forced_)
  {
    // The bus read right after a write to SMx_INSTR still sees the state from before that instruction. The SDK depends on
    // it: pio_sm_drain_tx_fifo has to execute one more instruction after the FIFO got empty
    const uint32_t fstat = read_fstat();
    run_forced();
    if (address == Address::FSTAT)
    {
      return fstat;
    }
  }

  if (address >= Address::RXF0 && address < Address::IRQ)
  {
    return sm_[(address - Address::RXF0) / 4].pop_rx();
  }
  if (address >= Address::SM0_CLKDIV && address < Address::INTR)
  {
    const uint32_t index = (address - Address::SM0_CLKDIV) / sm_stride;
    const auto &sm = sm_[index];
    switch (address - index * sm_stride)
    {
    case Address::SM0_CLKDIV:
      return sm.clock_divider_register();
    case Address::SM0_EXECCTRL:
      return sm.exec_control_register();
    case Address::SM0_SHIFTCTRL:
      return sm.shift_control_register();
    case Address::SM0_ADDR:
      return sm.program_counter();
    case Address::SM0_INSTR:
      return sm.current_instruction();
    case Address::SM0_PINCTRL:
      return sm.pin_control_register();
    }
  }
  switch (address)
  {
  case Address::CTRL:
    return read_control();
  case Address::FSTAT:
    return read_fstat();
  case Address::FDEBUG:
    for (const auto &sm : sm_)
    {
      shared_.fdebug |= sm.stall_flags();
    }
    return shared_.fdebug;
  case Address::FLEVEL:
    return read_flevel();
  case Address::IRQ:
    return shared_.irq;
  case Address::INPUT_SYNC_BYPASS:
    return sync_bypass_;
  case Address::DBG_PADOUT:
    return pad_out_;
  case Address::DBG_PADOE:
    return pad_enable_;
  case Address::DBG_CFGINFO:
    return 32u << 16 | 4u << 8 | 4u;
  case Address::INTR:
    return raw_interrupts();
  case Address::IRQ0_INTE:
    return irq_enable_[0];
  case Address::IRQ0_INTF:
    return irq_force_[0];
  case Address::IRQ0_INTS:
    return (raw_interrupts() & irq_enable_[0]) | irq_force_[0];
  case Address::IRQ1_INTE:
    return irq_enable_[1];
  case Address::IRQ1_INTF:
    return irq_force_[1];
  case Address::IRQ1_INTS:
    return (raw_interrupts() & irq_enable_[1]) | irq_force_[1];
  }

  renode_log(LogLevel::Warning, std::format("unhandled read from: 0x{:x}", address));
  return 0;
}

uint32_t PioSimulator::read_control() const
{
  uint32_t r = 0;
  for (uint32_t i = 0; i < sm_.size(); ++i)
  {
    r |= static_cast<uint32_t>(sm_[i].enabled()) << i;
  }
  return r;
}

void PioSimulator::write_control(uint32_t value)
{
  for (uint32_t i = 0; i < sm_.size(); ++i)
  {
    if ((value >> (4 + i) & 1) != 0)
    {
      sm_[i].restart();
    }
    if ((value >> (8 + i) & 1) != 0)
    {
      sm_[i].clock_divider_restart();
    }
    sm_[i].enable((value >> i & 1) != 0);
  }
}

uint32_t PioSimulator::read_fstat() const
{
  uint32_t r = 0;
  for (uint32_t i = 0; i < sm_.size(); ++i)
  {
    r |= static_cast<uint32_t>(sm_[i].rx_fifo().full()) << i;
    r |= static_cast<uint32_t>(sm_[i].rx_fifo().empty()) << (8 + i);
    r |= static_cast<uint32_t>(sm_[i].tx_fifo().full()) << (16 + i);
    r |= static_cast<uint32_t>(sm_[i].tx_fifo().empty()) << (24 + i);
  }
  return r;
}

uint32_t PioSimulator::read_flevel() const
{
  uint32_t r = 0;
  for (uint32_t i = 0; i < sm_.size(); ++i)
  {
    r |= static_cast<uint32_t>(sm_[i].tx_fifo().size()) << (i * 8);
    r |= static_cast<uint32_t>(sm_[i].rx_fifo().size()) << (i * 8 + 4);
  }
  return r;
}

uint32_t PioSimulator::raw_interrupts() const
{
  const uint32_t fstat = read_fstat();
  const uint32_t rx_not_empty = ~(fstat >> 8) & 0xf;
  const uint32_t tx_not_full = ~(fstat >> 16) & 0xf;
  return rx_not_empty | tx_not_full << 4 | (shared_.irq & 0xfu) << 8;
}

uint32_t PioSimulator::signals() const
{
  const uint32_t raw = raw_interrupts();
  const uint32_t irq0 = ((raw & irq_enable_[0]) | irq_force_[0]) != 0;
  const uint32_t irq1 = ((raw & irq_enable_[1]) | irq_force_[1]) != 0;
  return irq0 | irq1 << 1 | (raw >> 4 & 0xf) << 8 | (raw & 0xf) << 12;
}

// ---- Execution ----

// Instructions written to SMx_INSTR
void PioSimulator::run_forced()
{
  if (!any_forced_)
  {
    return;
  }
  any_forced_ = false;
  for (uint32_t i = 0; i < sm_.size(); ++i)
  {
    if (forced_[i] >= 0)
    {
      begin_cycle();
      sm_[i].execute_immediately(static_cast<uint16_t>(forced_[i]));
      forced_[i] = -1;
      finish_cycle();
    }
  }
}

uint64_t PioSimulator::next_event() const
{
  if (any_forced_ || has_new_inputs_.load(std::memory_order_acquire))
  {
    return shared_.cycle;
  }
  uint64_t next = std::numeric_limits<uint64_t>::max();
  for (const auto &sm : sm_)
  {
    if (sm.active())
    {
      next = std::min(next, sm.due_cycle());
    }
  }
  // Waiting state machines are woken up by the changes that are still in the synchronizers
  for (const auto *queue : {&bypassed_, &synchronized_})
  {
    if (!queue->empty())
    {
      next = std::min(next, queue->front().cycle);
    }
  }
  return std::max(next, shared_.cycle);
}

uint32_t PioSimulator::execute(uint32_t cycles)
{
  const uint64_t start = shared_.cycle;
  const uint64_t target = start + cycles;

  executing_ = true;
  pins_reported_ = false;
  run_forced();
  if (stop_on_pins_ && pins_reported_)
  {
    executing_ = false;
    return 0;
  }
  take_input_changes(synchronizer_latency);
  if (!serve_streams(0))
  {
    executing_ = false;
    return 0;
  }
  const uint32_t interrupt_lines = signals() & 3;

  while (true)
  {
    // Inputs matter only when an instruction is executed or a state machine waits for them
    bool waiting_for_pin = false;
    uint64_t next = std::numeric_limits<uint64_t>::max();
    for (const auto &sm : sm_)
    {
      if (sm.active())
      {
        next = std::min(next, sm.due_cycle());
      }
      waiting_for_pin |= sm.waits_for(Stall::Pin);
    }

    if (waiting_for_pin)
    {
      for (const auto *queue : {&bypassed_, &synchronized_})
      {
        if (!queue->empty() && queue->front().cycle <= next)
        {
          next = queue->front().cycle;
        }
      }
    }
    if (next >= target)
    {
      break;
    }
    shared_.cycle = std::max(shared_.cycle, next);

    apply_inputs(shared_.cycle);

    begin_cycle();
    for (auto &sm : sm_)
    {
      if (sm.active() && sm.due_cycle() <= shared_.cycle)
      {
        sm.step(target << 8);
      }
    }
    const uint8_t moved = finish_cycle();
    const bool stop = stop_on_pins_ && pins_reported_;
    if (moved != 0 || irq_changed_ || stop)
    {
      ++shared_.cycle;
      const bool served = serve_streams(moved);
      if (served && !stop && !irq_changed_ && (signals() & 3) == interrupt_lines)
      {
        continue;
      }
      if (shared_.cycle >= target)
      {
        report_skipped_pins();
      }
      executing_ = false;
      return static_cast<uint32_t>(shared_.cycle - start);
    }
  }

  if (cycles != 0)
  {
    apply_inputs(target - 1);
  }
  shared_.cycle = target;
  report_skipped_pins();
  executing_ = false;
  return cycles;
}

// Input changes that passed the synchronizers up to the given cycle
void PioSimulator::apply_inputs(uint64_t cycle)
{
  bool changed = false;
  for (auto *queue : {&bypassed_, &synchronized_})
  {
    while (!queue->empty() && queue->front().cycle <= cycle)
    {
      const auto &change = queue->front();
      shared_.inputs = (shared_.inputs & ~change.mask) | (change.levels & change.mask);
      queue->pop_front();
      changed = true;
    }
  }
  if (changed)
  {
    wake_all(Stall::Pin, cycle);
  }
}

void PioSimulator::begin_cycle()
{
  shared_.outputs = {};
}

// Moves words between FIFOs and streams. Returns false when the caller has to serve one of the moved FIFOs
// or a stream has ended and its FIFO still requests
bool PioSimulator::serve_streams(uint8_t moved)
{
  bool served = true;
  for (uint32_t i = 0; i < sm_.size(); ++i)
  {
    auto &sm = sm_[i];
    if (streams_ != nullptr)
    {
      auto &tx = streams_[i];
      while (tx.used < tx.count && !sm.tx_fifo().full())
      {
        sm.push_tx(tx.words[tx.used++]);
      }
      served &= tx.count == 0 || tx.used < tx.count || sm.tx_fifo().full();
      auto &rx = streams_[sm_.size() + i];
      while (rx.used < rx.count && !sm.rx_fifo().empty())
      {
        rx.words[rx.used++] = sm.pop_rx();
      }
      served &= rx.count == 0 || rx.used < rx.count || sm.rx_fifo().empty();
    }
    served &= (moved >> i & 1) == 0 || sm.tx_fifo().full();
    served &= (moved >> (4 + i) & 1) == 0 || sm.rx_fifo().empty();
  }
  return served;
}

// Applies what the state machines did. Returns the FIFOs that were used
uint8_t PioSimulator::finish_cycle()
{
  const auto o = shared_.outputs;
  irq_changed_ = (o.irq_set | o.irq_clear) != 0;
  if (irq_changed_)
  {
    shared_.irq = static_cast<uint8_t>((shared_.irq & ~o.irq_clear) | o.irq_set);
    wake_all(Stall::Irq, shared_.cycle + 1);
  }

  if ((o.level_mask | o.enable_mask) != 0)
  {
    const uint32_t out = (pad_out_ & ~o.level_mask) | (o.level & o.level_mask);
    const uint32_t enable = (pad_enable_ & ~o.enable_mask) | (o.enable & o.enable_mask);
    const uint32_t levels_changed = out ^ pad_out_;
    const uint32_t enables_changed = enable ^ pad_enable_;
    if (enables_changed != 0)
    {
      // A released pin keeps its last level, so that level has to be known first
      report_skipped_pins();
    }
    pad_out_ = out;
    pad_enable_ = enable;
    // The receiver of reports sees only the last level of an unwatched pin, so its edges are followed here
    const uint32_t driven = levels_changed & unwatched_ & enable & ~enables_changed;
    if (driven != 0)
    {
      rose_ |= driven & out;
      fell_ |= driven & ~out;
      add_input_change(out, driven, 1 + synchronizer_latency);
    }
    const uint32_t watched = ((levels_changed & ~unwatched_) | enables_changed) & ~unconnected_;
    if (report_all_writes_ || watched != 0 || (!executing_ && (levels_changed | enables_changed) != 0))
    {
      report_pins();
    }
    else if ((levels_changed | enables_changed) != 0)
    {
      pins_skipped_ = true;
    }
  }
  return o.fifo_moved;
}

void PioSimulator::report_pins()
{
  const uint32_t rose = rose_;
  const uint32_t fell = fell_;
  rose_ = 0;
  fell_ = 0;
  pins_skipped_ = false;
  pins_reported_ = true;
  renode_drive_pins(id_, shared_.cycle, pad_out_, pad_enable_, rose, fell);
  // The pads follow in the next cycle, then the synchronizers
  take_input_changes(1 + synchronizer_latency);
}

void PioSimulator::report_skipped_pins()
{
  if (pins_skipped_)
  {
    report_pins();
  }
}

void PioSimulator::wake_all(Stall reason, uint64_t cycle)
{
  for (auto &sm : sm_)
  {
    sm.wake(reason, cycle);
  }
}

void PioSimulator::set_inputs(uint32_t levels, uint32_t mask)
{
  const std::lock_guard lock{new_inputs_mutex_};
  new_inputs_.push_back({.cycle = 0, .levels = levels, .mask = mask});
  has_new_inputs_.store(true, std::memory_order_release);
}

void PioSimulator::take_input_changes(uint64_t latency)
{
  if (!has_new_inputs_.load(std::memory_order_acquire))
  {
    return;
  }
  const std::lock_guard lock{new_inputs_mutex_};
  for (const auto &change : new_inputs_)
  {
    add_input_change(change.levels, change.mask, latency);
  }
  new_inputs_.clear();
  has_new_inputs_.store(false, std::memory_order_relaxed);
}

void PioSimulator::add_input_change(uint32_t levels, uint32_t mask, uint64_t latency)
{
  latency += input_latency;
  const uint32_t direct = mask & sync_bypass_;
  if (direct != 0)
  {
    bypassed_.push_back({shared_.cycle + latency - synchronizer_latency, levels, direct});
  }
  if ((mask & ~sync_bypass_) != 0)
  {
    synchronized_.push_back({shared_.cycle + latency, levels, mask & ~sync_bypass_});
  }
}

std::array<std::unique_ptr<PioSimulator>, PioSimulator::max_instances> PioSimulator::self_ = {};

} // namespace piosim
