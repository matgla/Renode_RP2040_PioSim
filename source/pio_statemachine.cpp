/**
 * pio_statemachine.cpp
 *
 * Copyright (c) 2024 Mateusz Stadnik <matgla@live.com>
 *
 * Distributed under the terms of the MIT License.
 */

#include "pio_statemachine.hpp"

#include <algorithm>
#include <bit>

#include "opcode.hpp"

namespace piosim
{

namespace
{

constexpr uint32_t bits(uint32_t value, uint32_t position, uint32_t count)
{
  return (value >> position) & ((1u << count) - 1);
}

constexpr uint32_t mask(uint32_t count)
{
  return count >= 32 ? ~0u : (1u << count) - 1;
}

constexpr uint32_t reverse(uint32_t v)
{
  v = ((v >> 1) & 0x55555555u) | ((v & 0x55555555u) << 1);
  v = ((v >> 2) & 0x33333333u) | ((v & 0x33333333u) << 2);
  v = ((v >> 4) & 0x0f0f0f0fu) | ((v & 0x0f0f0f0fu) << 4);
  v = ((v >> 8) & 0x00ff00ffu) | ((v & 0x00ff00ffu) << 8);
  return (v >> 16) | (v << 16);
}

} // namespace

PioStatemachine::PioStatemachine(uint32_t id, PioShared &shared)
  : id_{id}
  , shared_{shared}
{
  clock_divider_register(0x00010000);
  exec_control_register(0x0001f000);
  shift_control_register(0x000c0000);
  pin_control_register(0x14000000);
}

// ---- Time ----

// Clock divider ticks before the next execution. The divider runs freely, also when the state machine waits
uint64_t PioStatemachine::ticks_left(uint64_t cycle) const
{
  const uint64_t now = cycle << 8;
  return due_ <= now ? 0 : (due_ - now) / divider_;
}

// Moves the next execution to the first possible moment not before the cycle
void PioStatemachine::align(uint64_t cycle)
{
  const uint64_t now = cycle << 8;
  if (due_ < now)
  {
    due_ += (now - due_ + period_ - 1) / period_ * period_;
  }
}

void PioStatemachine::resume(uint64_t cycle)
{
  if (stall_ == Stall::None)
  {
    return;
  }
  align(cycle);
  stall_ = Stall::None;
  period_ = divider_;
  if (!enabled_ && pending_ >= 0)
  {
    stopped_step();
  }
}

void PioStatemachine::enable(bool enable)
{
  if (enable == enabled_)
  {
    return;
  }
  if (!enable)
  {
    // The rest of a delay is kept until the state machine is enabled again
    frozen_ticks_ = ticks_left(shared_.cycle);
    due_ -= frozen_ticks_ * divider_;
    enabled_ = false;
    return;
  }
  enabled_ = true;
  stall_ = Stall::None;
  period_ = divider_;
  align(shared_.cycle);
  due_ += frozen_ticks_ * divider_;
  frozen_ticks_ = 0;
}

void PioStatemachine::restart()
{
  isr_ = 0;
  isr_count_ = 0;
  osr_count_ = 32;
  pending_ = -1;
  irq_wait_ = -1;
  irq_wait_left_ = false;
  frozen_ticks_ = 0;
  due_ -= ticks_left(shared_.cycle) * divider_;
  resume(shared_.cycle);
}

void PioStatemachine::clock_divider_restart()
{
  due_ = (shared_.cycle << 8) + ticks_left(shared_.cycle) * divider_;
}

// ---- Registers ----

void PioStatemachine::clock_divider_register(uint32_t data)
{
  const uint64_t ticks = ticks_left(shared_.cycle);
  due_ -= ticks * divider_;
  clkdiv_ = data & 0xffffff00;
  const uint32_t integral = data >> 16;
  divider_ = (static_cast<uint64_t>(integral == 0 ? 65536 : integral) << 8) | bits(data, 8, 8);
  due_ += ticks * divider_;
  resume(shared_.cycle);
  period_ = divider_;
}

uint32_t PioStatemachine::exec_control_register() const
{
  return execctrl_ | (pending_ >= 0 ? 1u << 31 : 0);
}

void PioStatemachine::exec_control_register(uint32_t data)
{
  execctrl_ = data & 0x7fffffff;
  wrap_top_ = bits(data, 12, 5);
  wrap_bottom_ = bits(data, 7, 5);
  resume(shared_.cycle);
}

void PioStatemachine::shift_control_register(uint32_t data)
{
  // Changing FJOIN clears both FIFOs, software uses that on purpose
  if (((data ^ shiftctrl_) >> 30) != 0)
  {
    const bool join_rx = (data >> 31) != 0;
    const bool join_tx = bits(data, 30, 1) != 0;
    tx_.resize(join_tx ? 8 : join_rx ? 0 : 4);
    rx_.resize(join_rx ? 8 : join_tx ? 0 : 4);
  }
  shiftctrl_ = data;
  push_threshold_ = bits(data, 20, 5) == 0 ? 32 : bits(data, 20, 5);
  pull_threshold_ = bits(data, 25, 5) == 0 ? 32 : bits(data, 25, 5);
  autopush_ = bits(data, 16, 1) != 0;
  autopull_ = bits(data, 17, 1) != 0;
  in_right_ = bits(data, 18, 1) != 0;
  out_right_ = bits(data, 19, 1) != 0;
  resume(shared_.cycle);
}

void PioStatemachine::pin_control_register(uint32_t data)
{
  pinctrl_ = data;
  out_base_ = bits(data, 0, 5);
  set_base_ = bits(data, 5, 5);
  side_base_ = bits(data, 10, 5);
  in_base_ = bits(data, 15, 5);
  out_count_ = bits(data, 20, 6);
  set_count_ = bits(data, 26, 3);
  side_count_ = std::min(5u, bits(data, 29, 3));
  resume(shared_.cycle);
}

uint16_t PioStatemachine::current_instruction() const
{
  return pending_ >= 0 ? static_cast<uint16_t>(pending_) : shared_.program[pc_];
}

void PioStatemachine::push_tx(uint32_t data)
{
  if (tx_.full())
  {
    shared_.fdebug |= 1u << (16 + id_);
    return;
  }
  tx_.push(data);
  // Autopull takes the word at once, unless the next instruction is an OUT, which does it itself
  const bool out_is_next = static_cast<OpCode>(current_instruction() >> 13) == OpCode::Out &&
                           (stall_ != Stall::None || due_ < (shared_.cycle << 8) + divider_);
  if (enabled_ && !out_is_next)
  {
    refill_osr();
  }
  wake(Stall::Tx, shared_.cycle);
}

uint32_t PioStatemachine::pop_rx()
{
  if (rx_.empty())
  {
    shared_.fdebug |= 1u << (8 + id_);
    return 0;
  }
  const uint32_t r = rx_.pop();
  wake(Stall::Rx, shared_.cycle);
  return r;
}

uint32_t PioStatemachine::stall_flags() const
{
  if (!enabled_)
  {
    return 0;
  }
  return stall_ == Stall::Tx ? 1u << (24 + id_) : stall_ == Stall::Rx ? 1u << id_ : 0;
}

void PioStatemachine::execute_immediately(uint16_t instruction)
{
  pending_ = instruction;
  irq_wait_pending_ = false;
  stall_ = Stall::None;
  stopped_step();
}

// Executes the pending instruction outside of the normal flow, it does not wait for the clock divider
void PioStatemachine::stopped_step()
{
  const uint64_t due = due_;
  // In a stopped state machine autopull still runs before every instruction. OUT pulls itself and then completes
  if (!enabled_ && static_cast<OpCode>(pending_ >> 13) != OpCode::Out)
  {
    refill_osr();
  }
  const bool was_empty = autopull_ && osr_count_ >= pull_threshold_;
  step(0);
  if (!enabled_ && pending_ >= 0 && stall_ == Stall::None && was_empty)
  {
    step(0);
  }
  due_ = due;
  if (enabled_)
  {
    align(shared_.cycle);
  }
}

// ---- Execution ----

void PioStatemachine::step(uint64_t limit)
{
  const bool from_pending = pending_ >= 0;
  const uint16_t instruction = current_instruction();
  const uint32_t field = bits(instruction, 8, 5);
  const uint32_t pc = pc_;
  const OpCode opcode = static_cast<OpCode>(instruction >> 13);

  jumped_ = false;
  next_pending_ = -1;

  Stall stall = Stall::None;
  if (irq_wait_ >= 0 && irq_wait_pending_ == from_pending)
  {
    if ((shared_.irq >> irq_wait_ & 1) != 0)
    {
      stall = Stall::Irq;
    }
    else
    {
      irq_wait_ = -1;
      if (irq_wait_left_)
      {
        // The wait held back an instruction that was not executed yet
        irq_wait_left_ = false;
        irq_wait_passes_ = true;
        stall = execute(instruction);
        irq_wait_passes_ = false;
      }
    }
  }
  else
  {
    stall = execute(instruction);
  }

  // Side-set wins over OUT and SET of the same instruction and also happens when the instruction stalls
  if (side_count_ != 0)
  {
    side_set(field);
  }

  if (opcode != OpCode::Out && enabled_)
  {
    refill_osr();
  }

  if (stall != Stall::None)
  {
    due_ += divider_;
    stall_ = stall == Stall::Refill ? Stall::None : stall;
    return;
  }

  pending_ = next_pending_;
  if (from_pending && irq_wait_ >= 0 && !irq_wait_pending_)
  {
    // An instruction written during IRQ WAIT moves the program on, but the wait lasts until the flag is cleared
    irq_wait_left_ = true;
    if (!jumped_)
    {
      advance();
    }
  }
  else if (!jumped_ && !from_pending)
  {
    advance();
  }

  // The delay of OUT EXEC and MOV EXEC is ignored
  const uint32_t delay = next_pending_ >= 0 ? 0 : field & mask(5 - side_count_);
  const uint64_t duration = divider_ * (1 + delay);
  due_ += duration;

  // An instruction that only jumps to itself does not have to be executed again and again
  if (opcode == OpCode::Jmp && jumped_ && !from_pending && pc_ == pc)
  {
    const uint32_t condition = bits(instruction, 5, 3);
    if (condition == 2 || condition == 4)
    {
      uint32_t &counter = condition == 2 ? x_ : y_;
      if (limit > due_)
      {
        const uint64_t n = std::min<uint64_t>((limit - due_) / duration, counter);
        counter -= static_cast<uint32_t>(n);
        due_ += n * duration;
      }
    }
    else if (condition != 7) // OSRE can change with a background autopull
    {
      period_ = duration;
      stall_ = condition == 6 ? Stall::Pin : Stall::Forever;
    }
  }
}

Stall PioStatemachine::execute(uint16_t instruction)
{
  const uint32_t a = bits(instruction, 5, 3);
  const uint32_t n = bits(instruction, 0, 5);
  switch (static_cast<OpCode>(instruction >> 13))
  {
  case OpCode::Jmp: {
    bool take = true;
    switch (a)
    {
    case 1:
      take = x_ == 0;
      break;
    case 2:
      take = x_-- != 0;
      break;
    case 3:
      take = y_ == 0;
      break;
    case 4:
      take = y_-- != 0;
      break;
    case 5:
      take = x_ != y_;
      break;
    case 6:
      take = (shared_.inputs >> bits(execctrl_, 24, 5) & 1) != 0;
      break;
    case 7:
      take = osr_count_ < pull_threshold_;
      break;
    }
    if (take)
    {
      jump(n);
    }
    return Stall::None;
  }
  case OpCode::Wait: {
    const uint32_t polarity = a >> 2;
    switch (a & 3)
    {
    case 0:
      return (shared_.inputs >> n & 1) == polarity ? Stall::None : Stall::Pin;
    case 1:
      return (shared_.inputs >> ((n + in_base_) & 31) & 1) == polarity ? Stall::None : Stall::Pin;
    case 2: {
      const uint32_t flag = irq_index(n);
      if ((shared_.irq >> flag & 1u) != polarity)
      {
        return Stall::Irq;
      }
      if (polarity != 0)
      {
        shared_.outputs.irq_clear |= static_cast<uint8_t>(1u << flag);
      }
      return Stall::None;
    }
    }
    return Stall::None;
  }
  case OpCode::In:
    return execute_in(a, n == 0 ? 32 : n);
  case OpCode::Out:
    return execute_out(a, n == 0 ? 32 : n);
  case OpCode::PushPull: {
    const bool conditional = (a & 2) != 0;
    const bool block = (a & 1) != 0;
    return (a & 4) == 0 ? execute_push(conditional, block) : execute_pull(conditional, block);
  }
  case OpCode::Mov:
    return execute_mov(a, n >> 3, n & 7);
  case OpCode::Irq:
    return execute_irq(a, n);
  case OpCode::Set:
    switch (a)
    {
    case 0:
      write_levels(n, set_base_, set_count_);
      break;
    case 1:
      x_ = n;
      break;
    case 2:
      y_ = n;
      break;
    case 4:
      write_enables(n, set_base_, set_count_);
      break;
    }
    return Stall::None;
  }
  return Stall::None;
}

Stall PioStatemachine::execute_in(uint32_t source, uint32_t count)
{
  const uint32_t total = std::min(32u, isr_count_ + count);
  const bool push = autopush_ && total >= push_threshold_;
  if (push && rx_.full())
  {
    shared_.fdebug |= 1u << id_;
    return Stall::Rx;
  }

  uint32_t data = 0;
  switch (source)
  {
  case 0:
    data = read_pins();
    break;
  case 1:
    data = x_;
    break;
  case 2:
    data = y_;
    break;
  case 6:
    data = isr_;
    break;
  case 7:
    data = osr_;
    break;
  }

  if (count == 32)
  {
    isr_ = data;
  }
  else if (in_right_)
  {
    isr_ = (isr_ >> count) | (data << (32 - count));
  }
  else
  {
    isr_ = (isr_ << count) | (data & mask(count));
  }
  isr_count_ = total;
  if (push)
  {
    push_isr();
  }
  return Stall::None;
}

Stall PioStatemachine::execute_out(uint32_t destination, uint32_t count)
{
  if (autopull_ && osr_count_ >= pull_threshold_)
  {
    if (tx_.empty())
    {
      shared_.fdebug |= 1u << (24 + id_);
      return Stall::Tx;
    }
    refill_osr();
    return Stall::Refill;
  }

  uint32_t data = osr_;
  if (count == 32)
  {
    osr_ = 0;
  }
  else if (out_right_)
  {
    data &= mask(count);
    osr_ >>= count;
  }
  else
  {
    data >>= 32 - count;
    osr_ <<= count;
  }
  osr_count_ = std::min(32u, osr_count_ + count);
  if (enabled_)
  {
    refill_osr();
  }

  switch (destination)
  {
  case 0:
    out_pins(data);
    break;
  case 1:
    x_ = data;
    break;
  case 2:
    y_ = data;
    break;
  case 4:
    write_enables(data, out_base_, out_count_);
    break;
  case 5:
    jump(data);
    break;
  case 6:
    isr_ = data;
    isr_count_ = count;
    break;
  case 7:
    next_pending_ = static_cast<uint16_t>(data);
    break;
  }
  return Stall::None;
}

Stall PioStatemachine::execute_push(bool if_full, bool block)
{
  if (if_full && isr_count_ < push_threshold_)
  {
    return Stall::None;
  }
  if (rx_.full())
  {
    shared_.fdebug |= 1u << id_;
    if (block)
    {
      return Stall::Rx;
    }
    isr_ = 0;
    isr_count_ = 0;
    return Stall::None;
  }
  push_isr();
  return Stall::None;
}

Stall PioStatemachine::execute_pull(bool if_empty, bool block)
{
  // With autopull a PULL is a no-op when the OSR is already full
  if ((if_empty && osr_count_ < pull_threshold_) || (autopull_ && osr_count_ == 0))
  {
    return Stall::None;
  }
  if (!tx_.empty())
  {
    osr_ = tx_.pop();
    shared_.outputs.fifo_moved |= static_cast<uint8_t>(1u << id_);
  }
  else if (block)
  {
    shared_.fdebug |= 1u << (24 + id_);
    return Stall::Tx;
  }
  else
  {
    osr_ = x_;
  }
  osr_count_ = 0;
  return Stall::None;
}

Stall PioStatemachine::execute_mov(uint32_t destination, uint32_t operation, uint32_t source)
{
  uint32_t data = 0;
  switch (source)
  {
  case 0:
    data = read_pins();
    break;
  case 1:
    data = x_;
    break;
  case 2:
    data = y_;
    break;
  case 5: {
    const std::size_t level = bits(execctrl_, 4, 1) != 0 ? rx_.size() : tx_.size();
    data = level < bits(execctrl_, 0, 4) ? ~0u : 0;
    break;
  }
  case 6:
    data = isr_;
    break;
  case 7:
    data = osr_;
    break;
  }

  if (operation == 1)
  {
    data = ~data;
  }
  else if (operation == 2)
  {
    data = reverse(data);
  }

  switch (destination)
  {
  case 0:
    out_pins(data);
    break;
  case 1:
    x_ = data;
    break;
  case 2:
    y_ = data;
    break;
  case 4:
    next_pending_ = static_cast<uint16_t>(data);
    break;
  case 5:
    jump(data);
    break;
  case 6:
    isr_ = data;
    isr_count_ = 0;
    break;
  case 7:
    osr_ = data;
    osr_count_ = 0;
    break;
  }
  return Stall::None;
}

Stall PioStatemachine::execute_irq(uint32_t operation, uint32_t index)
{
  const uint32_t flag = irq_index(index);
  if ((operation & 2) != 0)
  {
    shared_.outputs.irq_clear |= static_cast<uint8_t>(1u << flag);
    return Stall::None;
  }
  shared_.outputs.irq_set |= static_cast<uint8_t>(1u << flag);
  // An IRQ WAIT that was itself held back by an earlier one only sets its flag
  if ((operation & 1) != 0 && !irq_wait_passes_)
  {
    irq_wait_left_ = false;
    irq_wait_ = static_cast<int8_t>(flag);
    irq_wait_pending_ = pending_ >= 0;
    return Stall::Irq;
  }
  return Stall::None;
}

void PioStatemachine::side_set(uint32_t field)
{
  uint32_t value = field >> (5 - side_count_);
  uint32_t count = side_count_;
  if (bits(execctrl_, 30, 1) != 0)
  {
    --count;
    if ((value >> count & 1) == 0)
    {
      return;
    }
  }
  if (bits(execctrl_, 29, 1) != 0)
  {
    write_enables(value, side_base_, count);
  }
  else
  {
    write_levels(value, side_base_, count);
  }
}

// ---- Helpers ----

void PioStatemachine::jump(uint32_t address)
{
  pc_ = address & 31;
  jumped_ = true;
}

void PioStatemachine::advance()
{
  pc_ = static_cast<uint8_t>(pc_ == wrap_top_ ? wrap_bottom_ : (pc_ + 1) & 31);
}

void PioStatemachine::out_pins(uint32_t value)
{
  // INLINE_OUT_EN: one bit of the data decides if the pins are written
  if (bits(execctrl_, 18, 1) != 0 && (value >> bits(execctrl_, 19, 5) & 1) == 0)
  {
    return;
  }
  write_levels(value, out_base_, out_count_);
}

void PioStatemachine::write_levels(uint32_t value, uint32_t base, uint32_t count)
{
  const uint32_t m = std::rotl(mask(count), static_cast<int>(base));
  auto &o = shared_.outputs;
  o.level = (o.level & ~m) | (std::rotl(value, static_cast<int>(base)) & m);
  o.level_mask |= m;
}

void PioStatemachine::write_enables(uint32_t value, uint32_t base, uint32_t count)
{
  const uint32_t m = std::rotl(mask(count), static_cast<int>(base));
  auto &o = shared_.outputs;
  o.enable = (o.enable & ~m) | (std::rotl(value, static_cast<int>(base)) & m);
  o.enable_mask |= m;
}

void PioStatemachine::push_isr()
{
  rx_.push(isr_);
  isr_ = 0;
  isr_count_ = 0;
  shared_.outputs.fifo_moved |= static_cast<uint8_t>(16u << id_);
}

void PioStatemachine::refill_osr()
{
  if (autopull_ && osr_count_ >= pull_threshold_ && !tx_.empty())
  {
    osr_ = tx_.pop();
    osr_count_ = 0;
    shared_.outputs.fifo_moved |= static_cast<uint8_t>(1u << id_);
  }
}

uint32_t PioStatemachine::read_pins() const
{
  return std::rotr(shared_.inputs, static_cast<int>(in_base_));
}

// Bit 4 makes the two lowest bits relative to the state machine
uint32_t PioStatemachine::irq_index(uint32_t index) const
{
  return (index & 16) == 0 ? index & 7 : (index & 4) | ((index + id_) & 3);
}

} // namespace piosim
