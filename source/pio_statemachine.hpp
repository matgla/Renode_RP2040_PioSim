/**
 * pio_statemachine.hpp
 *
 * Copyright (c) 2024 Mateusz Stadnik <matgla@live.com>
 *
 * Distributed under the terms of the MIT License.
 */

#pragma once

#include <array>
#include <cstdint>

#include "fifo.hpp"

namespace piosim
{

// What a state machine waits for. A waiting state machine is not executed until that changes.
enum class Stall : uint8_t
{
  None,
  Refill, // OUT with an empty OSR: the word was pulled, OUT itself runs in the next cycle
  Tx,
  Rx,
  Pin,
  Irq,
  Forever, // a jump to itself that nothing inside the PIO can end
};

// State shared by the four state machines of a block
struct PioShared
{
  // What the state machines did in the current cycle, applied after all of them were executed
  struct Outputs
  {
    uint32_t level_mask, level;
    uint32_t enable_mask, enable;
    uint8_t irq_set, irq_clear;
    uint8_t fifo_moved; // bits 0-3: a word left TX FIFO, bits 4-7: a word came to RX FIFO
  };

  std::array<uint16_t, 32> program{};
  uint32_t inputs = 0; // after the input synchronizers
  uint8_t irq = 0;
  uint32_t fdebug = 0;
  uint64_t cycle = 0;
  Outputs outputs{};
};

class PioStatemachine
{
public:
  PioStatemachine(uint32_t id, PioShared &shared);

  void enable(bool enable);
  void restart();
  void clock_divider_restart();

  bool enabled() const
  {
    return enabled_;
  }

  bool active() const
  {
    return enabled_ && stall_ == Stall::None;
  }

  bool waits_for(Stall reason) const
  {
    return stall_ == reason;
  }

  // Cycle of the next execution. Valid when active
  uint64_t due_cycle() const
  {
    return due_ >> 8;
  }

  // Executes one instruction. Loops that only count down are advanced at once, but not past limit
  void step(uint64_t limit);

  // Something the state machine waits for has changed, it sees that in the given cycle
  void wake(Stall reason, uint64_t cycle)
  {
    if (stall_ == reason)
    {
      resume(cycle);
    }
  }
  void resume(uint64_t cycle);

  const Fifo &tx_fifo() const
  {
    return tx_;
  }
  const Fifo &rx_fifo() const
  {
    return rx_;
  }
  void push_tx(uint32_t data);
  uint32_t pop_rx();

  // FDEBUG stall flags are set again as long as the stall lasts
  uint32_t stall_flags() const;

  uint32_t clock_divider_register() const
  {
    return clkdiv_;
  }
  void clock_divider_register(uint32_t data);
  uint32_t exec_control_register() const;
  void exec_control_register(uint32_t data);
  uint32_t shift_control_register() const
  {
    return shiftctrl_;
  }
  void shift_control_register(uint32_t data);
  uint32_t pin_control_register() const
  {
    return pinctrl_;
  }
  void pin_control_register(uint32_t data);

  uint8_t program_counter() const
  {
    return pc_;
  }
  uint16_t current_instruction() const;

  // Executes an instruction written to SMx_INSTR, also when the state machine is stopped
  void execute_immediately(uint16_t instruction);

private:
  Stall execute(uint16_t instruction);
  Stall execute_in(uint32_t source, uint32_t bits);
  Stall execute_out(uint32_t destination, uint32_t bits);
  Stall execute_push(bool if_full, bool block);
  Stall execute_pull(bool if_empty, bool block);
  Stall execute_mov(uint32_t destination, uint32_t operation, uint32_t source);
  Stall execute_irq(uint32_t operation, uint32_t index);
  void side_set(uint32_t field);

  void jump(uint32_t address);
  void advance();
  void out_pins(uint32_t value);
  void write_levels(uint32_t value, uint32_t base, uint32_t count);
  void write_enables(uint32_t value, uint32_t base, uint32_t count);
  void push_isr();
  void refill_osr();
  uint32_t read_pins() const;
  uint32_t irq_index(uint32_t index) const;
  uint64_t ticks_left(uint64_t cycle) const;
  void align(uint64_t cycle);
  void stopped_step();

  const uint32_t id_;
  PioShared &shared_;

  // Time in 1/256 of a cycle, like the clock divider
  uint64_t due_ = 0;
  uint64_t divider_ = 256;
  uint64_t period_ = 256; // distance between the moments at which a waiting state machine looks again
  uint64_t frozen_ticks_ = 0;

  bool enabled_ = false;
  Stall stall_ = Stall::None;
  bool jumped_ = false;

  uint8_t pc_ = 0;
  int32_t pending_ = -1;      // instruction from SMx_INSTR, OUT EXEC or MOV EXEC, runs before the program
  int32_t next_pending_ = -1;
  int8_t irq_wait_ = -1;      // flag set by IRQ WAIT that has to be cleared
  bool irq_wait_left_ = false;    // SMx_INSTR moved the program away from that IRQ WAIT
  bool irq_wait_passes_ = false;  // see execute_irq
  bool irq_wait_pending_ = false; // that IRQ WAIT is the pending instruction, not one of the program

  uint32_t x_ = 0;
  uint32_t y_ = 0;
  uint32_t osr_ = 0;
  uint32_t isr_ = 0;
  uint32_t osr_count_ = 32;
  uint32_t isr_count_ = 0;

  Fifo tx_;
  Fifo rx_;

  uint32_t clkdiv_ = 0;
  uint32_t execctrl_ = 0;
  uint32_t shiftctrl_ = 0;
  uint32_t pinctrl_ = 0;

  // Decoded registers
  uint32_t wrap_top_ = 0;
  uint32_t wrap_bottom_ = 0;
  uint32_t push_threshold_ = 32;
  uint32_t pull_threshold_ = 32;
  bool autopush_ = false;
  bool autopull_ = false;
  bool in_right_ = true;
  bool out_right_ = true;
  uint32_t in_base_ = 0;
  uint32_t out_base_ = 0;
  uint32_t out_count_ = 0;
  uint32_t set_base_ = 0;
  uint32_t set_count_ = 0;
  uint32_t side_base_ = 0;
  uint32_t side_count_ = 0; // with the enable bit
};

} // namespace piosim
