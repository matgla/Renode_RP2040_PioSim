/**
 * test.cpp
 *
 * Copyright (c) 2026 Mateusz Stadnik <matgla@live.com>
 *
 * Distributed under the terms of the MIT License.
 */

// Cycles without any activity are skipped. That must not be visible: a waiting state machine does not stop the others,
// and pin changes are reported with the cycle in which they happen, however many cycles are executed at once.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "source/pio_renode_glue.hpp"

extern "C" void renode_external_attach__ActionUInt32UInt64UInt32UInt32__DrivePins(
  void (*callback)(uint32_t, uint64_t, uint32_t, uint32_t));

namespace
{

int failures = 0;
std::vector<uint64_t> cycles;

void expect(bool condition, const char *what)
{
  if (!condition)
  {
    std::printf("FAILED: %s\n", what);
    ++failures;
  }
}

void on_drive(uint32_t, uint64_t cycle, uint32_t, uint32_t)
{
  cycles.push_back(cycle);
}

constexpr uint32_t ctrl = 0x000;
constexpr uint32_t txf1 = 0x014;
constexpr uint32_t instr_mem0 = 0x048;
constexpr uint32_t sm0_execctrl = 0x0cc;
constexpr uint32_t sm0_pinctrl = 0x0dc;
constexpr uint32_t sm0_instr = 0x0d8;
constexpr uint32_t sm1_instr = 0x0f0;
constexpr uint32_t irq = 0x030;
constexpr uint32_t flevel = 0x00c;

void execute(uint32_t count, uint32_t chunk)
{
  while (count > 0)
  {
    count -= pio_execute_ex(0, count < chunk ? count : chunk);
  }
}

// SM0 toggles pin 0 every 10 cycles, SM1 waits for a word all the time
void run_blink(uint32_t chunk)
{
  pio_reset_ex(0);
  cycles.clear();
  pio_write_memory_ex(0, instr_mem0 + 0, 0xe901); // set pins, 1 [9]
  pio_write_memory_ex(0, instr_mem0 + 4, 0xe900); // set pins, 0 [9]
  pio_write_memory_ex(0, instr_mem0 + 8, 0x80a0); // pull block
  pio_write_memory_ex(0, sm0_execctrl, 1u << 12);
  pio_write_memory_ex(0, sm0_pinctrl, 1u << 26);
  pio_write_memory_ex(0, sm1_instr, 2); // jmp 2
  pio_write_memory_ex(0, ctrl, 3);
  execute(1000, chunk);
}

} // namespace

int main()
{
  renode_external_attach__ActionUInt32UInt64UInt32UInt32__DrivePins(on_drive);
  pio_initialize_ex(0);

  for (const uint32_t chunk : {1u, 7u, 1000u})
  {
    const uint64_t start = pio_cycle_ex(0);
    run_blink(chunk);
    expect(cycles.size() == 100, "a waiting state machine does not stop the other one");
    for (std::size_t i = 0; i < cycles.size(); ++i)
    {
      expect(cycles[i] == start + 10 * i, "pin change is reported in its cycle");
    }
    expect(pio_cycle_ex(0) == start + 1000, "all cycles are counted");
  }

  // The word is taken when execution continues, and the caller is told about it at once
  pio_write_memory_ex(0, txf1, 0x1234);
  expect((pio_read_memory_ex(0, flevel) >> 8 & 0xf) == 1, "word is in the FIFO");
  expect(pio_execute_ex(0, 1000) < 1000, "execution stops when a FIFO level changes");
  expect((pio_read_memory_ex(0, flevel) >> 8 & 0xf) == 0, "word was taken");

  // Software recovers from IRQ WAIT with a jump written to SMx_INSTR and only then clears the flag (pico-examples pio/i2c).
  // The instruction at the target must not be lost
  pio_reset_ex(0);
  cycles.clear();
  pio_write_memory_ex(0, instr_mem0 + 0, 0xc020); // irq wait 0
  pio_write_memory_ex(0, instr_mem0 + 4, 0x0001); // jmp 1
  pio_write_memory_ex(0, instr_mem0 + 8, 0xe001); // set pins, 1
  pio_write_memory_ex(0, instr_mem0 + 12, 0x0003); // jmp 3
  pio_write_memory_ex(0, sm0_pinctrl, 1u << 26);
  pio_write_memory_ex(0, ctrl, 1);
  execute(10, 10);
  expect(pio_read_memory_ex(0, irq) == 1, "IRQ WAIT sets its flag");
  pio_write_memory_ex(0, sm0_instr, 2); // jmp 2
  execute(10, 10);
  expect(cycles.empty(), "the wait lasts until the flag is cleared");
  pio_write_memory_ex(0, irq, 1);
  execute(10, 10);
  expect(cycles.size() == 1, "the instruction after the jump is executed");

  pio_deinitialize_ex(0);
  if (failures == 0)
  {
    std::printf("events test passed\n");
  }
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
