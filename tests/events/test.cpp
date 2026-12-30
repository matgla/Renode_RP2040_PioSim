/**
 * test.cpp
 *
 * Copyright (c) 2026 Mateusz Stadnik <matgla@live.com>
 *
 * Distributed under the terms of the MIT License.
 */

// Cycles without any activity are skipped. That must not be visible: a waiting state machine does not stop the others,
// and pin changes are reported with the cycle in which they happen, however many cycles are executed at once.

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <limits>
#include <random>
#include <vector>

#include "source/pio.hpp"
#include "source/pio_renode_glue.hpp"

extern "C" void renode_external_attach__ActionUInt32UInt64UInt32UInt32UInt32UInt32__DrivePins(
  void (*callback)(uint32_t, uint64_t, uint32_t, uint32_t, uint32_t, uint32_t));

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

uint32_t pads = 0;
uint32_t rose_pins = 0;
uint32_t fell_pins = 0;

// Works like the pins in Renode: every driven level comes back to the inputs
void on_drive(uint32_t id, uint64_t cycle, uint32_t levels, uint32_t enables, uint32_t rose, uint32_t fell)
{
  cycles.push_back(cycle);
  const uint32_t next = (pads & ~enables) | (levels & enables);
  const uint32_t changed = next ^ pads;
  rose_pins |= rose | (changed & next);
  fell_pins |= fell | (changed & pads);
  pads = next;
  if (changed != 0)
  {
    pio_set_inputs_ex(static_cast<int>(id), next, changed);
  }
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

struct Result
{
  std::vector<uint32_t> received;
  uint32_t pads, rose, fell, cycle, address;
  std::size_t reports;
  bool operator==(const Result &o) const
  {
    return received == o.received && pads == o.pads && rose == o.rose && fell == o.fell && cycle == o.cycle && address == o.address;
  }
};

// Random programs that drive GPIO0-7 and read them back. Skipping reports of unwatched pins must not change anything
Result run_random(uint32_t seed, uint32_t unwatched, uint32_t chunk)
{
  std::mt19937 random{seed};
  const auto pick = [&random](std::initializer_list<uint32_t> values) {
    return values.begin()[random() % values.size()];
  };
  // Starts from cycle 0, the phase of the clock dividers depends on it
  pio_deinitialize_ex(0);
  pio_initialize_ex(0);
  pio_set_inputs_ex(0, 0, ~0u);
  pads = rose_pins = fell_pins = 0;
  cycles.clear();
  const uint64_t start = pio_cycle_ex(0);
  pio_set_unwatched_pins_ex(0, unwatched, 0);
  for (uint32_t i = 0; i < 16; ++i)
  {
    const uint32_t delay = random() % 4 == 0 ? (random() % 8) << 8 : 0;
    const uint32_t operand = random() % 32;
    pio_write_memory_ex(0, instr_mem0 + 4 * i, delay | pick({
      0xe000u | operand,               // set pins
      0xe000u | operand,
      0xe080u | operand,               // set pindirs
      0xa003u | (operand & 1) << 3,    // mov pins, null or ~null
      0xa020u,                         // mov x, pins
      0xa001u,                         // mov pins, x
      0x4000u | (1 + operand % 8),     // in pins
      0x8000u,                         // push noblock
      0x2020u | (operand % 8) | (operand >> 4) << 7, // wait pin
      0x00c0u | (operand % 16),        // jmp pin
      0x0040u | (operand % 16),        // jmp x--
    }));
  }
  if (random() % 2 == 0)
  {
    pio_write_memory_ex(0, 0x038, random() & 0xff); // INPUT_SYNC_BYPASS
  }
  for (uint32_t sm = 0; sm < 4; ++sm)
  {
    pio_write_memory_ex(0, 0x0c8 + sm * 0x18, (1 + random() % 3) << 16 | (random() % 2 * 0x80) << 8);
    pio_write_memory_ex(0, sm0_execctrl + sm * 0x18, 15u << 12 | (random() % 8) << 24);
    pio_write_memory_ex(0, sm0_pinctrl + sm * 0x18, 5u << 26 | (random() % 4) << 5 | 8u << 20);
    pio_write_memory_ex(0, sm0_instr + sm * 0x18, 0xe09f);
    pio_write_memory_ex(0, sm0_instr + sm * 0x18, random() % 16);
  }
  pio_write_memory_ex(0, ctrl, 0xf);

  Result result{};
  for (uint32_t left = 3000; left > 0;)
  {
    left -= pio_execute_ex(0, left < chunk ? left : chunk);
    for (uint32_t sm = 0; sm < 4; ++sm)
    {
      if ((pio_read_memory_ex(0, 0x004) >> (8 + sm) & 1) == 0)
      {
        result.received.push_back(sm);
        result.received.push_back(pio_read_memory_ex(0, 0x020 + 4 * sm));
      }
    }
  }
  result.pads = pads;
  result.rose = rose_pins;
  result.fell = fell_pins;
  result.cycle = static_cast<uint32_t>(pio_cycle_ex(0) - start);
  for (uint32_t sm = 0; sm < 4; ++sm)
  {
    result.address = result.address << 8 | pio_read_memory_ex(0, 0x0d4 + sm * 0x18);
  }
  result.reports = cycles.size();
  pio_set_unwatched_pins_ex(0, 0, 0);
  return result;
}

// All FIFOs of random programs are served by a "DMA": word by word whenever execute returns, or by streams
struct Transfers
{
  std::vector<std::array<uint64_t, 3>> pins;
  std::array<std::vector<uint32_t>, 4> received;
  std::array<uint32_t, 4> sent;
  uint32_t address;
  std::size_t returns;
  bool operator==(const Transfers &o) const
  {
    return pins == o.pins && received == o.received && sent == o.sent && address == o.address;
  }
};

std::vector<std::array<uint64_t, 3>> *trace = nullptr;
std::array<piosim::PioSimulator::Stream, piosim::PioSimulator::number_of_streams> streams;

void on_traced_drive(uint32_t, uint64_t cycle, uint32_t levels, uint32_t enables, uint32_t, uint32_t)
{
  trace->push_back({cycle, levels, enables});
}

uint32_t word(uint32_t sm, uint32_t index)
{
  return (index * 0x9e3779b9u) ^ (sm << 5);
}

Transfers run_transfers(uint32_t seed, uint32_t streamed, uint32_t capacity, uint32_t chunk)
{
  std::mt19937 random{seed};
  Transfers result{};
  trace = &result.pins;
  pio_deinitialize_ex(0);
  pio_initialize_ex(0);
  pio_attach_streams_ex(0, streams.data());
  const std::array<uint32_t, 14> instructions = {
    0x80a0, 0x80a0, 0x8080, 0x80e0,         // pull block, noblock, ifempty
    0x8020, 0x8020, 0x8000,                 // push block, noblock
    0x6008, 0x6000, 0x6048, 0x4028, 0x4060, // out pins, out y, in x, in y
    0xc001, 0x0040};                        // irq, jmp x--
  for (uint32_t i = 0; i < 16; ++i)
  {
    uint32_t instruction = instructions[random() % instructions.size()];
    instruction |= instruction == 0x0040 ? random() % 16 : 0;
    instruction |= random() % 3 == 0 ? (random() % 6) << 8 : 0;
    pio_write_memory_ex(0, instr_mem0 + 4 * i, instruction);
  }
  for (uint32_t sm = 0; sm < 4; ++sm)
  {
    const uint32_t join = random() % 4;
    pio_write_memory_ex(0, 0x0c8 + sm * 0x18, (1 + random() % 3) << 16 | (random() % 2 * 0x80) << 8);
    pio_write_memory_ex(0, sm0_execctrl + sm * 0x18, 15u << 12);
    pio_write_memory_ex(0, 0x0d0 + sm * 0x18, (random() % 4) << 16 | (random() % 32) << 20 | (random() % 32) << 25 | (join == 3 ? 0 : join) << 30);
    pio_write_memory_ex(0, sm0_pinctrl + sm * 0x18, 8u << 20 | (random() % 4));
    pio_write_memory_ex(0, sm0_instr + sm * 0x18, random() % 16);
  }
  if (random() % 4 == 0)
  {
    pio_write_memory_ex(0, 0x12c, random() & 0xfff); // IRQ0_INTE
  }
  pio_write_memory_ex(0, ctrl, 0xf);

  for (uint32_t left = 2000; left > 0;)
  {
    for (uint32_t sm = 0; sm < 4; ++sm)
    {
      auto &tx = streams[sm];
      auto &rx = streams[4 + sm];
      tx.count = (streamed >> sm & 1) != 0 ? capacity : 0;
      rx.count = (streamed >> (4 + sm) & 1) != 0 ? capacity : 0;
      tx.used = rx.used = 0;
      for (uint32_t i = 0; i < tx.count; ++i)
      {
        tx.words[i] = word(sm, result.sent[sm] + i);
      }
      while (tx.count == 0 && (pio_signals_ex(0) >> (8 + sm) & 1) != 0)
      {
        pio_write_memory_ex(0, 0x010 + 4 * sm, word(sm, result.sent[sm]++));
      }
      while (rx.count == 0 && (pio_signals_ex(0) >> (12 + sm) & 1) != 0)
      {
        result.received[sm].push_back(pio_read_memory_ex(0, 0x020 + 4 * sm));
      }
    }
    left -= pio_execute_ex(0, left < chunk ? left : chunk);
    ++result.returns;
    for (uint32_t sm = 0; sm < 4; ++sm)
    {
      auto &rx = streams[4 + sm];
      result.sent[sm] += streams[sm].used;
      result.received[sm].insert(result.received[sm].end(), rx.words.begin(), rx.words.begin() + rx.used);
    }
  }
  for (uint32_t sm = 0; sm < 4; ++sm)
  {
    result.address = result.address << 8 | pio_read_memory_ex(0, 0x0d4 + sm * 0x18);
    // Words that wait at the end are taken now by one of the ways and later by the other
    while ((pio_signals_ex(0) >> (12 + sm) & 1) != 0)
    {
      result.received[sm].push_back(pio_read_memory_ex(0, 0x020 + 4 * sm));
    }
    while ((pio_signals_ex(0) >> (8 + sm) & 1) != 0)
    {
      pio_write_memory_ex(0, 0x010 + 4 * sm, word(sm, result.sent[sm]++));
    }
  }
  pio_attach_streams_ex(0, nullptr);
  return result;
}

// Bit n is the level that the program reads n + 1 cycles after it has set the pin
uint32_t own_pin_levels(uint32_t level, uint32_t bypass, uint32_t unwatched)
{
  uint32_t result = 0;
  for (uint32_t distance = 1; distance <= 8; ++distance)
  {
    pio_reset_ex(0);
    pio_set_unwatched_pins_ex(0, unwatched, 0);
    uint32_t address = instr_mem0;
    const auto add = [&address](uint32_t instruction) {
      pio_write_memory_ex(0, address, instruction);
      address += 4;
    };
    add(0xff00 | (level ^ 1)); // set pins, !level [31]
    add(0xe000 | level);       // set pins, level
    for (uint32_t i = 1; i < distance; ++i)
    {
      add(0xa042); // nop
    }
    add(0x4001);                           // in pins, 1
    add(0x8020);                           // push block
    add((address - instr_mem0) / 4);       // jmp to itself
    pio_write_memory_ex(0, 0x0d0, 0);      // SHIFTCTRL, IN shifts left
    pio_write_memory_ex(0, 0x038, bypass); // INPUT_SYNC_BYPASS
    pio_write_memory_ex(0, sm0_pinctrl, 1u << 26);
    pio_write_memory_ex(0, sm0_instr, 0xe081); // set pindirs, 1
    pio_write_memory_ex(0, sm0_instr, 0);      // jmp 0
    pio_write_memory_ex(0, ctrl, 1);
    execute(100, 100);
    result |= (pio_read_memory_ex(0, 0x020) & 1) << (distance - 1);
  }
  pio_set_unwatched_pins_ex(0, 0, 0);
  return result;
}

} // namespace

int main()
{
  renode_external_attach__ActionUInt32UInt64UInt32UInt32UInt32UInt32__DrivePins(on_drive);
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

  // The values were measured on RP2350
  for (const uint32_t unwatched : {0u, 1u})
  {
    expect(own_pin_levels(1, 0, unwatched) == 0xf8,
           "a set pin is read after 4 cycles");
    expect(own_pin_levels(0, 0, unwatched) == 0x07,
           "a cleared pin is read after 4 cycles");
    expect(own_pin_levels(1, 1, unwatched) == 0xfe,
           "a set pin is read after 2 cycles without the synchronizer");
    expect(own_pin_levels(0, 1, unwatched) == 0x01,
           "a cleared pin is read after 2 cycles without the synchronizer");
  }

  std::size_t reports = 0;
  std::size_t skipped_reports = 0;
  std::size_t words = 0;
  for (uint32_t seed = 0; seed < 3000; ++seed)
  {
    const Result all = run_random(seed, 0, 1000);
    reports += all.reports;
    words += all.received.size() / 2;
    for (const uint32_t unwatched : {0xffu, 0x55u, seed & 0xff})
    {
      const Result some = run_random(seed, unwatched, 1000);
      expect(all == some, "skipped reports do not change the simulation");
      skipped_reports += unwatched == 0xff ? some.reports : 0;
    }
  }
  expect(words > 1000, "random programs read the pins");
  expect(skipped_reports < reports, "changes of unwatched pins are not reported one by one");
  std::printf("random programs: %zu words, %zu reports, %zu when unwatched\n", words, reports, skipped_reports);

  renode_external_attach__ActionUInt32UInt64UInt32UInt32UInt32UInt32__DrivePins(on_traced_drive);
  std::size_t returns = 0;
  std::size_t stream_returns = 0;
  words = 0;
  for (uint32_t seed = 0; seed < 3000; ++seed)
  {
    const Transfers one_by_one = run_transfers(seed, 0, 0, 1000);
    returns += one_by_one.returns;
    for (const auto sent : one_by_one.sent)
    {
      words += sent;
    }
    const Transfers streamed = run_transfers(seed, 0xff, 256, 1000);
    stream_returns += streamed.returns;
    expect(one_by_one == streamed, "streams do not change the simulation");
    expect(one_by_one == run_transfers(seed, seed & 0xff, 1 + seed % 7, 100), "short streams of some FIFOs do not change it either");
  }
  std::printf("transfers: %zu words, %zu returns, %zu with streams\n", words, returns, stream_returns);
  expect(words > 100000 && stream_returns < returns / 2, "streams save returns");
  renode_external_attach__ActionUInt32UInt64UInt32UInt32UInt32UInt32__DrivePins(on_drive);

  // An unwatched pin is reported once, with its last level and both edges
  run_blink(1000);
  pio_write_memory_ex(0, sm0_instr, 0xe081); // set pindirs, 1
  execute(1000, 1000);
  pio_set_unwatched_pins_ex(0, 1, 0);
  cycles.clear();
  rose_pins = fell_pins = 0;
  execute(1000, 1000);
  expect(cycles.size() == 1 && (pads & 1) == pio_read_memory_ex(0, 0x03c) && rose_pins == 1 && fell_pins == 1, "unwatched pin is reported at the end");

  // Blocks that read the pins of each other are executed in turns: one waits after a change, the other goes until the next event
  pio_set_unwatched_pins_ex(0, 0, 0);
  run_blink(1000);
  pio_stop_on_pins_ex(0, 1);
  pio_write_memory_ex(0, sm0_instr, 0xe081); // set pindirs, 1
  uint32_t skipped = 0;
  uint32_t stops = 0;
  const uint64_t end = pio_cycle_ex(0) + 1000;
  while (pio_cycle_ex(0) < end)
  {
    const uint64_t next = std::min(pio_next_event_ex(0), end);
    const uint32_t quiet = static_cast<uint32_t>(next - pio_cycle_ex(0));
    cycles.clear();
    if (quiet != 0)
    {
      expect(pio_execute_ex(0, quiet) == quiet && cycles.empty(), "nothing happens before the next event");
      skipped += quiet;
    }
    if (next < end)
    {
      cycles.clear();
      pio_execute_ex(0, 1);
      stops += static_cast<uint32_t>(cycles.size());
    }
  }
  std::printf("turns: %u stops, %u cycles skipped\n", stops, skipped);
  expect(stops >= 100 && stops <= 102 && skipped > 700, "only cycles with changes are executed");
  for (int i = 0; i < 10; ++i)
  {
    cycles.clear();
    pio_execute_ex(0, 1000);
    expect(cycles.size() == 1 && pio_cycle_ex(0) == cycles.back() + 1, "a change of pins stops the execution");
  }
  pio_stop_on_pins_ex(0, 0);
  pio_write_memory_ex(0, ctrl, 2);
  execute(100, 100);
  expect(pio_next_event_ex(0) == std::numeric_limits<uint64_t>::max(), "a waiting state machine has no event");
  pio_set_inputs_ex(0, 0x100, 0x100);
  expect(pio_next_event_ex(0) == pio_cycle_ex(0), "a change of the inputs is an event");

  pio_deinitialize_ex(0);
  if (failures == 0)
  {
    std::printf("events test passed\n");
  }
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
