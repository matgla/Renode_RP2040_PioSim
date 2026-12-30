/**
 * pio.hpp
 *
 * Copyright (c) 2024 Mateusz Stadnik <matgla@live.com>
 *
 * Distributed under the terms of the MIT License.
 */

#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <vector>

#include "pio_statemachine.hpp"

namespace piosim
{

// The block is simulated from event to event: cycles in which no state machine executes anything are skipped.
// Every pin change is reported with the number of the cycle in which it happens, except for pins that nobody watches:
// their last level is reported when execute returns or together with a change of another pin.
class PioSimulator
{
public:
  static PioSimulator &get(int id);
  static void init(int id);
  static void close(int id);
  static void reset(int id);
  static bool is_open(int id);

  // RP2040 has 2 PIO blocks, RP2350 has 3
  static constexpr std::size_t max_instances = 4;

  void write_memory(uint32_t address, uint32_t value);
  uint32_t read_memory(uint32_t address);

  // Returns the number of simulated cycles. It is lower than cycles when the FIFO levels or the interrupt lines changed,
  // so that the caller can serve DMA requests and interrupts in the right cycle and then continue. It may be 0 when a stream
  // is too short to fill its FIFO or when stop_on_pins is set
  uint32_t execute(uint32_t cycles);

  // Input pins after a change. May be called from any thread, also from the callback that reports a pin change
  void set_inputs(uint32_t levels, uint32_t mask);

  // Bits 0-1: interrupt lines, bits 8-11: TX requests, bits 12-15: RX requests
  uint32_t signals() const;

  // Words for TX FIFOs prepared before execute (lines 0-3) and room for words from RX FIFOs (lines 4-7). A FIFO with a stream
  // is served in the cycle in which it requests that, as by a DMA, and execute does not return for it.
  // The caller sets count and clears used
  struct Stream
  {
    static constexpr std::size_t capacity = 256;
    uint32_t count;
    uint32_t used;
    std::array<uint32_t, capacity> words;
  };
  static constexpr std::size_t number_of_streams = 8;

  // The memory belongs to the caller, nullptr detaches it
  void attach_streams(Stream *streams)
  {
    streams_ = streams;
  }

  uint64_t cycle() const
  {
    return shared_.cycle;
  }

  // First cycle in which this block may do anything, provided that nothing changes from the outside. Another block that
  // depends on its pins may be simulated up to this cycle without waiting for it. The maximum when all state machines wait
  uint64_t next_event() const;

  // Return from execute after the cycle in which pins were reported, for blocks connected with each other
  void stop_on_pins(bool enable)
  {
    stop_on_pins_ = enable;
  }

  // Report also writes that do not change any pin
  void report_all_writes(bool enable)
  {
    report_all_writes_ = enable;
  }

  // unwatched: pins driven by this block when enabled, nobody reacts to their edges
  // unconnected: pins that belong to another peripheral, this block does not drive them
  // All pins are watched by default
  void set_unwatched_pins(uint32_t unwatched, uint32_t unconnected)
  {
    unwatched_ = unwatched;
    unconnected_ = unconnected;
  }

private:
  struct InputChange
  {
    uint64_t cycle;
    uint32_t levels;
    uint32_t mask;
  };

  PioSimulator(uint32_t id, uint64_t cycle);

  void write_control(uint32_t value);
  void run_forced();
  uint32_t read_control() const;
  uint32_t read_fstat() const;
  uint32_t read_flevel() const;
  uint32_t raw_interrupts() const;

  void begin_cycle();
  uint8_t finish_cycle();
  bool serve_streams(uint8_t moved);
  void report_pins();
  void report_skipped_pins();
  void apply_inputs(uint64_t cycle);
  void take_input_changes(uint64_t latency);
  void add_input_change(uint32_t levels, uint32_t mask, uint64_t latency);
  void wake_all(Stall reason, uint64_t cycle);

  const uint32_t id_;
  PioShared shared_;
  std::array<PioStatemachine, 4> sm_;

  uint32_t pad_out_ = 0;
  uint32_t pad_enable_ = 0;
  uint32_t sync_bypass_ = 0;
  std::array<uint32_t, 2> irq_enable_{};
  std::array<uint32_t, 2> irq_force_{};
  std::array<int32_t, 4> forced_ = {-1, -1, -1, -1};
  bool any_forced_ = false;
  bool irq_changed_ = false; // by the last cycle
  bool report_all_writes_ = false;

  Stream *streams_ = nullptr;

  uint32_t unwatched_ = 0;
  uint32_t unconnected_ = 0;
  uint32_t rose_ = 0;
  uint32_t fell_ = 0;
  bool executing_ = false;    // changes are skipped only then, the end of execute reports them
  bool pins_skipped_ = false;
  bool stop_on_pins_ = false;
  bool pins_reported_ = false; // since the start of the cycle

  // Changes that already reached the synchronizers, ordered by the cycle in which they become visible.
  // Pins with a bypassed synchronizer do not wait for the others
  std::deque<InputChange> synchronized_;
  std::deque<InputChange> bypassed_;

  std::mutex new_inputs_mutex_;
  std::vector<InputChange> new_inputs_;
  std::atomic<bool> has_new_inputs_ = false;

  static std::unique_ptr<PioSimulator> &slot(int id);

  // Fixed slots instead of a map: PIO blocks run on different Renode threads, so looking up one id must never race with
  // creating another (a map insertion rebalances the tree under a concurrent lookup).
  static std::array<std::unique_ptr<PioSimulator>, max_instances> self_;
};

} // namespace piosim
