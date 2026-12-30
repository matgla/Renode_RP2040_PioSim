/**
 * pio.cpp
 *
 * Copyright (c) 2024 Mateusz Stadnik <matgla@live.com>
 *
 * Distributed under the terms of the MIT License.
 */

#include "pio_renode_glue.hpp"

#include "gpio.hpp"
#include "renode_log.hpp"

#include "pio.hpp"

extern "C"
{
  void (*log_as_cpu)(int, const char *);
  // Renode loads one copy of the library for all PIO blocks, so the callback has to tell which block it is about
  void (*drive_pins)(uint32_t, uint64_t, uint32_t, uint32_t, uint32_t, uint32_t);

  void renode_external_attach__ActionInt32String__LogAsCpu(
    void (*callback)(int, const char *))
  {
    log_as_cpu = callback;
  }

  void renode_external_attach__ActionUInt32UInt64UInt32UInt32UInt32UInt32__DrivePins(
    void (*callback)(uint32_t, uint64_t, uint32_t, uint32_t, uint32_t, uint32_t))
  {
    drive_pins = callback;
  }

  void pio_initialize_ex(int id)
  {
    piosim::PioSimulator::init(id);
  }

  void pio_deinitialize_ex(int id)
  {
    piosim::PioSimulator::close(id);
  }

  void pio_reset_ex(int id)
  {
    piosim::PioSimulator::reset(id);
  }

  uint32_t pio_execute_ex(int id, uint32_t number_of_instructions)
  {
    return piosim::PioSimulator::get(id).execute(number_of_instructions);
  }

  uint32_t pio_read_memory_ex(int id, uint32_t address)
  {
    return piosim::PioSimulator::get(id).read_memory(address);
  }

  void pio_write_memory_ex(int id, uint32_t address, uint32_t value)
  {
    piosim::PioSimulator::get(id).write_memory(address, value);
  }

  void pio_set_inputs_ex(int id, uint32_t levels, uint32_t mask)
  {
    piosim::PioSimulator::get(id).set_inputs(levels, mask);
  }

  uint32_t pio_signals_ex(int id)
  {
    return piosim::PioSimulator::get(id).signals();
  }

  uint64_t pio_cycle_ex(int id)
  {
    return piosim::PioSimulator::get(id).cycle();
  }

  uint64_t pio_next_event_ex(int id)
  {
    return piosim::PioSimulator::get(id).next_event();
  }

  void pio_stop_on_pins_ex(int id, uint32_t enable)
  {
    piosim::PioSimulator::get(id).stop_on_pins(enable != 0);
  }

  void pio_report_all_writes_ex(int id, uint32_t enable)
  {
    piosim::PioSimulator::get(id).report_all_writes(enable != 0);
  }

  void pio_set_unwatched_pins_ex(int id, uint32_t unwatched, uint32_t unconnected)
  {
    piosim::PioSimulator::get(id).set_unwatched_pins(unwatched, unconnected);
  }

  void pio_attach_streams_ex(int id, void *streams)
  {
    piosim::PioSimulator::get(id).attach_streams(static_cast<piosim::PioSimulator::Stream *>(streams));
  }
}

void renode_log(LogLevel level, std::string_view message)
{
  if (log_as_cpu != nullptr)
  {
    log_as_cpu(static_cast<int>(level), message.data());
  }
}

// The callback is attached by Renode when the PIO CPU is created; until then pin changes go nowhere
void renode_drive_pins(uint32_t id, uint64_t cycle, uint32_t levels, uint32_t enables, uint32_t rose, uint32_t fell)
{
  if (drive_pins != nullptr)
  {
    drive_pins(id, cycle, levels, enables, rose, fell);
  }
}
