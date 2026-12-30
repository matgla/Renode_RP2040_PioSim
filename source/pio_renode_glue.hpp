/**
 * pio.hpp
 *
 * Copyright (c) 2024 Mateusz Stadnik <matgla@live.com>
 *
 * Distributed under the terms of the MIT License.
 */

#pragma once

#include <cstdint>

extern "C"
{
  void pio_initialize_ex(int id);
  void pio_deinitialize_ex(int id);
  uint32_t pio_execute_ex(int id, uint32_t number_of_instructions);
  uint32_t pio_read_memory_ex(int id, uint32_t address);
  void pio_write_memory_ex(int id, uint32_t address, uint32_t value);
  void pio_reset_ex(int id);
  void pio_set_inputs_ex(int id, uint32_t levels, uint32_t mask);
  uint32_t pio_signals_ex(int id);
  uint64_t pio_cycle_ex(int id);
  uint64_t pio_next_event_ex(int id);
  void pio_stop_on_pins_ex(int id, uint32_t enable);
  void pio_report_all_writes_ex(int id, uint32_t enable);
  void pio_set_unwatched_pins_ex(int id, uint32_t unwatched, uint32_t unconnected);
  void pio_attach_streams_ex(int id, void *streams);

} // extern "C"
