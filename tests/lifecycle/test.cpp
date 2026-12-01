/**
 * test.cpp
 *
 * Copyright (c) 2024 Mateusz Stadnik <matgla@live.com>
 *
 * Distributed under the terms of the MIT License.
 */

// Drives the C API the way Renode does across emulation lifetimes: a machine is started and disposed, then a new
// machine with the same PIO ids is created, reset and disposed without ever being started. Closing an already closed
// instance used to dereference a null pointer.

#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "source/pio.hpp"
#include "source/pio_renode_glue.hpp"

// Renode attaches its callbacks through these exports; they are not part of the glue header
extern "C" void renode_external_attach__ActionInt32String__LogAsCpu(void (*callback)(int, const char *));

namespace
{

int failures = 0;

void expect(bool condition, const char *what)
{
  if (!condition)
  {
    std::printf("FAILED: %s\n", what);
    ++failures;
  }
}

void log_stub(int, const char *)
{
}

constexpr uint32_t instr_mem0 = 0x048;

} // namespace

int main()
{
  renode_external_attach__ActionInt32String__LogAsCpu(log_stub);

  // machine A: started, used, disposed
  pio_initialize_ex(0);
  pio_initialize_ex(1);
  pio_write_memory_ex(0, instr_mem0, 0xa042);
  pio_execute_ex(0, 10);
  pio_deinitialize_ex(0);
  pio_deinitialize_ex(1);
  expect(!piosim::PioSimulator::is_open(0), "PIO0 closed after machine A dispose");

  // machine B: created and reset, never started, disposed
  pio_reset_ex(0);
  pio_reset_ex(1);
  pio_deinitialize_ex(0);
  pio_deinitialize_ex(1);
  expect(!piosim::PioSimulator::is_open(0), "closing a closed PIO0 keeps it closed");

  // machine C: register access and execution before start open the instance on demand with clean state
  pio_execute_ex(0, 10);
  expect(piosim::PioSimulator::is_open(0), "execute opens a closed PIO0");
  expect(pio_read_memory_ex(1, 0x000) == 0, "reading a closed PIO1 opens it with reset state");

  // reset recreates an open instance with clean state
  pio_write_memory_ex(0, 0x000, 0x1);
  pio_reset_ex(0);
  expect(pio_read_memory_ex(0, 0x000) == 0, "reset clears CTRL");

  pio_deinitialize_ex(0);
  pio_deinitialize_ex(1);

  if (failures == 0)
  {
    std::printf("lifecycle test passed\n");
  }
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
