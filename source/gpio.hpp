/**
 * gpio.hpp
 *
 * Copyright (c) 2024 Mateusz Stadnik <matgla@live.com>
 *
 * Distributed under the terms of the MIT License.
 */

#pragma once

#include <cstdint>

// Output levels and output enables of all pins after a change made by PIO block id in the given cycle.
// rose and fell are the edges of unwatched pins since the previous call
void renode_drive_pins(uint32_t id, uint64_t cycle, uint32_t levels, uint32_t enables, uint32_t rose, uint32_t fell);
