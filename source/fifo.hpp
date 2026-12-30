/**
 * fifo.hpp
 *
 * Copyright (c) 2024 Mateusz Stadnik <matgla@live.com>
 *
 * Distributed under the terms of the MIT License.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace piosim
{

// Ring buffer, 4 entries deep or 8 when joined with the other direction (0 for the direction that gave its entries away)
class Fifo
{
public:
  std::size_t max_size() const
  {
    return max_size_;
  }

  std::size_t size() const
  {
    return size_;
  }

  bool empty() const
  {
    return size_ == 0;
  }

  bool full() const
  {
    return size_ >= max_size_;
  }

  void push(uint32_t data)
  {
    if (!full())
    {
      data_[(head_ + size_++) % data_.size()] = data;
    }
  }

  uint32_t pop()
  {
    if (empty())
    {
      return 0;
    }
    const uint32_t r = data_[head_];
    head_ = (head_ + 1) % data_.size();
    --size_;
    return r;
  }

  void resize(std::size_t size)
  {
    max_size_ = size;
    clear();
  }

  void clear()
  {
    size_ = 0;
  }

private:
  std::array<uint32_t, 8> data_{};
  std::size_t max_size_ = 4;
  std::size_t head_ = 0;
  std::size_t size_ = 0;
};

} // namespace piosim
