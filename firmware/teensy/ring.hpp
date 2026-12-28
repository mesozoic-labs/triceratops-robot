// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// A queue between an interrupt, which fills it, and the main loop, which empties it. One writer and one reader.
#pragma once

#include <array>
#include <atomic>
#include <cstddef>

namespace trike::teensy {

template <typename T, std::size_t kSize>
class Ring {
  static_assert(kSize != 0 && (kSize & (kSize - 1)) == 0, "a power of two, so that the counters may wrap");

 public:
  // False if it is full. The new item is lost then.
  bool push(const T& item) {
    const std::size_t at = written_.load(std::memory_order_relaxed);
    if (at - read_.load(std::memory_order_acquire) == kSize) return false;
    items_[at % kSize] = item;
    written_.store(at + 1, std::memory_order_release);
    return true;
  }

  bool pop(T& item) {
    const std::size_t at = read_.load(std::memory_order_relaxed);
    if (at == written_.load(std::memory_order_acquire)) return false;
    item = items_[at % kSize];
    read_.store(at + 1, std::memory_order_release);
    return true;
  }

 private:
  std::array<T, kSize> items_{};
  std::atomic<std::size_t> written_{0};
  std::atomic<std::size_t> read_{0};
};

}  // namespace trike::teensy
