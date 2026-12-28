// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "can_bus.hpp"

#include <algorithm>

namespace sim {

unsigned frame_bits(uint32_t id, const Bytes& data) {
  // Start, 11 bits of ID, three flags, the length and the data, then a checksum over all of it.
  std::array<bool, 98> bits{};
  std::size_t size = 0;
  const auto put = [&](uint32_t value, unsigned count) {
    while (count-- > 0) bits[size++] = (value >> count & 1U) != 0;
  };
  put(0, 1);
  put(id, 11);
  put(0, 3);
  put(8, 4);
  for (const uint8_t byte : data) put(byte, 8);
  uint32_t crc = 0;
  for (std::size_t i = 0; i < size; ++i) {
    const bool flip = bits[i] != ((crc >> 14 & 1U) != 0);
    crc = crc << 1 & 0x7FFFU;
    if (flip) crc ^= 0x4599U;
  }
  put(crc, 15);

  // After five equal bits the sender inserts one of the other kind, which counts for the next five as well.
  unsigned stuffed = 0;
  unsigned run = 0;
  bool last = true;
  for (const bool bit : bits) {
    run = bit == last ? run + 1 : 1;
    last = bit;
    if (run == 5) {
      ++stuffed;
      last = !bit;
      run = 1;
    }
  }
  // Checksum end, acknowledgement and its end, seven bits of frame end, three of silence.
  return static_cast<unsigned>(size) + stuffed + 13;
}

void CanBus::run(double until, const std::function<void(const Frame&, double)>& arrived) {
  while (!waiting_.empty()) {
    double start = waiting_.front().ready;
    for (const Frame& f : waiting_) start = std::min(start, f.ready);
    start = std::max(start, free_at_);
    // Of all that are ready by then, the lowest ID wins. Of two equal ones the older.
    auto next = waiting_.end();
    for (auto f = waiting_.begin(); f != waiting_.end(); ++f) {
      if (f->ready <= start && (next == waiting_.end() || f->id < next->id)) next = f;
    }
    const double end = start + next->length;
    if (end > until) return;
    const Frame frame = *next;
    waiting_.erase(next);
    free_at_ = end;
    busy += frame.length;
    arrived(frame, end);
  }
}

void CanBus::drop_from_board() {
  waiting_.erase(std::remove_if(waiting_.begin(), waiting_.end(), [](const Frame& f) { return f.from == kBoard; }),
                 waiting_.end());
}

std::size_t CanBus::waiting_from_board() const {
  return static_cast<std::size_t>(
      std::count_if(waiting_.begin(), waiting_.end(), [](const Frame& f) { return f.from == kBoard; }));
}

}  // namespace sim
