// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Packets to and from the computer: COBS( header | payload | crc32 ) 0x00. LINK.md describes them.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "head/link_messages.hpp"

namespace head::link {

inline constexpr std::size_t kMaxPacket = kHeaderSize + kMaxPayload + kCrcSize;
// COBS adds one byte for every 254, and the zero at the end is one more.
inline constexpr std::size_t kMaxEncoded = kMaxPacket + kMaxPacket / 254 + 2;

uint32_t crc32(const uint8_t* data, std::size_t size);

// Writes one finished packet with its zero to `out`, which holds kMaxEncoded bytes. Returns its length.
std::size_t encode(Type type, uint16_t sequence, uint32_t time_us, const void* payload, std::size_t size, uint8_t* out);

// Collects bytes until a packet is whole. Anything broken is counted and skipped.
class Reader {
 public:
  bool feed(uint8_t byte);  // true: a good packet, valid until the next call
  Type type() const { return static_cast<Type>(packet_[0]); }
  uint32_t dropped() const { return dropped_; }

  // Copies the payload. False if the packet is of another type or length.
  template <typename T>
  bool read(T& message) const {
    if (type() != TypeOf<T>::value || size_ != sizeof(T)) return false;
    std::memcpy(&message, &packet_[kHeaderSize], sizeof(T));
    return true;
  }

 private:
  bool finish();

  std::array<uint8_t, kMaxEncoded> raw_{};
  std::array<uint8_t, kMaxEncoded> packet_{};
  std::size_t length_ = 0, size_ = 0;
  bool overflow_ = false;
  uint32_t dropped_ = 0;
};

}  // namespace head::link
