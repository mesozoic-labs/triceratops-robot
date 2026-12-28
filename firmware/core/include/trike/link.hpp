// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Packets on the USB serial line: COBS( header | payload | crc32 ) 0x00. See firmware/LINK.md.
// Used by the firmware, the virtual board and the ROS 2 driver, so both ends run the same code.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "trike/link_messages.hpp"

namespace trike::link {

inline constexpr std::size_t kMaxPacket = kHeaderSize + kMaxPayload + kCrcSize;
// COBS adds one byte for every 254, and the zero at the end is one more.
inline constexpr std::size_t kMaxEncoded = kMaxPacket + kMaxPacket / 254 + 2;

uint32_t crc32(const uint8_t* data, std::size_t size);

// Writes one finished packet, ending in 0x00, to `out` (at least kMaxEncoded bytes). Returns its length, or 0 if the
// payload is too long.
std::size_t encode(Type type, uint16_t sequence, uint32_t time_us, const void* payload, std::size_t size, uint8_t* out);

template <typename T>
std::size_t encode(const T& message, uint16_t sequence, uint32_t time_us, uint8_t* out) {
  return encode(TypeOf<T>::value, sequence, time_us, &message, sizeof(T), out);
}

struct Packet {
  Header header{};
  const uint8_t* payload = nullptr;
  std::size_t size = 0;

  Type type() const { return static_cast<Type>(header.type); }

  // Copies the payload into `message`. False if this packet is of another type or length.
  template <typename T>
  bool read(T& message) const {
    if (type() != TypeOf<T>::value || size != sizeof(T)) return false;
    std::memcpy(&message, payload, sizeof(T));
    return true;
  }
};

// Collects bytes until a packet is complete. Anything broken is counted and skipped.
class Decoder {
 public:
  // Feeds one byte. True when it completed a good packet, which stays valid until the next call.
  bool feed(uint8_t byte);

  const Packet& packet() const { return packet_; }
  uint32_t dropped() const { return dropped_; }

 private:
  bool finish();

  std::array<uint8_t, kMaxEncoded> buffer_{};
  std::size_t length_ = 0;
  bool overflow_ = false;
  uint32_t dropped_ = 0;
  Packet packet_{};
};

}  // namespace trike::link
