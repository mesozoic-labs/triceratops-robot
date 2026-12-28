// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "head/packets.hpp"

namespace head::link {
namespace {

constexpr std::array<uint32_t, 16> make_table() {
  std::array<uint32_t, 16> table{};
  for (uint32_t i = 0; i < 16; ++i) {
    uint32_t value = i;
    for (int bit = 0; bit < 4; ++bit) value = (value & 1U) ? (value >> 1) ^ 0xEDB88320U : value >> 1;
    table[i] = value;
  }
  return table;
}
constexpr auto kTable = make_table();

}  // namespace

uint32_t crc32(const uint8_t* data, std::size_t size) {
  uint32_t crc = 0xFFFFFFFFU;
  for (std::size_t i = 0; i < size; ++i) {
    crc = kTable[(crc ^ data[i]) & 15U] ^ (crc >> 4);
    crc = kTable[(crc ^ (data[i] >> 4)) & 15U] ^ (crc >> 4);
  }
  return ~crc;
}

std::size_t encode(Type type, uint16_t sequence, uint32_t time_us, const void* payload, std::size_t size,
                   uint8_t* out) {
  std::array<uint8_t, kMaxPacket> body{};
  if (size > kMaxPayload) return 0;
  const Header header{static_cast<uint8_t>(type), kVersion, sequence, time_us};
  std::memcpy(body.data(), &header, kHeaderSize);
  std::memcpy(&body[kHeaderSize], payload, size);
  std::size_t length = kHeaderSize + size;
  const uint32_t crc = crc32(body.data(), length);
  for (int i = 0; i < 4; ++i) body[length++] = static_cast<uint8_t>(crc >> (8 * i));

  std::size_t code = 0, to = 1;  // out[code] tells how far it is to the next zero
  for (std::size_t i = 0; i < length; ++i) {
    if (body[i] != 0) out[to++] = body[i];
    if (body[i] == 0 || to - code == 255) {
      out[code] = static_cast<uint8_t>(to - code);
      code = to++;
    }
  }
  out[code] = static_cast<uint8_t>(to - code);
  out[to++] = 0;
  return to;
}

bool Reader::feed(uint8_t byte) {
  if (byte != 0) {
    if (length_ < raw_.size()) raw_[length_++] = byte;
    else overflow_ = true;
    return false;
  }
  const bool good = !overflow_ && length_ > 0 && finish();
  if (!good && (overflow_ || length_ > 0)) ++dropped_;
  length_ = 0;
  overflow_ = false;
  return good;
}

bool Reader::finish() {
  std::size_t to = 0;
  for (std::size_t at = 0; at < length_;) {
    const std::size_t code = raw_[at], end = at + code;
    if (end > length_) return false;
    for (++at; at < end; ++at) packet_[to++] = raw_[at];
    if (code != 255 && at < length_) packet_[to++] = 0;
  }
  if (to < kHeaderSize + kCrcSize || packet_[1] != kVersion) return false;
  to -= kCrcSize;
  uint32_t crc = 0;
  for (std::size_t i = 0; i < 4; ++i) crc |= static_cast<uint32_t>(packet_[to + i]) << (8 * i);
  size_ = to - kHeaderSize;
  return crc32(packet_.data(), to) == crc;
}

}  // namespace head::link
