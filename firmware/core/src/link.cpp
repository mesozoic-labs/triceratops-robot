// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "trike/link.hpp"

namespace trike::link {

uint32_t crc32(const uint8_t* data, std::size_t size) {
  // One table entry per half byte: small enough for the Teensy, fast enough for 500 packets a second.
  static constexpr uint32_t kTable[16] = {0x00000000U, 0x1DB71064U, 0x3B6E20C8U, 0x26D930ACU, 0x76DC4190U, 0x6B6B51F4U,
                                          0x4DB26158U, 0x5005713CU, 0xEDB88320U, 0xF00F9344U, 0xD6D6A3E8U, 0xCB61B38CU,
                                          0x9B64C2B0U, 0x86D3D2D4U, 0xA00AE278U, 0xBDBDF21CU};
  uint32_t crc = 0xFFFFFFFFU;
  for (std::size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    crc = (crc >> 4) ^ kTable[crc & 0x0FU];
    crc = (crc >> 4) ^ kTable[crc & 0x0FU];
  }
  return ~crc;
}

std::size_t encode(Type type, uint16_t sequence, uint32_t time_us, const void* payload, std::size_t size,
                   uint8_t* out) {
  if (size > kMaxPayload) return 0;
  uint8_t raw[kMaxPacket];
  const Header header{static_cast<uint8_t>(type), kVersion, sequence, time_us};
  std::memcpy(raw, &header, kHeaderSize);
  if (size > 0) std::memcpy(raw + kHeaderSize, payload, size);
  const uint32_t crc = crc32(raw, kHeaderSize + size);
  std::memcpy(raw + kHeaderSize + size, &crc, kCrcSize);
  const std::size_t total = kHeaderSize + size + kCrcSize;

  std::size_t code_at = 0;  // where the length of the current run goes
  std::size_t at = 1;
  uint8_t code = 1;
  for (std::size_t i = 0; i < total; ++i) {
    if (raw[i] != 0) {
      out[at++] = raw[i];
      ++code;
    }
    if (raw[i] == 0 || code == 0xFF) {
      out[code_at] = code;
      code_at = at++;
      code = 1;
    }
  }
  out[code_at] = code;
  out[at++] = 0;
  return at;
}

bool Decoder::feed(uint8_t byte) {
  if (byte != 0) {
    if (length_ < buffer_.size()) {
      buffer_[length_++] = byte;
    } else {
      overflow_ = true;
    }
    return false;
  }
  const bool good = finish();
  if (!good && (length_ > 0 || overflow_)) ++dropped_;
  length_ = 0;
  overflow_ = false;
  return good;
}

bool Decoder::finish() {
  if (overflow_ || length_ == 0) return false;
  // Unpack COBS in place: the output never overtakes the input.
  std::size_t in = 0;
  std::size_t out = 0;
  while (in < length_) {
    const uint8_t code = buffer_[in++];
    if (in + code - 1U > length_) return false;
    for (uint8_t i = 1; i < code; ++i) buffer_[out++] = buffer_[in++];
    if (code != 0xFF && in < length_) buffer_[out++] = 0;
  }
  if (out < kHeaderSize + kCrcSize) return false;
  const std::size_t body = out - kCrcSize;
  uint32_t crc = 0;
  std::memcpy(&crc, buffer_.data() + body, kCrcSize);
  if (crc != crc32(buffer_.data(), body)) return false;
  std::memcpy(&packet_.header, buffer_.data(), kHeaderSize);
  if (packet_.header.version != kVersion) return false;
  packet_.payload = buffer_.data() + kHeaderSize;
  packet_.size = body - kHeaderSize;
  return true;
}

}  // namespace trike::link
