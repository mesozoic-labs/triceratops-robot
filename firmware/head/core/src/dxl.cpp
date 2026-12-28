// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "head/dxl.hpp"

namespace head::dxl {
namespace {

constexpr std::array<uint8_t, 4> kStart{0xFF, 0xFF, 0xFD, 0x00};

constexpr std::array<uint16_t, 256> make_table() {
  std::array<uint16_t, 256> table{};
  for (unsigned i = 0; i < 256; ++i) {
    unsigned value = i << 8;
    for (int bit = 0; bit < 8; ++bit) value = (value & 0x8000U) ? (value << 1) ^ 0x8005U : value << 1;
    table[i] = static_cast<uint16_t>(value);
  }
  return table;
}
constexpr auto kTable = make_table();

}  // namespace

uint16_t crc16(const uint8_t* data, std::size_t size) {
  unsigned crc = 0;
  for (std::size_t i = 0; i < size; ++i) crc = ((crc << 8) ^ kTable[((crc >> 8) ^ data[i]) & 0xFFU]) & 0xFFFFU;
  return static_cast<uint16_t>(crc);
}

Request::Request(uint8_t id, Instruction instruction) {
  for (uint8_t b : kStart) byte(b);
  byte(id).byte(0).byte(0).byte(static_cast<uint8_t>(instruction));
}

Request& Request::byte(uint8_t value) {
  if (size_ < bytes_.size()) bytes_[size_++] = value;
  return *this;
}

Request& Request::number(uint32_t value, std::size_t bytes) {
  for (std::size_t i = 0; i < bytes; ++i) byte(static_cast<uint8_t>(value >> (8 * i)));
  return *this;
}

void Request::finish() {
  for (std::size_t i = 9; i < size_; ++i) {
    if (bytes_[i - 2] != 0xFF || bytes_[i - 1] != 0xFF || bytes_[i] != 0xFD) continue;
    if (size_ == bytes_.size()) break;
    for (std::size_t k = size_++; k > i + 1; --k) bytes_[k] = bytes_[k - 1];
    bytes_[++i] = 0xFD;
  }
  const std::size_t length = size_ - 7 + 2;
  bytes_[5] = static_cast<uint8_t>(length);
  bytes_[6] = static_cast<uint8_t>(length >> 8);
  number(crc16(bytes_.data(), size_), 2);
}

uint32_t Reply::number(std::size_t at, std::size_t bytes) const {
  uint32_t value = 0;
  for (std::size_t i = 0; i < bytes && at + i < size; ++i) value |= static_cast<uint32_t>(data[at + i]) << (8 * i);
  return value;
}

int32_t Reply::signed_number(std::size_t at, std::size_t bytes) const {
  const uint32_t value = number(at, bytes);
  return bytes == 2 ? static_cast<int16_t>(value) : static_cast<int32_t>(value);
}

bool ReplyReader::feed(uint8_t byte) {
  if (size_ < kStart.size() && byte != kStart[size_]) {
    // FF FF FF FD still holds a start: one FF more only moves it on
    size_ = byte == 0xFF ? (size_ == 2 ? 2 : 1) : 0;
    if (size_ == 1) bytes_[0] = 0xFF;
    return false;
  }
  bytes_[size_++] = byte;
  if (size_ == 7) {
    whole_ = 7U + bytes_[5] + (static_cast<std::size_t>(bytes_[6]) << 8);
    if (whole_ < 11 || whole_ > bytes_.size()) size_ = 0;
  }
  if (size_ < 7 || size_ < whole_) return false;
  size_ = 0;
  return finish();
}

bool ReplyReader::finish() {
  const std::size_t end = whole_ - 2;
  const unsigned sum = bytes_[end] | static_cast<unsigned>(bytes_[end + 1]) << 8;
  if (crc16(bytes_.data(), end) != sum || bytes_[7] != static_cast<uint8_t>(Instruction::kStatus)) return false;
  reply_.id = bytes_[4];
  reply_.error = bytes_[8];
  reply_.size = 0;
  for (std::size_t i = 9; i < end; ++i) {
    if (reply_.size < reply_.data.size()) reply_.data[reply_.size++] = bytes_[i];
    if (bytes_[i] == 0xFD && bytes_[i - 1] == 0xFF && bytes_[i - 2] == 0xFF) ++i;  // the doubled FD
  }
  return true;
}

}  // namespace head::dxl
