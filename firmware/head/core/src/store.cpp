// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

#include "head/store.hpp"

#include <algorithm>
#include <array>
#include <cstring>

#include "head/packets.hpp"

namespace head {
namespace {

// A page: this header, the record, ones, and the checksum of everything before it in the last four bytes.
struct Header {
  uint32_t magic, count, size;
};
constexpr uint32_t kMagic = 0x44414548;  // "HEAD"
constexpr std::size_t kSum = Flash::kPage - 4;

Header header_of(const uint8_t* page) {
  Header header{};
  std::memcpy(&header, page, sizeof(header));
  return header;
}

}  // namespace

bool Store::good(std::size_t number) const {
  uint32_t sum = 0;
  std::memcpy(&sum, page(number) + kSum, sizeof(sum));
  return header_of(page(number)).magic == kMagic && sum == link::crc32(page(number), kSum);
}

bool Store::blank(std::size_t number) const {
  return std::all_of(page(number), page(number) + Flash::kPage, [](uint8_t byte) { return byte == 0xFF; });
}

std::size_t Store::newest() const {
  std::size_t best = kPages;
  for (std::size_t i = 0; i < kPages; ++i) {
    if (good(i) && (best == kPages || header_of(page(i)).count > header_of(page(best)).count)) best = i;
  }
  return best;
}

bool Store::load(void* data, std::size_t size) const {
  const std::size_t from = newest();
  if (from == kPages || header_of(page(from)).size != size || size > kMost) return false;
  std::memcpy(data, page(from) + sizeof(Header), size);
  return true;
}

bool Store::save(const void* data, std::size_t size) {
  if (size > kMost) return false;
  const std::size_t last = newest();
  Header header{kMagic, last == kPages ? 1 : header_of(page(last)).count + 1, static_cast<uint32_t>(size)};
  std::array<uint8_t, Flash::kPage> bytes{};
  bytes.fill(0xFF);
  std::memcpy(bytes.data(), &header, sizeof(header));
  std::memcpy(bytes.data() + sizeof(header), data, size);
  const uint32_t sum = link::crc32(bytes.data(), kSum);
  std::memcpy(bytes.data() + kSum, &sum, sizeof(sum));

  // A page that is not blank is the rest of a writing that was cut off, or its flash is worn out
  std::size_t to = last == kPages ? 0 : (last + 1) % kPages;
  for (std::size_t tries = 0; tries < kPages; ++tries, to = (to + 1) % kPages) {
    if (last != kPages && to / kPerSector == last / kPerSector && to <= last) return false;  // once around: no room
    // Even if it looks blank: when the power went in the middle of erasing, its bits may stand on the edge
    if (to % kPerSector == 0) flash_.erase(to / kPerSector);
    if (!blank(to)) continue;
    flash_.write(to, bytes.data());
    if (std::memcmp(page(to), bytes.data(), Flash::kPage) == 0) return true;
  }
  return false;
}

}  // namespace head
