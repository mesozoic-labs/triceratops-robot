// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Keeps one small record in flash memory. Whatever moment the power goes, the last complete record is still there.
#pragma once

#include <cstddef>
#include <cstdint>

namespace head {

// Two sectors of flash memory. Erasing sets all bits, writing can only clear them.
class Flash {
 public:
  static constexpr std::size_t kSector = 4096, kSectors = 2, kPage = 256;

  virtual ~Flash() = default;
  virtual const uint8_t* data() const = 0;  // kSectors * kSector bytes
  virtual void erase(std::size_t sector) = 0;
  virtual void write(std::size_t page, const uint8_t* bytes) = 0;  // kPage bytes, page counts through both sectors
};

class Store {
 public:
  static constexpr std::size_t kMost = Flash::kPage - 16;  // bytes in a record

  explicit Store(Flash& flash) : flash_(flash) {}

  // False if nothing of this size was ever saved.
  bool load(void* data, std::size_t size) const;
  // Writes into the next free page and reads it back. A sector is erased only when the next page is its first one, and
  // at that moment the newest record lies in the other sector.
  bool save(const void* data, std::size_t size);

 private:
  static constexpr std::size_t kPages = Flash::kSectors * Flash::kSector / Flash::kPage;
  static constexpr std::size_t kPerSector = Flash::kSector / Flash::kPage;

  const uint8_t* page(std::size_t number) const { return flash_.data() + number * Flash::kPage; }
  bool good(std::size_t number) const;
  bool blank(std::size_t number) const;
  std::size_t newest() const;  // kPages: there is none

  Flash& flash_;
};

}  // namespace head
