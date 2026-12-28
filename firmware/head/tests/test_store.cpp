// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The small memory for settings and hard stops, with the power going at the worst moments.
#include <array>
#include <cstring>
#include <vector>

#include "bench.hpp"
#include "head/store.hpp"

using namespace head;

namespace {

// Flash memory as the chip's maker describes it. `cut` counts bytes: at 0 the power is gone. -1: it stays.
struct Chip : Flash {
  std::vector<uint8_t> bytes = std::vector<uint8_t>(kSectors * kSector, 0x5A);  // whatever was there before
  std::array<int, kSectors> erased{};
  Chance chance{3};
  long cut = -1;
  bool overwritten = false;

  bool alive() {
    if (cut > 0) --cut;
    return cut != 0;
  }
  const uint8_t* data() const override { return bytes.data(); }
  void erase(std::size_t sector) override {
    ++erased[sector];
    for (std::size_t i = 0; i < kSector; ++i) {
      uint8_t& byte = bytes[sector * kSector + (i * 1031) % kSector];  // bits turn to one here and there
      if (alive()) byte = 0xFF;
      else if (chance.happens(0.3F)) byte = static_cast<uint8_t>(byte | static_cast<uint8_t>(255.0F * chance.share()));
    }
  }
  void write(std::size_t page, const uint8_t* from) override {
    for (std::size_t i = 0; i < kPage; ++i) {
      uint8_t& byte = bytes[page * kPage + i];
      if (alive()) {
        overwritten |= (byte & from[i]) != from[i];
        byte = byte & from[i];
      } else if (chance.happens(0.3F)) {
        byte = static_cast<uint8_t>(byte & (from[i] | static_cast<uint8_t>(255.0F * chance.share())));
      }
    }
  }
};

struct Record {
  std::array<uint32_t, 40> words{};
  explicit Record(uint32_t seed = 0) {
    for (std::size_t i = 0; i < words.size(); ++i) words[i] = seed * 2654435761U + static_cast<uint32_t>(i);
  }
  bool operator==(const Record& other) const { return words == other.words; }
};

}  // namespace

TEST_SUITE("store") {
  TEST_CASE("nothing is there at first, then always the newest record, and the memory wears evenly") {
    Chip chip;
    Store store(chip);
    Record out;
    CHECK_FALSE(store.load(&out, sizeof(out)));
    for (uint32_t i = 1; i <= 640; ++i) {
      const Record in(i);
      REQUIRE(store.save(&in, sizeof(in)));
      REQUIRE(store.load(&out, sizeof(out)));
      REQUIRE(out == in);
      REQUIRE(Store(chip).load(&out, sizeof(out)));  // after a restart
    }
    CHECK(out == Record(640));
    CHECK_FALSE(chip.overwritten);
    CHECK(chip.erased[0] <= 21);
    CHECK(chip.erased[1] <= 21);
    CHECK_FALSE(store.load(&out, sizeof(out) - 4));  // a record of an older program
  }

  TEST_CASE("the power goes at any moment: the old record or the new one is there, never a mixture") {
    Chip chip;
    Chance chance(11);
    uint32_t saved = 1;
    {
      const Record in(saved);
      REQUIRE(Store(chip).save(&in, sizeof(in)));
    }
    int cuts = 0, kept_old = 0;
    for (uint32_t i = 2; i < 3000; ++i) {
      const Record in(i);
      const bool cut = chance.happens(0.5F);
      if (cut) chip.cut = 1 + static_cast<long>(chance.share() * (chance.happens(0.4F) ? 4400.0F : 257.0F));
      const bool said_ok = Store(chip).save(&in, sizeof(in));
      const bool gone = chip.cut == 0;
      chip.cut = -1;
      Record out;
      REQUIRE(Store(chip).load(&out, sizeof(out)));
      if (gone) {
        ++cuts;
        const bool old = out == Record(saved);
        REQUIRE((old || out == in));
        kept_old += old ? 1 : 0;
        if (!old) saved = i;
      } else {
        REQUIRE(said_ok);
        REQUIRE(out == in);
        saved = i;
      }
    }
    CHECK(cuts > 500);
    CHECK(kept_old > 400);
  }

  TEST_CASE("the power goes two and three times in a row, at every step") {
    // Writing takes 256 steps. When a new sector begins, erasing it takes 4096 before that
    constexpr long kAt[] = {1, 2, 100, 255, 256, 257, 1500, 4095, 4096, 4097, 4250, 4351, 4352};
    int erasing = 0;
    for (uint32_t before : {1U, 2U, 15U, 16U, 17U, 31U, 32U, 33U, 47U}) {  // so many records are there already
      Chip start;
      for (uint32_t i = 1; i <= before; ++i) {
        const Record in(i);
        REQUIRE(Store(start).save(&in, sizeof(in)));
      }
      for (long first : kAt) {
        for (long second : kAt) {
          Chip chip = start;
          uint32_t known = before, next = before;
          for (long cut : {first, second, 1 + (first + second) % 4352}) {
            const Record in(++next);
            const int erased = chip.erased[0] + chip.erased[1];
            chip.cut = cut;
            const bool said_ok = Store(chip).save(&in, sizeof(in));
            const bool gone = chip.cut == 0;
            erasing += gone && chip.erased[0] + chip.erased[1] > erased ? 1 : 0;
            chip.cut = -1;
            Record out;
            REQUIRE(Store(chip).load(&out, sizeof(out)));
            if (out == in) known = next;
            REQUIRE(out == Record(known));
            REQUIRE((gone || (said_ok && known == next)));
          }
          const Record in(++next);  // and with power everything is as it should be
          Record out;
          REQUIRE(Store(chip).save(&in, sizeof(in)));
          REQUIRE(Store(chip).load(&out, sizeof(out)));
          REQUIRE(out == in);
          REQUIRE_FALSE(chip.overwritten);
        }
      }
    }
    CHECK(erasing > 200);
  }

  TEST_CASE("worn out memory is reported") {
    struct Worn : Chip {
      void write(std::size_t, const uint8_t*) override {}
    } chip;
    const Record in(5);
    CHECK_FALSE(Store(chip).save(&in, sizeof(in)));
    CHECK_FALSE(Store(chip).save(&in, Store::kMost + 1));
  }
}
