// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Packets on the USB line. tests/test_virtual_board.py checks the same code against its Python twin.
#include <doctest/doctest.h>

#include <algorithm>
#include <random>
#include <vector>

#include "trike/link.hpp"

using namespace trike;

namespace {

std::vector<uint8_t> pack(const link::Command& m, uint16_t sequence) {
  std::vector<uint8_t> data(link::kMaxEncoded);
  data.resize(link::encode(m, sequence, 123456, data.data()));
  return data;
}

}  // namespace

TEST_SUITE("link") {
  TEST_CASE("the usual checksum") {
    const uint8_t text[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(link::crc32(text, 9) == 0xCBF43926U);
  }

  TEST_CASE("a packet has one zero, at its end, and comes back as it was") {
    std::mt19937 random(1);
    link::Decoder decoder;
    for (int round = 0; round < 500; ++round) {
      link::Command m{};
      auto* bytes = reinterpret_cast<uint8_t*>(&m);
      // Long runs without a zero as well as many zeros: both are special cases of the encoding.
      const auto next = [&] { return static_cast<uint8_t>(round % 3 == 0 ? 0xAA : random() % (round % 5 + 1)); };
      std::generate_n(bytes, sizeof m, next);
      const std::vector<uint8_t> data = pack(m, static_cast<uint16_t>(round));
      for (std::size_t i = 0; i < data.size(); ++i) {
        CHECK((data[i] == 0) == (i + 1 == data.size()));
        CHECK(decoder.feed(data[i]) == (i + 1 == data.size()));
      }
      link::Command back{};
      REQUIRE(decoder.packet().read(back));
      CHECK(std::memcmp(&back, &m, sizeof m) == 0);
      CHECK(decoder.packet().header.sequence == round);
      CHECK(decoder.packet().header.time_us == 123456);
      link::Request other{};
      CHECK_FALSE(decoder.packet().read(other));
    }
    CHECK(decoder.dropped() == 0);
  }

  TEST_CASE("a damaged packet is dropped and the next one is read") {
    std::mt19937 random(2);
    link::Decoder decoder;
    unsigned good = 0;
    for (int round = 0; round < 3000; ++round) {
      link::Command m{};
      m.slots[0].kp = static_cast<float>(round);
      std::vector<uint8_t> data = pack(m, 1);
      data[random() % (data.size() - 1)] ^= static_cast<uint8_t>(1U << random() % 8);
      for (const uint8_t byte : data) good += decoder.feed(byte) ? 1 : 0;
      for (const uint8_t byte : pack(m, 2)) good += decoder.feed(byte) ? 1 : 0;
      link::Command back{};
      REQUIRE(decoder.packet().read(back));
      CHECK(back.slots[0].kp == static_cast<float>(round));
    }
    CHECK(good == 3000);
    CHECK(decoder.dropped() >= 3000);
  }

  // The byte that is missing still lies in the memory, from the packet before.
  TEST_CASE("a packet that lost its last byte is dropped, also right after the same packet") {
    std::vector<uint8_t> data = pack(link::Command{}, 1);
    link::Decoder decoder;
    bool arrived = false;
    for (const uint8_t byte : data) arrived = decoder.feed(byte);
    REQUIRE(arrived);
    data.erase(data.end() - 2);
    for (const uint8_t byte : data) CHECK_FALSE(decoder.feed(byte));
    CHECK(decoder.dropped() == 1);
  }

  TEST_CASE("noise without end does not overflow") {
    std::mt19937 random(3);
    link::Decoder decoder;
    for (int i = 0; i < 200000; ++i) CHECK_FALSE(decoder.feed(static_cast<uint8_t>(random() % 255 + 1)));
    for (int i = 0; i < 200000; ++i) decoder.feed(static_cast<uint8_t>(random()));
    decoder.feed(0);
    bool arrived = false;
    for (const uint8_t byte : pack(link::Command{}, 7)) arrived = decoder.feed(byte);
    CHECK(arrived);
  }

  TEST_CASE("another version of the link is not understood") {
    std::vector<uint8_t> data(link::kMaxEncoded);
    link::Request m{};
    const link::Header header{static_cast<uint8_t>(link::Type::kRequest), link::kVersion + 1, 1, 1};
    // Build it by hand, with a good checksum.
    std::vector<uint8_t> raw(sizeof header + sizeof m + 4);
    std::memcpy(raw.data(), &header, sizeof header);
    std::memcpy(raw.data() + sizeof header, &m, sizeof m);
    const uint32_t crc = link::crc32(raw.data(), raw.size() - 4);
    std::memcpy(raw.data() + raw.size() - 4, &crc, 4);
    link::Decoder decoder;
    std::vector<uint8_t> run;
    bool arrived = false;
    const auto flush = [&] {
      arrived = decoder.feed(static_cast<uint8_t>(run.size() + 1)) || arrived;
      for (const uint8_t byte : run) arrived = decoder.feed(byte) || arrived;
      run.clear();
    };
    for (const uint8_t byte : raw) {
      if (byte == 0) flush();
      else run.push_back(byte);
    }
    flush();
    arrived = decoder.feed(0) || arrived;
    CHECK_FALSE(arrived);
    CHECK(decoder.dropped() == 1);
  }

  TEST_CASE("a payload that is too long is not sent") {
    std::vector<uint8_t> payload(link::kMaxPayload + 1);
    std::vector<uint8_t> out(2 * link::kMaxEncoded);
    CHECK(link::encode(link::Type::kStatus, 0, 0, payload.data(), payload.size(), out.data()) == 0);
  }
}
