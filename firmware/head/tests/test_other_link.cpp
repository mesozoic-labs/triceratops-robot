// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The legs' board and the head speak over the same frame, and a program may open the wrong port. What is meant for one
// must never move the other. The other side here is the legs' own code, firmware/core.
#include <algorithm>

#include "bench.hpp"
#include "trike/link.hpp"

using namespace head;
using link::State;

namespace {

using Packet = std::array<uint8_t, trike::link::kMaxEncoded>;

// What the head sends in answer to these packets: nothing but its usual reports
void head_ignores(sim::Bench& b, const std::vector<uint8_t>& packets) {
  b.ack.reset();
  b.settings.reset();
  b.events.clear();
  b.to_head.insert(b.to_head.end(), packets.begin(), packets.end());
  b.live(1.0F);
  CHECK(b.to_head.empty());
  CHECK(b.head().state() == State::kLiving);
  CHECK_FALSE(b.ack);
  CHECK_FALSE(b.settings);
  CHECK_FALSE(b.told(link::Event::kStateChanged));
}

}  // namespace

TEST_SUITE("other link") {
  TEST_CASE("whatever a program for the legs sends, the head goes on as if nothing had happened") {
    sim::Bench b;
    b.wake_on_stand();
    b.hello();  // a program for the head was here before
    b.live(0.1F);
    REQUIRE(b.identity);
    Packet out{};
    std::vector<uint8_t> packets;
    const auto add = [&](trike::link::Type type, const void* payload, std::size_t size) {
      const std::size_t length = trike::link::encode(type, 1, 2, payload, size, out.data());
      REQUIRE(length > 0);
      packets.insert(packets.end(), out.begin(), out.begin() + static_cast<long>(length));
    };
    // Its number and its length are those of our Request, and its first byte stands where the action stands
    static_assert(static_cast<int>(trike::link::TypeOf<trike::link::SelectProfile>::value) ==
                      static_cast<int>(link::TypeOf<link::Request>::value) &&
                  sizeof(trike::link::SelectProfile) == sizeof(link::Request));
    for (uint8_t action = 0; action < 32; ++action) {
      trike::link::SelectProfile select{};
      select.config_hash = 0x5A5A5A00U + action;
      add(trike::link::TypeOf<trike::link::SelectProfile>::value, &select, sizeof(select));
    }
    head_ignores(b, packets);

    // Every number with every length that a message of ours has
    packets.clear();
    const std::vector<uint8_t> payload(link::kMaxPayload, static_cast<uint8_t>(link::Action::kLimp));
    for (int type = 0; type < 256; ++type) {
      for (const std::size_t size : {sizeof(link::Hello), sizeof(link::Request), sizeof(link::Move),
                                     sizeof(link::Lights), sizeof(link::SetMood), sizeof(link::Settings)}) {
        add(static_cast<trike::link::Type>(type), payload.data(), size);
      }
    }
    head_ignores(b, packets);
    CHECK(b.ask(link::Action::kGetSettings) == link::Result::kOk);  // it does still hear its own program
  }

  TEST_CASE("whatever the head or a program for it sends, the legs' board does not take it for its own") {
    trike::link::Decoder legs;
    Packet out{};
    const std::vector<uint8_t> payload(link::kMaxPayload, 1);
    uint32_t sent = 0;
    int taken = 0;
    for (int type = 0; type < 256; ++type) {
      for (std::size_t size = 0; size <= link::kMaxPayload; size += 4) {
        const std::size_t length = link::encode(static_cast<link::Type>(type), 1, 2, payload.data(), size, out.data());
        ++sent;
        for (std::size_t i = 0; i < length; ++i) taken += legs.feed(out[i]) ? 1 : 0;
      }
    }
    CHECK(taken == 0);
    CHECK(legs.dropped() == sent);
  }
}
