// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The ear, with sounds from the computer. Loudness of a room and gain of the amplifier: see electrical/head/.
#include <cmath>

#include "bench.hpp"
#include "head/ear.hpp"

using namespace head;

namespace {

struct Room {
  Ear ear;
  Chance chance{7};
  float middle = 2048.0F;  // where the amplifier rests
  double time = 0.0;
  float peak = 0.0F;

  // Seconds of noise and of a tone, both as steps of the converter (effective value)
  void sound(float seconds, float noise, float tone = 0.0F, float pitch = 1000.0F) {
    for (int step = 0; step < static_cast<int>(seconds * 100.0F); ++step) {
      for (uint32_t i = 0; i < Ear::kRate / 100; ++i) {
        time += 1.0 / Ear::kRate;
        const float hiss = noise * 2.45F * chance.around_zero();
        const float sine = tone * 1.414F * static_cast<float>(std::sin(6.283185 * pitch * time));
        ear.hear(static_cast<uint16_t>(limit(middle + hiss + sine, 0.0F, 4095.0F)));
      }
      ear.step(0.01F);
      peak = std::max(peak, ear.noise());
    }
  }
};

}  // namespace

TEST_SUITE("ear") {
  TEST_CASE("a clap is a sudden noise in a quiet room and in a loud one, steady noise is not") {
    for (float usual : {2.0F, 8.0F, 30.0F}) {  // steps: a quiet room, a talk nearby, a hall full of people
      CAPTURE(usual);
      Room room;
      room.sound(12.0F, usual);
      room.peak = 0.0F;
      room.sound(5.0F, usual);
      CHECK(room.peak < 0.6F * ear::kNoise);
      room.sound(0.05F, 400.0F);
      CHECK(room.peak > ear::kNoise);
      room.sound(2.0F, usual);
      CHECK(room.ear.noise() < 0.5F * ear::kNoise);
    }
  }

  TEST_CASE("it gets used to a loud room and hears well again in a quiet one") {
    Room room;
    room.sound(5.0F, 2.0F);
    room.sound(0.5F, 40.0F);
    CHECK(room.ear.noise() > ear::kNoise);
    room.sound(20.0F, 40.0F);
    CHECK(room.ear.noise() < 3.0F);
    room.sound(3.0F, 2.0F);
    room.peak = 0.0F;
    room.sound(0.1F, 30.0F);
    CHECK(room.peak > ear::kNoise);
  }

  TEST_CASE("hum from the mains and a drifting middle are not heard") {
    Room room;
    room.sound(10.0F, 2.0F);
    room.peak = 0.0F;
    room.sound(3.0F, 2.0F, 10.0F, 50.0F);  // five times as strong as the noise of the room
    CHECK(room.peak < 0.6F * ear::kNoise);
    room.peak = 0.0F;
    for (int i = 0; i < 300; ++i, room.middle += 1.0F) room.sound(0.01F, 2.0F);
    CHECK(room.peak < 0.6F * ear::kNoise);
  }

  TEST_CASE("without its amplifier or without samples it says so and stays silent") {
    Room room;
    CHECK_FALSE(room.ear.works());
    room.sound(1.0F, 2.0F);
    CHECK(room.ear.works());
    for (float stuck : {0.0F, 4095.0F}) {
      room.middle = stuck;
      room.sound(1.0F, 0.0F);
      CHECK_FALSE(room.ear.works());
      CHECK(room.ear.noise() == 0.0F);
      room.middle = 2048.0F;
      room.sound(1.0F, 2.0F);
      CHECK(room.ear.works());
    }
    room.ear.step(0.01F);
    CHECK_FALSE(room.ear.works());
  }
}
