// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// Not a test: writes what the simulated head looks like, for `python3 -m firmware.head.pictures`, which draws it. It
// runs only if HEAD_FACES names a folder. One line of angles for each picture, and both eyes as the displays get them.
#include <cstdio>
#include <cstdlib>
#include <string>

#include "bench.hpp"
#include "head/eyes.hpp"

using namespace head;
using namespace head::sim;

TEST_SUITE("faces") {
  TEST_CASE("every mood, six looks, and what a hand and a noise do") {
    const char* folder = std::getenv("HEAD_FACES");
    if (folder == nullptr) return;
    const std::string home = std::string(folder) + "/";
    std::FILE* list = std::fopen((home + "faces.txt").c_str(), "w");
    REQUIRE(list != nullptr);
    static const EyePainter painter;
    static Picture picture;
    Bench b(7);
    int number = 0;
    const auto look = [&](const std::string& what) {
      std::fprintf(list, "%d %s %.2f", number, what.c_str(), static_cast<double>(b.time()));
      for (std::size_t i = 0; i < kJoints; ++i) std::fprintf(list, " %.2f", static_cast<double>(b.real(i)));
      std::fprintf(list, "\n");
      for (const bool left : {true, false}) {
        painter.paint(picture, b.head().show().eyes[left ? 0 : 1], left);
        const std::string name = home + std::to_string(number) + (left ? "_left" : "_right") + ".rgb565";
        std::FILE* file = std::fopen(name.c_str(), "wb");
        REQUIRE(file != nullptr);
        const bool dark = b.head().show().screen < 0.05F;  // behind closed lids the displays are off
        for (const uint16_t dot : picture) {
          std::fputc(dark ? 0 : dot >> 8, file);
          std::fputc(dark ? 0 : dot & 255, file);
        }
        std::fclose(file);
      }
      ++number;
    };
    b.wake_on_stand();
    b.live(1.5F);
    look("greets");
    b.hello();
    for (std::size_t mood = 0; mood < link::kMoodCount; ++mood) {
      b.say(link::SetMood{static_cast<uint8_t>(mood), {}, 1.0F, 0.0F});
      b.live(3.0F);
      for (int i = 0; i < 6; ++i) {
        b.live(0.8F);
        look(link::name(static_cast<link::Mood>(mood)));
      }
    }
    b.say(link::SetMood{static_cast<uint8_t>(link::Mood::kCalm), {}, 1.0F, 0.0F});
    b.live(6.0F);
    for (int i = 0; i < 5; ++i) {
      if (i == 1) b.senses.feelings.touch[2] = 0.9F;  // its left cheek
      b.live(0.5F);
      look("touched");
    }
    REQUIRE(b.told(link::Event::kTouched));
    b.senses.feelings.touch[2] = 0.0F;
    b.live(8.0F);
    // It does not listen while its own servos are loud. So the noise comes when it has been still for a moment
    for (float still = 0.0F; still < 0.6F; still = b.head().joints().moving_fast() ? 0.0F : still + 0.02F)
      b.live(0.02F);
    look("noise");
    b.senses.feelings.noise = 30.0F;
    b.live(0.1F);
    b.senses.feelings.noise = 0.0F;
    for (int i = 1; i < 5; ++i) {
      b.live(i == 1 ? 0.3F : 0.4F);
      look("noise");
    }
    REQUIRE(b.told(link::Event::kNoise));
    std::fclose(list);
  }
}
