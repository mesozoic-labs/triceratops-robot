// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The two languages of the head: the servos' (makers' examples) and the computer's.
#include <cstring>

#include "bench.hpp"

using namespace head;
using dxl::Instruction;
using dxl::Register;
using Bytes = std::vector<uint8_t>;

namespace {

Bytes bytes(dxl::Request& request) {
  request.finish();
  return {request.data(), request.data() + request.size()};
}

int replies_in(const Bytes& stream, dxl::Reply& last) {
  dxl::ReplyReader reader;
  int count = 0;
  for (uint8_t byte : stream) {
    if (reader.feed(byte)) last = reader.reply(), ++count;
  }
  return count;
}

}  // namespace

TEST_SUITE("language") {
  TEST_CASE("instructions are the maker's examples, byte for byte") {
    dxl::Request ping(1, Instruction::kPing);
    CHECK(bytes(ping) == Bytes{0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x03, 0x00, 0x01, 0x19, 0x4E});
    dxl::Request everybody(dxl::kEverybody, Instruction::kPing);
    CHECK(bytes(everybody) == Bytes{0xFF, 0xFF, 0xFD, 0x00, 0xFE, 0x03, 0x00, 0x01, 0x31, 0x42});
    dxl::Request read(1, Instruction::kRead);
    read.number(132, 2).number(4, 2);
    CHECK(bytes(read) == Bytes{0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x07, 0x00, 0x02, 0x84, 0x00, 0x04, 0x00, 0x1D, 0x15});
    dxl::Request write(1, Instruction::kWrite);
    write.place(Register::kGoalPosition).number(512, 4);
    CHECK(bytes(write) ==
          Bytes{0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x09, 0x00, 0x03, 0x74, 0x00, 0x00, 0x02, 0x00, 0x00, 0xCA, 0x89});
    dxl::Request reboot(1, Instruction::kReboot);
    CHECK(bytes(reboot) == Bytes{0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x03, 0x00, 0x08, 0x2F, 0x4E});
  }

  TEST_CASE("answers are read, also between noise") {
    const Bytes ping{0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x07, 0x00, 0x55, 0x00, 0x06, 0x04, 0x26, 0x65, 0x5D};
    const Bytes position{0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x08, 0x00, 0x55, 0x00, 0xA6, 0x00, 0x00, 0x00, 0x8C, 0xC0};
    dxl::Reply reply;
    CHECK(replies_in(ping, reply) == 1);
    CHECK(reply.number(0, 2) == 1030);
    CHECK(reply.data[2] == 38);
    Bytes stream{0x00, 0xFF, 0xFF, 0xFF, 0xFD};
    stream.insert(stream.end(), position.begin(), position.end());
    stream.push_back(0xFF);
    stream.insert(stream.end(), ping.begin(), ping.end());
    CHECK(replies_in(stream, reply) == 2);
    for (std::size_t i = 4; i < position.size(); ++i) {  // every single broken byte is noticed
      Bytes broken = position;
      broken[i] ^= 0x04;
      CHECK(replies_in(broken, reply) == 0);
    }
  }

  TEST_CASE("a value that looks like the start of a message gets through") {
    // FF FF FD in the data is doubled on the wire. The simulated servo has its own code for it.
    sim::Bench b;
    b.servos[0].put(52, 4, 0);
    sim::Servo servo(1200, 7, 1000000);
    servo.power(true);
    servo.run(1000000);
    const Bytes sent = servo.answer(0, {0xFF, 0xFF, 0xFD, 0x12, 0xFF, 0xFF, 0xFD});
    dxl::Reply reply;
    REQUIRE(replies_in(sent, reply) == 1);
    CHECK(reply.size == 7);
    CHECK(reply.data[3] == 0x12);
  }

  TEST_CASE("packets of the computer: all or nothing") {
    link::Move move{};
    for (std::size_t i = 0; i < kJoints; ++i) move.position[i] = 0.5F * static_cast<float>(i);
    std::array<uint8_t, link::kMaxEncoded> out{};
    const std::size_t size = link::encode(link::TypeOf<link::Move>::value, 7, 99, &move, sizeof(move), out.data());
    CHECK(std::count(out.begin(), out.begin() + static_cast<long>(size), 0) == 1);
    link::Reader reader;
    link::Move got{};
    int whole = 0;
    for (std::size_t i = 0; i < size; ++i) whole += reader.feed(out[i]) && reader.read(got) ? 1 : 0;
    REQUIRE(whole == 1);
    CHECK(std::memcmp(&got, &move, sizeof(move)) == 0);
    int wrong = 0;
    for (std::size_t broken = 0; broken + 1 < size; ++broken) {
      for (uint8_t bit = 1; bit != 0; bit = static_cast<uint8_t>(bit << 1)) {
        link::Reader r;
        for (std::size_t i = 0; i < size; ++i) {
          wrong += r.feed(i == broken ? static_cast<uint8_t>(out[i] ^ bit) : out[i]) ? 1 : 0;
        }
      }
    }
    CHECK(wrong == 0);
  }

  TEST_CASE("endless rubbish does no harm") {
    sim::Bench b;
    Chance chance(5);
    for (int i = 0; i < 20000; ++i) b.to_head.push_back(static_cast<uint8_t>(256.0F * chance.share()));
    b.live(3.0F);
    CHECK(b.head().state() == link::State::kOff);
    b.to_head.push_back(0);  // a program begins with this byte. It ends whatever came before
    b.hello();
    b.live(0.1F);
    REQUIRE(b.identity);
    CHECK(b.identity->config == kFingerprint);
  }
}
