// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// One CAN bus with true timing: a frame takes as long as its bits, the lowest ID goes first, nobody talks at once.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

namespace sim {

using Bytes = std::array<uint8_t, 8>;

// Bits on the wire for a standard frame with 8 data bytes, stuffing and the gap after it included.
unsigned frame_bits(uint32_t id, const Bytes& data);

class CanBus {
 public:
  static constexpr int kBoard = -1;  // who sent it: the board, or the number of a drive

  struct Frame {
    uint32_t id = 0;
    Bytes data{};
    int from = kBoard;
    double ready = 0.0;   // when its sender wants to send it, s
    double length = 0.0;  // s on the wire. send() fills it in
  };

  explicit CanBus(double bitrate) : bitrate_(bitrate) {}

  void send(Frame frame) {
    frame.length = frame_bits(frame.id, frame.data) / bitrate_;
    waiting_.push_back(frame);
  }

  // Runs the bus up to `until` and calls `arrived` at the end of each frame, with the time. That may send new frames.
  void run(double until, const std::function<void(const Frame&, double)>& arrived);

  void drop_from_board();  // the board gives up what it could not send in its last cycle
  void clear() { waiting_.clear(); }
  bool empty() const { return waiting_.empty(); }
  std::size_t waiting_from_board() const;

  double busy = 0.0;  // s of traffic since someone set this to 0

 private:
  double bitrate_;
  double free_at_ = 0.0;
  std::vector<Frame> waiting_;
};

}  // namespace sim
