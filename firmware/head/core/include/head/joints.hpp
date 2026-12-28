// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// All joints together: which of them are driven, which feel for their stop, which are held by somebody. Between the
// wishes of the head and the servos.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "head/config.hpp"
#include "head/link_messages.hpp"
#include "head/motion.hpp"
#include "head/servos.hpp"

namespace head {

// Things worth a line in a log, on their way to the computer. If nobody fetches them the oldest are lost.
class Notes {
 public:
  void add(link::Event event, int32_t value, uint32_t detail = 0) { about(255, event, value, detail); }
  void about(std::size_t joint, link::Event event, int32_t value, uint32_t detail = 0);
  bool peek(link::EventNote& note) const;  // the oldest one. False: none left
  void drop();                             // forget it

 private:
  std::array<link::EventNote, 32> notes_{};
  std::size_t first_ = 0, count_ = 0;
};

class Joints {
 public:
  enum class Phase : uint8_t {
    kLoose,    // no torque
    kHeld,     // holds where it stands, its angle is not known
    kFinding,  // feels for a stop
    kDriven,   // its angle is known, it follows the wishes
  };

  Joints(Wire& wire, Notes& notes) : servos_(wire), notes_(notes) {}

  // Share of its force with which a joint holds, moves slowly and feels for its stops. The neck gets more on the robot
  float hold_share(std::size_t joint) const { return on_robot_ ? kJoint[joint].hold_robot : kJoint[joint].hold_stand; }
  void stand_on(link::Place place) {
    on_robot_ = place == link::Place::kRobot;
    motion_.beside_legs(on_robot_);
  }

  // The power was off. What is remembered of the stops stays a guess that has to be confirmed.
  void forget();
  bool hold(std::size_t joint);  // torque on, where it stands
  // From kHeld: until it feels for its stop it moves by what it remembers of it. False: it remembers nothing of use.
  bool go_by_memory(std::size_t joint);
  void find_stop(std::size_t joint);  // from kHeld or kDriven
  // Goes to the other stop as well. If the way between them is as long as it should be, the right servo sits on the
  // joint and nothing is loose or in the way.
  void check_travel(std::size_t joint);
  // Its angle may be wrong: it stays where it stands, and everything else keeps clear of all places where it could be.
  void distrust(std::size_t joint);
  // Has not found its stop where it should be. It stays where it is instead of trying again.
  void give_up(std::size_t joint);
  bool room_to_find(std::size_t joint) const;  // everything else has kept clear
  void let_go();

  // One cycle: moves all joints toward `wish`, talks to the servos, notices what goes wrong. strength: share of the
  // force that a joint uses when it holds or moves slowly.
  void step(const Angles& wish, const Angles& fastest, const Angles& strength, float dt);

  Phase phase(std::size_t joint) const { return phase_[joint]; }
  const std::array<bool, kJoints>& known() const { return known_; }  // its angle, if only by memory
  bool felt(std::size_t joint) const { return known_[joint] && !by_memory_[joint]; }
  bool all_felt() const;
  bool finding() const;
  bool in_vain(std::size_t joint) const { return pause_[joint] > 0.0F; }  // it tries again in a moment
  bool yielding(std::size_t joint) const { return soft_[joint] > 0.0F; }
  bool confirmed(std::size_t joint) const { return confirmed_[joint]; }
  bool may_have_slipped(std::size_t joint) const { return doubt_[joint]; }
  float slipped(std::size_t joint) const { return slip_[joint]; }  // so many degrees, as its stop said the last time
  int failed() const { return failed_; }                           // the joint that did not find its stop, -1: none
  int beyond() const { return beyond_; }                           // the joint that stands outside its stops, -1: none
  int idle() const { return idle_; }  // the joint that neither follows nor pushes, -1: none
  const Angles& angles() const { return angle_; }
  float load(std::size_t joint) const { return servos_.state(joint).load; }
  float travel(std::size_t joint) const { return travel_[joint]; }
  bool moving_fast() const;

  float middle(std::size_t joint) const { return middle_[joint]; }
  bool remembered(std::size_t joint) const { return remembered_[joint]; }
  void remember(std::size_t joint, float middle, float travel) {
    middle_[joint] = middle, travel_[joint] = travel, remembered_[joint] = true;
  }
  void forget_stop(std::size_t joint) { remembered_[joint] = false; }

  Servos& servos() { return servos_; }
  const Servos& servos() const { return servos_; }
  const Motion& motion() const { return motion_; }

 private:
  void drive(std::size_t joint);
  void stand(std::size_t joint);
  void watch(std::size_t joint, float dt);
  void help(std::size_t joint, float spread, float dt);
  void wait(std::size_t joint, float dt);
  void seek(std::size_t joint, float dt);
  float off_middle(std::size_t joint, bool high) const;

  // The lowest and highest target of the last moments: somewhere between them a healthy servo should be
  static constexpr std::size_t kRecent = static_cast<std::size_t>(safety::kServoLag / 0.01F + 0.5F);

  Servos servos_;
  Notes& notes_;
  Motion motion_;
  std::array<StopFinder, kJoints> finder_{};
  std::array<Phase, kJoints> phase_{};
  std::array<bool, kJoints> known_{}, by_memory_{}, remembered_{}, confirmed_{}, doubt_{}, second_{};
  std::array<uint8_t, kJoints> tries_{};
  std::array<uint8_t, kJoints> again_{};  // so many times it has given way at the same place
  std::array<uint8_t, kJoints>
      in_vain_{};  // 1: pushed forward, 2: back, while its servo told `same_number_` all the time
  Angles middle_{}, angle_{}, travel_{}, slip_{}, same_number_{};
  std::array<Angles, kRecent> recent_{};  // targets
  std::size_t now_ = 0;
  bool on_robot_ = false;
  // Degrees that are added to the goal because friction and weight eat them, and what they are made of: what a joint
  // has learned about both, and what is still missing
  Angles trim_{}, friction_{}, weight_{}, missing_{};
  Angles usual_friction_{}, usual_weight_{};  // what both were while nothing stood in the way
  Angles gave_way_at_{}, stands_at_{};        // degrees
  Angles held_{}, thin_{}, limp_{}, soft_{}, shy_{}, pause_{}, blocked_{};  // seconds
  int failed_ = -1, beyond_ = -1, idle_ = -1;
};

}  // namespace head
