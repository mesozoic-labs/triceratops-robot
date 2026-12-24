// The row of lights along the edge of the frill.
#pragma once

#include "head/life.hpp"

namespace head {

class Lights {
 public:
  void begin();
  void show(const Strip& strip);

 private:
  unsigned machine_ = 0, channel_ = 0;
};

}  // namespace head
