// The end of the controller's flash memory, for settings and hard stops.
#pragma once

#include "head/store.hpp"

namespace head {

class PicoFlash final : public Flash {
 public:
  const uint8_t* data() const override;
  void erase(std::size_t sector) override;
  void write(std::size_t page, const uint8_t* bytes) override;
};

}  // namespace head
