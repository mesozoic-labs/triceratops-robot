// From what the chips report to volts, amps and degrees. No hardware in here, so that a PC can test it.
#pragma once

#include <cmath>
#include <cstdint>

#include "trike/robot_config.hpp"

namespace trike::teensy {

// The analog inputs measure against the Teensy's own 3.3 V, and so do the thermistors and the current sensor, which it
// feeds. `share` is the voltage at the pin divided by that supply. The supply is right to about 1 % (maker), and so is
// the bus voltage.
inline constexpr float kSupply = 3.3F;  // V

inline float bus_volts(float share) { return share * kSupply * config::kBusDivider; }

// Positive toward the drives. NaN near the ends of the range, which the sensor cannot reach: it is not there, and the
// pin is tied to 0 V as on the motor rig, or a wire is broken.
inline float bus_amps(float share) {
  if (!(share > 0.04F && share < 0.96F)) return NAN;
  return (share * kSupply - config::kCurrentZero) / config::kCurrentScale;
}

// A thermistor from the pin to 0 V with a resistor from the pin to 3.3 V. NaN if a wire is broken or shorted.
inline float thermistor_celsius(float share) {
  if (!(share > 0.02F && share < 0.98F)) return NAN;  // outside -40 to +140 degrees
  const float ratio = config::kThermistorPullUp * share / (1.0F - share) / config::kThermistorR25;
  return 1.0F / (1.0F / 298.15F + std::log(ratio) / config::kThermistorBeta) - 273.15F;
}

// The load-cell amplifier, an ADS1220 at a gain of 128 that measures against the voltage which also feeds the load
// cell, so a drifting supply changes nothing. NaN at the ends of the range, about 7.8 mV/V: overloaded or not there.
inline constexpr float kCellGain = 128.0F;
inline float cell_millivolts_per_volt(int32_t code) {
  constexpr int32_t kEnd = 1 << 23;
  if (code >= kEnd - 1 || code <= -kEnd) return NAN;
  return static_cast<float>(code) / (static_cast<float>(kEnd) * kCellGain) * 1000.0F;
}

// Three bytes, most significant first, as the ADS1220 sends them.
inline int32_t cell_code(uint8_t high, uint8_t middle, uint8_t low) {
  const uint32_t raw =
      static_cast<uint32_t>(high) << 24 | static_cast<uint32_t>(middle) << 16 | static_cast<uint32_t>(low) << 8;
  return static_cast<int32_t>(raw) / 256;  // keeps the sign
}

}  // namespace trike::teensy
