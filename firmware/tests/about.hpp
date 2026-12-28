// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: Apache-2.0

// The same number, give or take a share of it.
#pragma once

#include <doctest/doctest.h>

namespace test {

// doctest's own Approx adds 1 to the number before it takes the share, so for small numbers it accepts almost anything.
inline doctest::Approx about(double number, double share = 1e-5) {
  return doctest::Approx(number).epsilon(share).scale(0.0);
}

}  // namespace test
