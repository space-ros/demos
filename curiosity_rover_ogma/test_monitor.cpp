// SPDX-License-Identifier: Apache-2.0
// Exercise the generated monitor exactly as the ROS wrapper includes it.
#include <cmath>
#include <cstdio>
#include <initializer_list>

#include "copilot_types.h"
#include "copilot.h"
#include "copilot.c"

double input_signal;
static unsigned violations;

void handlerKeepRoverInCheck()
{
  ++violations;
}

int main()
{
  for (double bound : {-2.5, 2.5}) {
    const double outside = std::nextafter(bound, 2 * bound);
    const double inside = std::nextafter(bound, 0.0);
    const struct { double x; unsigned expected; } samples[] = {
      {inside, 0}, {bound, 0}, {outside, 1}, {outside, 1}, {bound, 0}, {0.0, 0}
    };
    for (const auto & sample : samples) {
      input_signal = sample.x;
      violations = 0;
      step();
      if (violations != sample.expected) {
        std::fprintf(stderr, "x=%a: expected %u violations, got %u\n",
          sample.x, sample.expected, violations);
        return 1;
      }
    }
  }
  return 0;
}
