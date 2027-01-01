/* SPDX-License-Identifier: MIT */
#pragma once

#include <algorithm>

namespace wolf_controller {

struct PostureTransitionSample {
  double blend;
  double height;
  double vertical_velocity;
};

// Smooth position, velocity and acceleration at both posture handoffs.
inline PostureTransitionSample samplePostureTransition(double progress, double duration,
                                                       double start_height, double target_height)
{
  const double t = std::clamp(progress, 0.0, 1.0);
  const double blend = t * t * t * (10.0 + t * (-15.0 + 6.0 * t));
  const double remaining = 1.0 - t;
  const double rate = 30.0 * t * t * remaining * remaining / duration;
  const double displacement = target_height - start_height;
  return {blend, start_height + blend * displacement, rate * displacement};
}

}  // namespace wolf_controller
