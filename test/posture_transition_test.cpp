/* SPDX-License-Identifier: MIT */
#include <wolf_controller_core/posture_transition.h>

#include <cmath>
#include <stdexcept>

namespace {

void require(bool condition, const char* message)
{
  if (!condition)
    throw std::runtime_error(message);
}

}  // namespace

int main()
{
  using wolf_controller::samplePostureTransition;
  constexpr double duration = 5.0;
  constexpr double standing = 0.53;
  constexpr double resting = 0.12;
  const auto start = samplePostureTransition(-0.002, duration, standing, resting);
  const auto end = samplePostureTransition(1.002, duration, standing, resting);
  require(start.blend == 0.0 && start.height == standing && start.vertical_velocity == 0.0,
          "Stand-down must start at the current height with zero vertical velocity");
  require(end.blend == 1.0 && std::abs(end.height - resting) < 1e-14 &&
              end.vertical_velocity == 0.0,
          "An overrun in the final ramp sample must not command below the resting height");

  const auto arm_peak = samplePostureTransition(0.5, 2.0 * duration, standing, resting);
  require(std::abs(arm_peak.vertical_velocity) <= (standing - resting) / duration,
          "The longer arm ramp must stay below the legacy linear speed");

  double previous_height = standing;
  constexpr double epsilon = 1e-5;
  for (int step = 1; step <= 100; ++step) {
    const double progress = step / 100.0;
    const auto sample = samplePostureTransition(progress, duration, standing, resting);
    require(sample.height <= previous_height && sample.height + 1e-14 >= resting,
            "The descent must remain between the two semantic heights");
    const auto before = samplePostureTransition(progress - epsilon, duration, standing, resting);
    const auto after = samplePostureTransition(progress + epsilon, duration, standing, resting);
    require(std::abs((after.height - before.height) / (2 * duration * epsilon) -
                     sample.vertical_velocity) < 1e-8,
            "Base velocity must be the derivative of the height reference");
    require(samplePostureTransition(progress, duration, resting, standing).vertical_velocity >= 0.0,
            "Stand-up must not command a downward velocity");
    previous_height = sample.height;
  }
}
