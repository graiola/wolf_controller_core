/*
 * SPDX-License-Identifier: MIT
 */

#ifndef WOLF_CONTROLLER_CORE_CONTACT_CONFIRMATION_H
#define WOLF_CONTROLLER_CORE_CONTACT_CONFIRMATION_H

#include <cmath>

namespace wolf_controller
{

class ContactConfirmation
{
public:
  bool update(double normal_force, double threshold, double period, bool unloading = false)
  {
    if (!std::isfinite(normal_force) || !std::isfinite(threshold) || threshold <= 0.0 ||
        !std::isfinite(period) || period <= 0.0 || period > 0.02) {
      reset();
      return false;
    }

    // Keep a lightly loaded planted foot confirmed as the other legs take
    // weight. Use a narrower hysteresis band during swing unloading.
    const double release_ratio = unloading ? 0.80 : 0.40;
    constexpr double acquisition_ratio = 1.10;
    const double limit = threshold * (confirmed_ ? release_ratio : acquisition_ratio);
    if (normal_force < limit) {
      reset();
    } else if (!confirmed_) {
      confirmed_time_ += period;
      confirmed_ = confirmed_time_ >= 0.005;
    }
    return confirmed_;
  }

  void reset()
  {
    confirmed_time_ = 0.0;
    confirmed_ = false;
  }

private:
  double confirmed_time_{0.0};
  bool confirmed_{false};
};

}

#endif
