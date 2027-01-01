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
  bool update(double normal_force, double threshold, double period)
  {
    if (!std::isfinite(normal_force) || !std::isfinite(threshold) || threshold <= 0.0 ||
        !std::isfinite(period) || period <= 0.0 || period > 0.02) {
      reset();
      return false;
    }

    // Treat unloaded samples promptly. Require a small sustained margin to
    // enter again, so a noisy estimate crossing the boundary cannot rearm it.
    if (normal_force < threshold || (!confirmed_ && normal_force < 1.10 * threshold)) {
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
