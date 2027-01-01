#include <wolf_controller_core/contact_confirmation.h>

#include <wolf_controller_core/contact_force_frames.h>

#include <cmath>
#include <iostream>
#include <stdexcept>

int main() {
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  pose.translation() << 42.0, -17.0, 0.5;
  const Eigen::Vector3d sensor_force(2.0, 3.0, 40.0);
  if (!wolf_controller::contactForceInWorld(pose, sensor_force).isApprox(sensor_force))
    throw std::runtime_error("Contact translation changed measured force");
  pose.linear() = Eigen::AngleAxisd(std::acos(-1.0) / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d expected(-3.0, 2.0, 40.0);
  for (int tick = 0; tick < 10; ++tick) {
    if (!wolf_controller::contactForceInWorld(pose, sensor_force).isApprox(expected))
      throw std::runtime_error("World force does not match the sensor frame rotation");
  }
  wolf_controller::ContactConfirmation latch;
  if (latch.update(26.0, 25.0, 0.010) || latch.update(29.0, 25.0, 0.002) ||
      !latch.update(29.0, 25.0, 0.003) || !latch.update(12.0, 25.0, 0.001) ||
      latch.update(9.0, 25.0, 0.001)) {
    throw std::runtime_error("Contact confirmation did not apply its entry delay and hysteresis");
  }
  if (latch.update(std::nan(""), 25.0, 0.001) || latch.update(40.0, 25.0, 0.021) ||
      !latch.update(40.0, 25.0, 0.010)) {
    throw std::runtime_error("Contact confirmation accepted invalid or stale input");
  }
  if (!latch.update(21.0, 25.0, 0.001, true) ||
      latch.update(19.0, 25.0, 0.001, true)) {
    throw std::runtime_error("Unloading foot did not apply the narrower hysteresis band");
  }
  latch.reset();
  if (latch.update(26.0, 25.0, 0.010)) {
    throw std::runtime_error("Contact confirmation retained a stale state after reset");
  }
  std::cout << "Contact force frame tests passed\n";
}
