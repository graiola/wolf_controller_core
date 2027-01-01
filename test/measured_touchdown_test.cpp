#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

#include <wolf_controller_core/wpg/gait_generator.h>

using wolf_controller::Gait;
using wolf_controller::GaitGenerator;

int main()
{
  constexpr double dt = 0.001;
  const std::vector<std::string> feet{"lf_foot", "lh_foot", "rf_foot", "rh_foot"};
  GaitGenerator gait(feet, Gait::TROT);
  gait.requireMeasuredTouchdown(true);
  gait.setSwingFrequency(4.0);
  gait.setStepHeight(0.06);
  gait.setDutyFactor(0.5);

  const auto set_contact = [&](const std::string& foot, bool grounded) {
    gait.setContactState(foot, grounded, Eigen::Vector3d::Zero());
  };
  for (const auto& foot : feet) set_contact(foot, true);
  gait.activateSwing();
  gait.update(dt);

  std::vector<std::string> swing;
  for (const auto& foot : feet) {
    if (gait.isSwinging(foot)) swing.push_back(foot);
  }
  if (swing.size() != 2) return 1;
  for (const auto& foot : swing) set_contact(foot, false);
  for (int step = 0; step < 300; ++step) gait.update(dt);
  for (const auto& foot : swing) {
    if (!gait.isSwinging(foot) || !gait.isTrajectoryFinished(foot)) return 2;
    const auto descent = gait.getReference(foot).translation().z();
    if (!(descent < 0 && descent >= -0.02)) return 3;
  }
  if (gait.hasTouchdownTimeout() || gait.getNumberFeetInSwing() != 2) return 4;

  // A stand-down request cancels any fresh liftoff while the current pair lands.
  gait.deactivateSwing();
  set_contact(swing.front(), true);
  gait.update(dt);
  if (!gait.isTouchDown(swing.front()) || gait.getNumberFeetInSwing() != 1) return 5;
  for (int step = 0; step < 120; ++step) gait.update(dt);
  if (!gait.hasTouchdownTimeout() || gait.getNumberFeetInSwing() != 1) return 6;
  const auto maximum_search = gait.getReference(swing.back()).translation().z();
  for (int step = 0; step < 200; ++step) gait.update(dt);
  if (std::abs(gait.getReference(swing.back()).translation().z() - maximum_search) > 1e-12 ||
      maximum_search < -0.02) return 7;
  gait.reset();
  if (gait.hasTouchdownTimeout() || !gait.areAllFeetInStance()) return 8;
  gait.activateSwing();
  gait.update(dt);
  if (!gait.areAllFeetInStance()) return 9;

  // A stale true estimate left over from stance cannot complete the new swing.
  for (const auto& foot : feet) set_contact(foot, true);
  gait.update(dt);
  for (int step = 0; step < 400; ++step) gait.update(dt);
  if (!gait.hasTouchdownTimeout() || gait.getNumberFeetInSwing() != 2) return 10;
  return 0;
}
