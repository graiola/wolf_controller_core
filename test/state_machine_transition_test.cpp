// SPDX-License-Identifier: MIT
#include <wolf_controller_core/controller_core.h>
#include <wolf_controller_core/state_machine.h>

#include <iostream>
#include <stdexcept>

int main() {
  try {
    wolf_controller::ControllerCore core;
    wolf_controller::StateMachine state(&core);
    state.setCurrentState(wolf_controller::StateMachine::ANOMALY);
    state.setCurrentState(wolf_controller::StateMachine::IDLE);
    if (state.getPreviousState() != wolf_controller::StateMachine::ANOMALY)
      throw std::runtime_error("Fault exit identity missing before redundant IDLE request");
    // Lifecycle activation may reassert the visible state before its pending
    // exit/entry callbacks run. A no-op request must not replace that identity.
    state.setCurrentState(wolf_controller::StateMachine::IDLE);
    if (state.getPreviousState() != wolf_controller::StateMachine::ANOMALY)
      throw std::runtime_error("Redundant IDLE request discarded the pending ANOMALY exit");
    std::cout << "PASS: same-state requests preserve the pending transition\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
