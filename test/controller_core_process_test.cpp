// SPDX-License-Identifier: MIT
#include <wolf_controller_core/controller_core.h>
#include <iostream>
#include <memory>
#include <stdexcept>

int main() {
  try {
    for (int cycle = 0; cycle < 2; ++cycle) {
      auto owner = std::make_unique<wolf_controller::ControllerCore>();
      bool rejected = false;
      try { wolf_controller::ControllerCore concurrent; }
      catch (const std::logic_error&) { rejected = true; }
      if (!rejected) throw std::runtime_error("Concurrent cores could overwrite process-wide configuration");
      owner.reset();
      wolf_controller::ControllerCore replacement;
    }
    std::cout << "PASS: concurrent core rejected and process lease released after destruction\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
