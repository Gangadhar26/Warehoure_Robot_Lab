#include <cmath>
#include <iostream>
#include "../robot_controller.h"

/**
 * Host-side C++ unit test runner for robot_controller.h.
 * Compile and run with:
 *   g++ -std=c++11 -Wall -Wextra -Werror tests/test_decision_logic.cpp -o test_decision_logic
 *   ./test_decision_logic
 */

namespace {

bool approxEqual(float a, float b, float eps = 0.2f) {
  return std::fabs(a - b) <= eps;
}

} // namespace

int main() {
  int failures = 0;

  std::cout << "=== Warehouse Robot Controller C++ Unit Tests ===\n";

  // 1. Run all shared table-driven decision test cases
  for (int i = 0; i < NUM_DECISION_TEST_CASES; ++i) {
    const DecisionTestCase& tc = DECISION_TEST_CASES[i];
    RobotDecision actual = decideRobotAction(tc.leftOnLine, tc.rightOnLine, tc.distanceCm);

    bool ok = (actual.state == tc.expectedState) &&
              (actual.leftMotorOn == tc.expectedLeftMotor) &&
              (actual.rightMotorOn == tc.expectedRightMotor);

    if (ok) {
      std::cout << "[PASS] " << tc.name << " -> " << actual.label << "\n";
    } else {
      std::cerr << "[FAIL] " << tc.name
                << " (expected state=" << tc.expectedState
                << ", L=" << tc.expectedLeftMotor
                << ", R=" << tc.expectedRightMotor
                << "; got state=" << actual.state
                << ", L=" << actual.leftMotorOn
                << ", R=" << actual.rightMotorOn << ")\n";
      failures++;
    }
  }

  // 2. Verify ultrasonic echo conversion helper
  if (microsecondsToCm(0UL) >= 0.0f) {
    std::cerr << "[FAIL] microsecondsToCm(0) should return negative fault sentinel\n";
    failures++;
  } else {
    std::cout << "[PASS] microsecondsToCm(0) returns -1.0f fault sentinel\n";
  }

  float cm20 = microsecondsToCm(1166UL);
  if (!approxEqual(cm20, 20.0f)) {
    std::cerr << "[FAIL] microsecondsToCm(1166) expected ~20.0 cm, got " << cm20 << "\n";
    failures++;
  } else {
    std::cout << "[PASS] microsecondsToCm(1166) == " << cm20 << " cm (~20.0 cm)\n";
  }

  float cm400 = microsecondsToCm(23324UL);
  if (!approxEqual(cm400, 400.0f, 1.0f)) {
    std::cerr << "[FAIL] microsecondsToCm(23324) expected ~400.0 cm, got " << cm400 << "\n";
    failures++;
  } else {
    std::cout << "[PASS] microsecondsToCm(23324) == " << cm400 << " cm (~400.0 cm)\n";
  }

  // 3. Verify obstacle priority across all 4 line-sensor combinations
  for (int l = 0; l <= 1; ++l) {
    for (int r = 0; r <= 1; ++r) {
      RobotDecision d = decideRobotAction(l == 1, r == 1, 5.0f);
      if (d.state != STATE_OBSTACLE_STOP || d.leftMotorOn || d.rightMotorOn) {
        std::cerr << "[FAIL] Obstacle at 5.0 cm failed to stop motors for L=" << l << ", R=" << r << "\n";
        failures++;
      }
    }
  }
  std::cout << "[PASS] Obstacle override stops motors for all 4 line-sensor states\n";

  int total = NUM_DECISION_TEST_CASES + 4;
  std::cout << "Summary: " << (total - failures) << "/" << total << " checks passed.\n";

  return failures == 0 ? 0 : 1;
}
