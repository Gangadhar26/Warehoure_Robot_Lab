# Decision Test Plan & Verification Guide

This document defines how the warehouse robot controller is verified across **three layers**:
1. **Automated host verification** (`tests/verify_project.py` and `tests/test_decision_logic.cpp`)
2. **On-device Arduino self-tests** (typing `T` in the Wokwi Serial Monitor)
3. **Interactive Wokwi simulation tests** (toggling switches and adjusting HC-SR04 distance)

---

## 1. Decision Test Matrix

| ID | Scenario | Left Switch | Right Switch | Distance (cm) | Expected State | Left LED | Right LED |
|---|---|---|---|---|---|---|---|
| TC-01 | Centered on route, path clear | `ON` (1) | `ON` (1) | `100.0` | `STATE_FORWARD` | **ON** | **ON** |
| TC-02 | Drifted right (only left on route) | `ON` (1) | `OFF` (0) | `100.0` | `STATE_CORRECT_LEFT` | **OFF** | **ON** |
| TC-03 | Drifted left (only right on route) | `OFF` (0) | `ON` (1) | `100.0` | `STATE_CORRECT_RIGHT` | **ON** | **OFF** |
| TC-04 | Off route (no line detected) | `OFF` (0) | `OFF` (0) | `100.0` | `STATE_OFF_ROUTE_STOP` | **OFF** | **OFF** |
| TC-05 | Obstacle on straight route | `ON` (1) | `ON` (1) | `15.0` | `STATE_OBSTACLE_STOP` | **OFF** | **OFF** |
| TC-06 | Obstacle overrides right-turn fix | `OFF` (0) | `ON` (1) | `10.0` | `STATE_OBSTACLE_STOP` | **OFF** | **OFF** |
| TC-07 | Obstacle overrides left-turn fix | `ON` (1) | `OFF` (0) | `10.0` | `STATE_OBSTACLE_STOP` | **OFF** | **OFF** |
| TC-08 | Exact stop boundary | `ON` (1) | `ON` (1) | `20.0` | `STATE_OBSTACLE_STOP` | **OFF** | **OFF** |
| TC-09 | Just past stop boundary | `ON` (1) | `ON` (1) | `20.1` | `STATE_FORWARD` | **ON** | **ON** |
| TC-10 | Minimum sensor distance | `ON` (1) | `ON` (1) | `2.0` | `STATE_OBSTACLE_STOP` | **OFF** | **OFF** |
| TC-11 | Maximum sensor distance | `ON` (1) | `ON` (1) | `400.0` | `STATE_FORWARD` | **ON** | **ON** |
| TC-12 | Ultrasonic echo timeout / fault | `ON` (1) | `ON` (1) | `-1.0` | `STATE_SENSOR_FAULT` | **OFF** | **OFF** |

---

## 2. Running Automated Tests

### A. Host Python Verification Suite
Checks `diagram.json` validity, pin matching with `robot_controller.h`, sketch structure, and all 12+ decision cases:
```powershell
python tests/verify_project.py
```

### B. Built-in Wokwi Arduino Self-Test
1. Start the simulation in Wokwi.
2. Open the **Serial Monitor** panel.
3. Type `T` and press Enter.
4. Confirm the output prints `[PASS]` for all 14 checks (`12` decision cases + `2` ultrasonic conversion checks) and ends with `Result: 14/14 tests passed.`.

### C. Standalone C++ Unit Tests (Optional Local `g++`)
```bash
g++ -std=c++11 -Wall -Wextra -Werror tests/test_decision_logic.cpp -o test_decision_logic
./test_decision_logic
```

---

## 3. Interactive Wokwi Walkthrough Checklist

1. **Startup state**: Both slide switches start ON (`1`), HC-SR04 starts at `100 cm` → both green LEDs glow (`FORWARD`).
2. **Simulate drifting right**: Click the **right** slide switch (`sw_right`) to flip it left (`OFF`). Only the **right** green LED stays ON (`TURN LEFT (CORRECT DRIFT)`).
3. **Simulate drifting left**: Flip `sw_right` back ON, and flip `sw_left` OFF. Only the **left** green LED stays ON (`TURN RIGHT (CORRECT DRIFT)`).
4. **Simulate losing the route**: Flip both switches OFF. Both LEDs turn OFF (`STOP (OFF ROUTE)`).
5. **Simulate an obstacle**: Flip both switches ON, click the HC-SR04 sensor, and drag the distance slider to `15 cm`. Both LEDs turn OFF immediately (`STOP (OBSTACLE)`).
6. **Simulate obstacle clearing**: Drag the HC-SR04 distance slider back above `20 cm` (e.g. `50 cm`). Both LEDs immediately turn back ON (`FORWARD`).
