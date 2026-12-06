# Warehouse Robot Controller (Wokwi Simulation)

A complete Arduino Uno + Wokwi simulation project for a **warehouse package-carrying robot** that follows a marked floor route, corrects drift automatically, and stops immediately when an obstacle blocks its path.

Built around the three goals of the assignment:
1. **Build the controller** — clean, modular Arduino C++ logic (`robot_controller.h` + `sketch.ino`) wired in Wokwi (`diagram.json`).
2. **Test its decisions** — built-in Wokwi Serial Monitor self-test (`T`), host C++ unit tests (`tests/test_decision_logic.cpp`), and automated project/wiring verification (`tests/verify_project.py`).
3. **Teach a beginner how it works** — step-by-step illustrated guide in [`docs/BEGINNER_GUIDE.md`](docs/BEGINNER_GUIDE.md).

---

## Project Structure

```text
.
├── README.md                     # Project overview, wiring, and quickstart
├── diagram.json                  # Wokwi circuit schematic (Arduino Uno + sensors + LEDs)
├── sketch.ino                    # Main Arduino loop, hardware I/O, and Serial self-test runner
├── robot_controller.h            # Pure decision logic, constants, and shared test table
├── docs/
│   ├── BEGINNER_GUIDE.md         # Beginner-friendly walkthrough of how the robot thinks
│   └── TEST_PLAN.md              # Manual Wokwi checklist + automated test documentation
└── tests/
    ├── verify_project.py         # Automated Python check for wiring, pins, and logic
    └── test_decision_logic.cpp   # Standalone C++11 unit test runner
```

---

## Hardware & Wiring (Wokwi Components)

| Robot Subsystem | Wokwi Component | Part ID | Arduino Uno Pin(s) | Behavior |
|---|---|---|---|---|
| **Left Line Sensor** | Slide Switch | `sw_left` | `2` (common `2`), `5V` (`3`), `GND.2` (`1`) | Right (`HIGH`) = on marked route; Left (`LOW`) = off route |
| **Right Line Sensor** | Slide Switch | `sw_right` | `3` (common `2`), `5V` (`3`), `GND.3` (`1`) | Right (`HIGH`) = on marked route; Left (`LOW`) = off route |
| **Left Motor Indicator** | Green LED + 220 Ω Resistor | `led_left`, `r_left` | `5` -> `r_left` -> `led_left:A`, `C` -> `GND.1` | ON (`HIGH`) when left wheel drives forward |
| **Right Motor Indicator** | Green LED + 220 Ω Resistor | `led_right`, `r_right` | `6` -> `r_right` -> `led_right:A`, `C` -> `GND.1` | ON (`HIGH`) when right wheel drives forward |
| **Obstacle Sensor** | HC-SR04 Ultrasonic | `ultrasonic` | `TRIG` -> `9`, `ECHO` -> `10`, `VCC` -> `5V`, `GND` -> `GND.1` | Stops both motors when distance `<= 20.0 cm` |

---

## Decision Table

| Priority | Obstacle Distance | Left Switch | Right Switch | Left LED (Motor) | Right LED (Motor) | Robot Action |
|---|---|---|---|---|---|---|
| 1 (Fault) | `< 0 cm` (Timeout) | Any | Any | **OFF** | **OFF** | `STOP (SENSOR FAULT)` |
| 2 (Safety) | `<= 20.0 cm` | Any | Any | **OFF** | **OFF** | `STOP (OBSTACLE)` |
| 3 (Route) | `> 20.0 cm` | `ON` (1) | `ON` (1) | **ON** | **ON** | `FORWARD` |
| 3 (Route) | `> 20.0 cm` | `ON` (1) | `OFF` (0) | **OFF** | **ON** | `TURN LEFT (CORRECT DRIFT)` |
| 3 (Route) | `> 20.0 cm` | `OFF` (0) | `ON` (1) | **ON** | **OFF** | `TURN RIGHT (CORRECT DRIFT)` |
| 3 (Route) | `> 20.0 cm` | `OFF` (0) | `OFF` (0) | **OFF** | **OFF** | `STOP (OFF ROUTE)` |

---

## Quickstart in Wokwi (Free, No Hardware Needed)

1. Go to [wokwi.com](https://wokwi.com/) and create a new **Arduino Uno** project.
2. Replace `sketch.ino` with the contents of [`sketch.ino`](sketch.ino).
3. Replace `diagram.json` with the contents of [`diagram.json`](diagram.json).
4. Click the **+** (New File) tab in the Wokwi editor, name it `robot_controller.h`, and paste [`robot_controller.h`](robot_controller.h).
5. Click the green **Start Simulation** button.
6. Interact with the simulation:
   - Click either **slide switch** to simulate the robot drifting off the left or right edge of the route.
   - Click the **HC-SR04** sensor and drag its distance slider below `20 cm` to simulate an obstacle blocking the aisle.
   - Open the **Serial Monitor** at the bottom and send **`T`** to run the built-in automated decision test suite directly on the simulated Arduino, or **`H`** for help.

---

## Running in VS Code (PlatformIO + Wokwi Extension)

This repository is preconfigured for VS Code with [platformio.ini](platformio.ini), [wokwi.toml](wokwi.toml), [src/main.cpp](src/main.cpp), and [.vscode/tasks.json](.vscode/tasks.json):

1. Open `c:\Lab` in VS Code and install the recommended extensions from [.vscode/extensions.json](.vscode/extensions.json):
   - **PlatformIO IDE** (`platformio.platformio-ide`)
   - **Wokwi Simulator** (`wokwi.wokwi-vscode`)
   - **Python** (`ms-python.python`)
2. **Run verification tests immediately** (works with Python alone, no Arduino toolchain needed):
   - Press `Ctrl+Shift+P` → **Tasks: Run Test Task** (runs `python tests/verify_project.py`).
3. **Build & run the Wokwi simulation inside VS Code**:
   - Press `Ctrl+Shift+B` (or run `pio run`) to build `.pio/build/uno/firmware.hex` and `.pio/build/uno/firmware.elf`.
   - Press `F1` → **Wokwi: Start Simulator** (requires a free Wokwi VS Code license/sign-in) to simulate `diagram.json` and interact with the switches, HC-SR04 slider, and Serial Monitor (`T` for self-test).

---

## Running Local Verification & Tests

### 1. Python Project & Logic Verification
Verifies `diagram.json` part types, pin validity, wiring consistency against `robot_controller.h`, and all decision truth-table cases:

```powershell
python tests/verify_project.py
```

### 2. Optional C++ Unit Tests (if `g++` is installed)
```bash
g++ -std=c++11 -Wall -Wextra -Werror tests/test_decision_logic.cpp -o test_decision_logic
./test_decision_logic
```

---

## Learn More

- **Beginner Tutorial**: Read [`docs/BEGINNER_GUIDE.md`](docs/BEGINNER_GUIDE.md) for a friendly, visual explanation of how the sensors, steering logic, and code work together.
- **Test Plan**: Read [`docs/TEST_PLAN.md`](docs/TEST_PLAN.md) for every scenario to test and verify.
