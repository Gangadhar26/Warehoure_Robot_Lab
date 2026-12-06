#ifndef ROBOT_CONTROLLER_H
#define ROBOT_CONTROLLER_H

/**
 * Warehouse Robot Line-Following & Obstacle-Avoidance Controller
 *
 * Pure, hardware-independent decision logic and pin configuration shared
 * between the Arduino/Wokwi sketch and automated test suites.
 */

// ---------------------------------------------------------------------------
// Hardware Pin Mapping (Arduino Uno)
// ---------------------------------------------------------------------------
static const int PIN_LEFT_SENSOR = 2;      // Slide switch 1 (HIGH = on marked route)
static const int PIN_RIGHT_SENSOR = 3;     // Slide switch 2 (HIGH = on marked route)
static const int PIN_LEFT_MOTOR_LED = 5;   // Green LED (HIGH = left motor ON)
static const int PIN_RIGHT_MOTOR_LED = 6;  // Green LED (HIGH = right motor ON)
static const int PIN_ULTRASONIC_TRIG = 9;  // HC-SR04 TRIG pin
static const int PIN_ULTRASONIC_ECHO = 10; // HC-SR04 ECHO pin

// ---------------------------------------------------------------------------
// Controller Tuning Constants
// ---------------------------------------------------------------------------
static const float OBSTACLE_STOP_CM = 20.0f;           // Stop if obstacle <= 20.0 cm
static const unsigned long ULTRASONIC_TIMEOUT_US = 38000UL; // ~6.5 m timeout (covers 400 cm max)
static const float SPEED_OF_SOUND_CM_PER_US = 0.0343f; // ~343 m/s at room temperature

// ---------------------------------------------------------------------------
// Robot States & Decision Output
// ---------------------------------------------------------------------------
enum RobotState {
  STATE_FORWARD = 0,
  STATE_CORRECT_LEFT,
  STATE_CORRECT_RIGHT,
  STATE_OFF_ROUTE_STOP,
  STATE_OBSTACLE_STOP,
  STATE_SENSOR_FAULT
};

struct RobotDecision {
  RobotState state;
  bool leftMotorOn;
  bool rightMotorOn;
  const char* label;
};

/**
 * Convert an HC-SR04 echo pulse duration (in microseconds) to centimeters.
 * Returns -1.0f if echoDurationUs == 0 (timeout or disconnected sensor).
 */
inline float microsecondsToCm(unsigned long echoDurationUs) {
  if (echoDurationUs == 0UL) {
    return -1.0f;
  }
  return (static_cast<float>(echoDurationUs) * SPEED_OF_SOUND_CM_PER_US) * 0.5f;
}

/**
 * Compute the robot's motor commands from sensor inputs.
 *
 * Priority order (safety first):
 *   1. Sensor fault (distanceCm < 0)      -> Both motors OFF
 *   2. Obstacle (distanceCm <= 20.0 cm)   -> Both motors OFF
 *   3. Line following:
 *      - Left=1, Right=1 (centered)       -> Both motors ON  (Forward)
 *      - Left=1, Right=0 (drifted right)  -> Left OFF, Right ON (Turn Left)
 *      - Left=0, Right=1 (drifted left)   -> Left ON, Right OFF (Turn Right)
 *      - Left=0, Right=0 (off route)      -> Both motors OFF (Stop safely)
 */
inline RobotDecision decideRobotAction(bool leftOnLine, bool rightOnLine, float distanceCm) {
  if (distanceCm < 0.0f) {
    RobotDecision d = { STATE_SENSOR_FAULT, false, false, "STOP (SENSOR FAULT)" };
    return d;
  }

  if (distanceCm <= OBSTACLE_STOP_CM) {
    RobotDecision d = { STATE_OBSTACLE_STOP, false, false, "STOP (OBSTACLE)" };
    return d;
  }

  if (leftOnLine && rightOnLine) {
    RobotDecision d = { STATE_FORWARD, true, true, "FORWARD" };
    return d;
  }

  if (leftOnLine && !rightOnLine) {
    RobotDecision d = { STATE_CORRECT_LEFT, false, true, "TURN LEFT (CORRECT DRIFT)" };
    return d;
  }

  if (!leftOnLine && rightOnLine) {
    RobotDecision d = { STATE_CORRECT_RIGHT, true, false, "TURN RIGHT (CORRECT DRIFT)" };
    return d;
  }

  RobotDecision d = { STATE_OFF_ROUTE_STOP, false, false, "STOP (OFF ROUTE)" };
  return d;
}

// ---------------------------------------------------------------------------
// Shared Table-Driven Decision Test Cases
// ---------------------------------------------------------------------------
struct DecisionTestCase {
  const char* name;
  bool leftOnLine;
  bool rightOnLine;
  float distanceCm;
  RobotState expectedState;
  bool expectedLeftMotor;
  bool expectedRightMotor;
};

static const DecisionTestCase DECISION_TEST_CASES[] = {
  { "Centered on route, path clear",       true,  true,  100.0f, STATE_FORWARD,        true,  true  },
  { "Drifted right (only left on line)",   true,  false, 100.0f, STATE_CORRECT_LEFT,   false, true  },
  { "Drifted left (only right on line)",   false, true,  100.0f, STATE_CORRECT_RIGHT,  true,  false },
  { "Off marked route (both off line)",    false, false, 100.0f, STATE_OFF_ROUTE_STOP, false, false },
  { "Obstacle blocks straight path",       true,  true,   15.0f, STATE_OBSTACLE_STOP,  false, false },
  { "Obstacle overrides left drift fix",   false, true,   10.0f, STATE_OBSTACLE_STOP,  false, false },
  { "Obstacle overrides right drift fix",  true,  false,  10.0f, STATE_OBSTACLE_STOP,  false, false },
  { "Exact threshold boundary (20.0 cm)",  true,  true,   20.0f, STATE_OBSTACLE_STOP,  false, false },
  { "Just beyond threshold (20.1 cm)",     true,  true,   20.1f, STATE_FORWARD,        true,  true  },
  { "Minimum HC-SR04 distance (2.0 cm)",   true,  true,    2.0f, STATE_OBSTACLE_STOP,  false, false },
  { "Maximum HC-SR04 distance (400.0 cm)", true,  true,  400.0f, STATE_FORWARD,        true,  true  },
  { "Ultrasonic fault / timeout (-1.0)",   true,  true,   -1.0f, STATE_SENSOR_FAULT,   false, false }
};

static const int NUM_DECISION_TEST_CASES =
  sizeof(DECISION_TEST_CASES) / sizeof(DECISION_TEST_CASES[0]);

#endif // ROBOT_CONTROLLER_H
