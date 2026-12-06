#include "robot_controller.h"

/**
 * Warehouse Robot Controller (Wokwi / Arduino Uno)
 *
 * Hardware:
 *   - Pin 2:  Left Line Sensor  (Slide Switch -> HIGH when on marked route)
 *   - Pin 3:  Right Line Sensor (Slide Switch -> HIGH when on marked route)
 *   - Pin 5:  Left Motor LED    (ON when left wheel drives forward)
 *   - Pin 6:  Right Motor LED   (ON when right wheel drives forward)
 *   - Pin 9:  HC-SR04 TRIG
 *   - Pin 10: HC-SR04 ECHO
 *
 * Serial Monitor (115200 baud):
 *   - Send 'T' to run the built-in automated decision test suite.
 *   - Send 'H' to print the decision table and sensor help.
 */

static const unsigned long TELEMETRY_INTERVAL_MS = 500UL;
static const unsigned long LOOP_DELAY_MS = 50UL;

static RobotState lastLoggedState = STATE_SENSOR_FAULT;
static bool hasLoggedOnce = false;
static unsigned long lastLogTimeMs = 0UL;

/**
 * Trigger the HC-SR04 ultrasonic sensor and return distance in cm.
 * Returns -1.0f if no echo pulse is received within ULTRASONIC_TIMEOUT_US.
 */
float readUltrasonicDistanceCm() {
  digitalWrite(PIN_ULTRASONIC_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_ULTRASONIC_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_ULTRASONIC_TRIG, LOW);

  unsigned long durationUs = pulseIn(PIN_ULTRASONIC_ECHO, HIGH, ULTRASONIC_TIMEOUT_US);
  return microsecondsToCm(durationUs);
}

/**
 * Drive both motor indicator LEDs according to the controller decision.
 */
void applyMotorOutputs(const RobotDecision& decision) {
  digitalWrite(PIN_LEFT_MOTOR_LED, decision.leftMotorOn ? HIGH : LOW);
  digitalWrite(PIN_RIGHT_MOTOR_LED, decision.rightMotorOn ? HIGH : LOW);
}

/**
 * Print the current sensor inputs and controller decision to Serial.
 */
void logTelemetry(bool leftOnLine, bool rightOnLine, float distanceCm, const RobotDecision& decision) {
  Serial.print(F("Line[L="));
  Serial.print(leftOnLine ? 1 : 0);
  Serial.print(F(",R="));
  Serial.print(rightOnLine ? 1 : 0);
  Serial.print(F("] | Dist="));
  if (distanceCm < 0.0f) {
    Serial.print(F("TIMEOUT"));
  } else {
    Serial.print(distanceCm, 1);
    Serial.print(F("cm"));
  }
  Serial.print(F(" | Motors[L="));
  Serial.print(decision.leftMotorOn ? F("ON") : F("OFF"));
  Serial.print(F(",R="));
  Serial.print(decision.rightMotorOn ? F("ON") : F("OFF"));
  Serial.print(F("] -> "));
  Serial.println(decision.label);
}

/**
 * Execute all unit test cases from robot_controller.h on the live Arduino.
 */
void runSelfTestSuite() {
  Serial.println();
  Serial.println(F("=== Running Warehouse Robot Decision Self-Test ==="));

  int passed = 0;
  for (int i = 0; i < NUM_DECISION_TEST_CASES; ++i) {
    const DecisionTestCase& tc = DECISION_TEST_CASES[i];
    RobotDecision actual = decideRobotAction(tc.leftOnLine, tc.rightOnLine, tc.distanceCm);

    bool ok = (actual.state == tc.expectedState) &&
              (actual.leftMotorOn == tc.expectedLeftMotor) &&
              (actual.rightMotorOn == tc.expectedRightMotor);

    Serial.print(ok ? F("[PASS] ") : F("[FAIL] "));
    Serial.print(tc.name);
    Serial.print(F(" -> "));
    Serial.println(actual.label);

    if (ok) {
      passed++;
    }
  }

  // Also test microsecondsToCm helper
  bool echoTimeoutOk = (microsecondsToCm(0UL) < 0.0f);
  float dist20 = microsecondsToCm(1166UL); // ~20.0 cm
  bool echoCalcOk = (dist20 > 19.5f && dist20 < 20.5f);

  Serial.print(echoTimeoutOk ? F("[PASS] ") : F("[FAIL] "));
  Serial.println(F("Echo timeout (0 us) returns fault (-1.0 cm)"));
  Serial.print(echoCalcOk ? F("[PASS] ") : F("[FAIL] "));
  Serial.println(F("Echo pulse 1166 us converts to ~20.0 cm"));

  int total = NUM_DECISION_TEST_CASES + 2;
  if (echoTimeoutOk) passed++;
  if (echoCalcOk) passed++;

  Serial.print(F("Result: "));
  Serial.print(passed);
  Serial.print(F("/"));
  Serial.print(total);
  Serial.println(F(" tests passed."));
  Serial.println(F("================================================="));
  Serial.println();
}

void printHelp() {
  Serial.println();
  Serial.println(F("=== Warehouse Robot Controller Help ==="));
  Serial.println(F("Switches: ON (right) = Sensor sees route, OFF (left) = Off route"));
  Serial.println(F("HC-SR04 : <= 20.0 cm triggers emergency obstacle stop"));
  Serial.println(F("LEDs    : Left LED = Pin 5, Right LED = Pin 6"));
  Serial.println(F("Commands: 'T' = Run Self-Test Suite, 'H' = Show Help"));
  Serial.println(F("======================================="));
  Serial.println();
}

void handleSerialCommands() {
  while (Serial.available() > 0) {
    char cmd = static_cast<char>(Serial.read());
    if (cmd == 'T' || cmd == 't') {
      runSelfTestSuite();
      hasLoggedOnce = false; // Force fresh telemetry line after test output
    } else if (cmd == 'H' || cmd == 'h') {
      printHelp();
    }
  }
}

void setup() {
  pinMode(PIN_LEFT_SENSOR, INPUT);
  pinMode(PIN_RIGHT_SENSOR, INPUT);
  pinMode(PIN_LEFT_MOTOR_LED, OUTPUT);
  pinMode(PIN_RIGHT_MOTOR_LED, OUTPUT);
  pinMode(PIN_ULTRASONIC_TRIG, OUTPUT);
  pinMode(PIN_ULTRASONIC_ECHO, INPUT);

  digitalWrite(PIN_LEFT_MOTOR_LED, LOW);
  digitalWrite(PIN_RIGHT_MOTOR_LED, LOW);
  digitalWrite(PIN_ULTRASONIC_TRIG, LOW);

  Serial.begin(115200);
  Serial.println(F("Warehouse Robot Controller Ready."));
  Serial.println(F("Send 'T' for Decision Self-Tests or 'H' for Help."));
}

void loop() {
  handleSerialCommands();

  bool leftOnLine = (digitalRead(PIN_LEFT_SENSOR) == HIGH);
  bool rightOnLine = (digitalRead(PIN_RIGHT_SENSOR) == HIGH);
  float distanceCm = readUltrasonicDistanceCm();

  RobotDecision decision = decideRobotAction(leftOnLine, rightOnLine, distanceCm);
  applyMotorOutputs(decision);

  unsigned long now = millis();
  bool stateChanged = (!hasLoggedOnce || decision.state != lastLoggedState);
  if (stateChanged || (now - lastLogTimeMs >= TELEMETRY_INTERVAL_MS)) {
    logTelemetry(leftOnLine, rightOnLine, distanceCm, decision);
    lastLoggedState = decision.state;
    lastLogTimeMs = now;
    hasLoggedOnce = true;
  }

  delay(LOOP_DELAY_MS);
}
