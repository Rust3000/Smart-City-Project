
#include <Wire.h>
#include <Zumo32U4.h>

// ==========================================
// HARDWARE
// ==========================================

Zumo32U4Motors motors;
Zumo32U4LineSensors lineSensors;
Zumo32U4ProximitySensors proxSensors;

Zumo32U4ButtonA buttonA;
Zumo32U4ButtonB buttonB;

unsigned int sensorValues[3];

// ==========================================
// SETTINGS
// ==========================================

const uint16_t MAX_SPEED = 180;
const uint16_t TURN_SPEED = 150;

const unsigned long EXPLORATION_TIME = 30000;
const unsigned long CHARGING_TIME = 10000;
const unsigned long TURN_DURATION = 900;

const uint16_t BLACK_THRESHOLD = 700;

// Proximity sensor sensitivity.
// Readings range from 0 to 6.
const uint8_t PROX_THRESHOLD = 6;

// ==========================================
// ROBOT STATES
// ==========================================

enum RobotState {
  WAITING,
  EXPLORING,
  TURNING,
  RETURNING,
  CHARGING
};

RobotState state = WAITING;

// ==========================================
// VARIABLES
// ==========================================

int battery = 100;
int lastError = 0;

unsigned long stateStart = 0;

bool markerCleared = false;

// ==========================================
// MOTOR CONTROL
// ==========================================

void stopRobot() {
  motors.setSpeeds(0, 0);
}

// ==========================================
// OBSTACLE DETECTION
// ==========================================

bool obstacleDetected() {

  proxSensors.read();

  uint8_t leftReading =
    proxSensors.countsFrontWithLeftLeds();

  uint8_t rightReading =
    proxSensors.countsFrontWithRightLeds();

  return (
    leftReading >= PROX_THRESHOLD &&
    rightReading >= PROX_THRESHOLD
  );
}

// ==========================================
// SENSOR CALIBRATION
// ==========================================

void calibrateSensors() {

  for (uint16_t i = 0; i < 120; i++) {

    if (i < 30 || i > 90) {
      motors.setSpeeds(120, -120);
    }
    else {
      motors.setSpeeds(-120, 120);
    }

    lineSensors.calibrate();
  }

  stopRobot();
}

// ==========================================
// LINE FOLLOWING
// ==========================================

void followLine() {

  int position = lineSensors.readLine(sensorValues);

  int error = position - 1000;

  int speedDifference =
    error / 4 + 2 * (error - lastError);

  lastError = error;

  int leftSpeed = MAX_SPEED + speedDifference;
  int rightSpeed = MAX_SPEED - speedDifference;

  leftSpeed = constrain(leftSpeed, 0, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, 0, MAX_SPEED);

  motors.setSpeeds(leftSpeed, rightSpeed);
}

// ==========================================
// HOME MARKER DETECTION
// ==========================================

bool detectHomeMarker() {

  lineSensors.readCalibrated(sensorValues);

  return (
    sensorValues[0] > BLACK_THRESHOLD &&
    sensorValues[1] > BLACK_THRESHOLD &&
    sensorValues[2] > BLACK_THRESHOLD
  );
}

// ==========================================
// BATTERY SIMULATION
// ==========================================

void updateBattery() {

  unsigned long elapsed = millis() - stateStart;

  battery = 100 -
    (80UL * elapsed / EXPLORATION_TIME);

  battery = constrain(battery, 20, 100);

  if (elapsed >= EXPLORATION_TIME) {

    battery = 20;

    stopRobot();

    state = TURNING;
    stateStart = millis();

    markerCleared = false;
  }
}

// ==========================================
// RETURN HOME
// ==========================================

void returnHome() {

  // Leave the starting marker first.
  if (!markerCleared) {

    if (!detectHomeMarker()) {
      markerCleared = true;
    }

    followLine();
    return;
  }

  // Check for the wide black marker.
  if (detectHomeMarker()) {

    stopRobot();

    state = CHARGING;
    stateStart = millis();

    battery = 20;

    return;
  }

  followLine();
}

// ==========================================
// CHARGING
// ==========================================

void updateCharging() {

  stopRobot();

  unsigned long elapsed = millis() - stateStart;

  battery = 20 +
    (80UL * elapsed / CHARGING_TIME);

  battery = constrain(battery, 20, 100);

  if (elapsed >= CHARGING_TIME) {

    battery = 100;

    state = EXPLORING;
    stateStart = millis();

    lastError = 0;
    markerCleared = false;
  }
}

// ==========================================
// SETUP
// ==========================================

void setup() {

  // Three downward-facing line sensors.
  lineSensors.initThreeSensors();

  // Three proximity sensors.
  // Requires the appropriate front-array jumpers.
  proxSensors.initThreeSensors();

  stopRobot();
}

// ==========================================
// MAIN LOOP
// ==========================================

void loop() {

  // ========================================
  // BUTTON B - RESERVED FOR FUTURE FUNCTION
  // ========================================

  if (buttonB.getSingleDebouncedPress()) {
    // Function B will be added later.
  }

  // ========================================
  // OBSTACLE SAFETY CHECK
  // ========================================

  if (state != WAITING && state != CHARGING) {

    if (obstacleDetected()) {

      stopRobot();

      return;
    }
  }

  // ========================================
  // STATE MACHINE
  // ========================================

  switch (state) {

    case WAITING:

      stopRobot();

      if (buttonA.getSingleDebouncedPress()) {

        calibrateSensors();

        battery = 100;
        lastError = 0;

        state = EXPLORING;
        stateStart = millis();
      }

      break;

    case EXPLORING:

      followLine();

      updateBattery();

      break;

    case TURNING:

      motors.setSpeeds(TURN_SPEED, -TURN_SPEED);

      if (millis() - stateStart >= TURN_DURATION) {

        stopRobot();

        state = RETURNING;
        stateStart = millis();

        lastError = 0;
        markerCleared = false;
      }

      break;

    case RETURNING:

      returnHome();

      break;

    case CHARGING:

      updateCharging();

      break;
  }
}
