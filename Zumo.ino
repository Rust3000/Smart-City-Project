
#include <Wire.h>
#include <Zumo32U4.h>

// ==========================================
// HARDWARE
// ==========================================

Zumo32U4Motors motors;
Zumo32U4LineSensors lineSensors;
Zumo32U4ProximitySensors proxSensors;
Zumo32U4Buzzer buzzer;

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
const unsigned long TURN_90_DURATION = 450;

const uint16_t BLACK_THRESHOLD = 700;

// Obstacle detection
const uint8_t PROX_THRESHOLD = 6;
const uint8_t REQUIRED_DETECTIONS = 3;

// ==========================================
// ROBOT STATES
// ==========================================

enum RobotState {
  WAITING,
  EXPLORING,
  TURNING,
  RETURNING,
  CHARGING,

  B_FIND_FIRST_MARKER,
  B_TURN_90,
  B_FOLLOW_NEW_LINE,
  B_FINISHED
};

RobotState state = WAITING;

// ==========================================
// VARIABLES
// ==========================================

int battery = 100;
int lastError = 0;

unsigned long stateStart = 0;

bool markerCleared = false;
bool bMarkerCleared = false;

uint8_t obstacleCount = 0;

bool obstaclePaused = false;
unsigned long obstaclePauseStart = 0;

// ==========================================
// MOTOR CONTROL
// ==========================================

void stopRobot() {
  motors.setSpeeds(0, 0);
}

// ==========================================
// SOUND NOTIFICATIONS
// ==========================================

void beepLowBattery() {
  buzzer.play("!L16 c c c");
}

void beepFullyCharged() {
  buzzer.play("!L8 e");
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

  if (leftReading >= PROX_THRESHOLD &&
      rightReading >= PROX_THRESHOLD) {

    if (obstacleCount < REQUIRED_DETECTIONS) {
      obstacleCount++;
    }

  } else {

    obstacleCount = 0;
  }

  return obstacleCount >= REQUIRED_DETECTIONS;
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

    // Three short beeps at 20%.
    beepLowBattery();

    state = TURNING;
    stateStart = millis();

    markerCleared = false;
  }
}

// ==========================================
// A MISSION: RETURN HOME
// ==========================================

void returnHome() {

  if (!markerCleared) {

    if (!detectHomeMarker()) {
      markerCleared = true;
    }

    followLine();
    return;
  }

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
// A MISSION: CHARGING
// ==========================================

void updateCharging() {

  stopRobot();

  unsigned long elapsed = millis() - stateStart;

  battery = 20 +
    (80UL * elapsed / CHARGING_TIME);

  battery = constrain(battery, 20, 100);

  if (elapsed >= CHARGING_TIME) {

    battery = 100;

    // One longer beep at 100%.
    beepFullyCharged();

    state = EXPLORING;
    stateStart = millis();

    lastError = 0;
    markerCleared = false;
  }
}

// ==========================================
// B MISSION: FIND FIRST MARKER
// ==========================================

void findFirstMarker() {

  if (!bMarkerCleared) {

    if (!detectHomeMarker()) {
      bMarkerCleared = true;
    }

    followLine();
    return;
  }

  if (detectHomeMarker()) {

    stopRobot();

    state = B_TURN_90;
    stateStart = millis();

    lastError = 0;

    return;
  }

  followLine();
}

// ==========================================
// B MISSION: TURN 90 DEGREES LEFT
// ==========================================

void turn90Degrees() {

  motors.setSpeeds(-TURN_SPEED, TURN_SPEED);

  if (millis() - stateStart >= TURN_90_DURATION) {

    stopRobot();

    state = B_FOLLOW_NEW_LINE;
    stateStart = millis();

    lastError = 0;
    bMarkerCleared = false;
  }
}

// ==========================================
// B MISSION: FOLLOW NEW LINE
// ==========================================

void followNewLine() {

  if (!bMarkerCleared) {

    if (!detectHomeMarker()) {
      bMarkerCleared = true;
    }

    followLine();
    return;
  }

  if (detectHomeMarker()) {

    stopRobot();

    state = B_FINISHED;

    return;
  }

  followLine();
}

// ==========================================
// SETUP
// ==========================================

void setup() {

  lineSensors.initThreeSensors();

  proxSensors.initThreeSensors();

  stopRobot();
}

// ==========================================
// MAIN LOOP
// ==========================================

void loop() {

  // ========================================
  // MISSION SELECTION
  // ========================================

  if (state == WAITING) {

    stopRobot();

    if (buttonA.getSingleDebouncedPress()) {

      calibrateSensors();

      battery = 100;
      lastError = 0;
      markerCleared = false;

      obstacleCount = 0;
      obstaclePaused = false;

      state = EXPLORING;
      stateStart = millis();

    }

    else if (buttonB.getSingleDebouncedPress()) {

      calibrateSensors();

      lastError = 0;
      bMarkerCleared = false;

      obstacleCount = 0;
      obstaclePaused = false;

      state = B_FIND_FIRST_MARKER;
      stateStart = millis();

    }

    return;
  }

  // ========================================
  // PERMANENT STOP
  // ========================================

  if (state == B_FINISHED) {

    stopRobot();
    return;
  }

  // ========================================
  // OBSTACLE DETECTION
  // ========================================

  if (state != CHARGING) {

    if (obstacleDetected()) {

      stopRobot();

      if (!obstaclePaused) {
        obstaclePaused = true;
        obstaclePauseStart = millis();
      }

      return;
    }

    if (obstaclePaused) {

      unsigned long pauseDuration =
        millis() - obstaclePauseStart;

      stateStart += pauseDuration;

      obstaclePaused = false;
      obstacleCount = 0;
    }
  }

  // ========================================
  // STATE MACHINE
  // ========================================

  switch (state) {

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

    case B_FIND_FIRST_MARKER:

      findFirstMarker();

      break;

    case B_TURN_90:

      turn90Degrees();

      break;

    case B_FOLLOW_NEW_LINE:

      followNewLine();

      break;

    case WAITING:
    case B_FINISHED:

      stopRobot();

      break;
  }
}
