
/*
============================================================
 APCC CALIBRATED CHASSIS V5
 Arduino Mega 2560

 TEST 1: CLOCKWISE 90 DEGREE
 R = ARM
 A5 OBSTACLE = START TURN
 S = STOP AND SAVE

 TEST 2: COUNTERCLOCKWISE 90 DEGREE
 E = ARM
 A5 OBSTACLE = START TURN
 D = STOP AND SAVE

 TEST 3: STRAIGHT (configured distance)
 F = START
 G = STOP AND SAVE

 L = LIVE ENCODER COUNTS
 X = EMERGENCY STOP

============================================================

 CONFIRMED HARDWARE

 RIGHT MOTOR M1:
 RPWM D6
 LPWM D7
 R_EN D4
 L_EN D5
 ENCODER A D2
 ENCODER B D3
 INVERSION TRUE

 LEFT MOTOR M2:
 RPWM D8
 LPWM D9
 R_EN D10
 L_EN D11
 ENCODER A D20
 ENCODER B D12
 INVERSION FALSE

 FRONT OBSTACLE SENSOR A5
 OBSTACLE ACTIVE LOW

============================================================

 CALIBRATION SETTINGS

 CLOCKWISE:       50 / 50
 COUNTERCLOCKWISE:50 / 50
 STRAIGHT RIGHT:  49
 STRAIGHT LEFT:   50

 STRAIGHT DISTANCE: 3000 mm

============================================================
*/

// ============================================================
// 1. MOTOR PINS
// ============================================================

#define RIGHT_RPWM 6
#define RIGHT_LPWM 7
#define RIGHT_REN 4
#define RIGHT_LEN 5

#define LEFT_RPWM 8
#define LEFT_LPWM 9
#define LEFT_REN 10
#define LEFT_LEN 11

const bool RIGHT_INVERT = true;
const bool LEFT_INVERT = false;

// ============================================================
// 2. ENCODER PINS
// ============================================================

#define RIGHT_ENC_A 2
#define RIGHT_ENC_B 3

#define LEFT_ENC_A 20
#define LEFT_ENC_B 12

volatile unsigned long rightPulses = 0;
volatile unsigned long leftPulses = 0;
// Signed wheel counts: positive means robot-forward for either wheel.
// The forward bench runs gave raw (A == B ? +1 : -1) signs R-, L+.
volatile long rightTravel = 0;
volatile long leftTravel = 0;

// ============================================================
// 3. FRONT OBSTACLE SENSOR
// ============================================================

#define FRONT_SENSOR A5

const byte OBSTACLE_LEVEL = LOW;
const unsigned long OBSTACLE_CONFIRM_MS = 100;

// ============================================================
// 4. MOTOR PWM SETTINGS
// ============================================================

// Turning settings
const int CLOCKWISE_RIGHT_PWM = 50;
const int CLOCKWISE_LEFT_PWM = 50;

const int COUNTERCLOCKWISE_RIGHT_PWM = 50;
const int COUNTERCLOCKWISE_LEFT_PWM = 50;

// Straight-line correction experiment
const int STRAIGHT_RIGHT_PWM = 253;
const int STRAIGHT_LEFT_PWM = 253;
const bool USE_STRAIGHT_ENCODER_TRIM = true;
const unsigned long STRAIGHT_TRIM_MS = 250;
const int MAX_STRAIGHT_TRIM_PWM = 2;
const int COUNTS_PER_TRIM_STEP = 8;
unsigned long lastStraightTrimMs;
int straightTrim;

const int MAX_PWM = 255;

const float STRAIGHT_DISTANCE_MM = 3000.0;

// ============================================================
// 5. PREVIOUS CHASSIS CALIBRATION REFERENCES
// ============================================================

const unsigned long PREVIOUS_CW_RIGHT = 361;
const unsigned long PREVIOUS_CW_LEFT = 428;

const unsigned long PREVIOUS_CCW_RIGHT = 375;
const unsigned long PREVIOUS_CCW_LEFT = 436;

const unsigned long PREVIOUS_STRAIGHT_RIGHT = 1498;
const unsigned long PREVIOUS_STRAIGHT_LEFT = 1724;

// ============================================================
// 6. STATES
// ============================================================

enum CalibrationState {

  IDLE,

  WAIT_CLOCKWISE_OBSTACLE,
  RUN_CLOCKWISE,

  READY_COUNTERCLOCKWISE,
  WAIT_COUNTERCLOCKWISE_OBSTACLE,
  RUN_COUNTERCLOCKWISE,

  READY_STRAIGHT,
  RUN_STRAIGHT,

  COMPLETE,
  ABORTED
};

CalibrationState state = IDLE;

// ============================================================
// 7. TIMING
// ============================================================

unsigned long obstacleTimer = 0;
unsigned long lastObstacleCheck = 0;

unsigned long movementStart = 0;
unsigned long movementEnd = 0;

// ============================================================
// 8. RESULTS
// ============================================================

struct CalibrationResult {

  unsigned long right;
  unsigned long left;
  unsigned long duration;
  bool valid;
  long signedRight;
  long signedLeft;

};

void saveResult(CalibrationResult &result);
void printResult(const char *name, CalibrationResult &result);

CalibrationResult clockwise = {};
CalibrationResult counterclockwise = {};
CalibrationResult straight = {};

// ============================================================
// 9. ENCODER INTERRUPTS
// ============================================================

void rightISR() {
  rightPulses++;
  rightTravel += digitalRead(RIGHT_ENC_A) == digitalRead(RIGHT_ENC_B) ? -1 : 1;
}

void leftISR() {
  leftPulses++;
  leftTravel += digitalRead(LEFT_ENC_A) == digitalRead(LEFT_ENC_B) ? 1 : -1;
}

// ============================================================
// 10. READ ENCODERS
// ============================================================

void readEncoders(
  unsigned long &right,
  unsigned long &left
) {

  noInterrupts();

  right = rightPulses;
  left = leftPulses;

  interrupts();
}

// ============================================================
// 11. RESET ENCODERS
// ============================================================

void resetEncoders() {

  noInterrupts();

  rightPulses = 0;
  leftPulses = 0;
  rightTravel = 0;
  leftTravel = 0;

  interrupts();
}

// ============================================================
// 12. MOTOR STOP
// ============================================================

void stopMotors() {

  analogWrite(RIGHT_RPWM, 0);
  analogWrite(RIGHT_LPWM, 0);

  analogWrite(LEFT_RPWM, 0);
  analogWrite(LEFT_LPWM, 0);
}

// ============================================================
// 13. INDIVIDUAL MOTOR CONTROL
// ============================================================

void motorWrite(
  int rpwm,
  int lpwm,
  int command,
  bool inverted
) {

  command = constrain(command, -MAX_PWM, MAX_PWM);

  if (inverted) {
    command = -command;
  }

  if (command > 0) {

    analogWrite(rpwm, command);
    analogWrite(lpwm, 0);

  }

  else if (command < 0) {

    analogWrite(rpwm, 0);
    analogWrite(lpwm, -command);

  }

  else {

    analogWrite(rpwm, 0);
    analogWrite(lpwm, 0);

  }
}

// ============================================================
// 14. DRIVE BOTH MOTORS
// ============================================================

void drive(int rightCommand, int leftCommand) {

  motorWrite(
    RIGHT_RPWM,
    RIGHT_LPWM,
    rightCommand,
    RIGHT_INVERT
  );

  motorWrite(
    LEFT_RPWM,
    LEFT_LPWM,
    leftCommand,
    LEFT_INVERT
  );
}

// ============================================================
// 15. CLOCKWISE TURN
// ============================================================

void moveClockwise() {

  drive(
    -CLOCKWISE_RIGHT_PWM,
    CLOCKWISE_LEFT_PWM
  );
}

// ============================================================
// 16. COUNTERCLOCKWISE TURN
// ============================================================

void moveCounterClockwise() {

  drive(
    COUNTERCLOCKWISE_RIGHT_PWM,
    -COUNTERCLOCKWISE_LEFT_PWM
  );
}

// ============================================================
// 17. STRAIGHT MOVEMENT WITH PWM CORRECTION
// ============================================================

void moveStraight() {
  unsigned long now = millis();
  if (USE_STRAIGHT_ENCODER_TRIM && now - lastStraightTrimMs >= STRAIGHT_TRIM_MS) {
    lastStraightTrimMs = now;
    // Both travel counters start at zero for this run; forward is positive.
    noInterrupts();
    long lead = rightTravel - leftTravel;
    interrupts();
    straightTrim = constrain(lead / COUNTS_PER_TRIM_STEP,
                             -(long)MAX_STRAIGHT_TRIM_PWM, (long)MAX_STRAIGHT_TRIM_PWM);
  }
  drive(STRAIGHT_RIGHT_PWM - straightTrim, STRAIGHT_LEFT_PWM + straightTrim);
}

// ============================================================
// 18. BEGIN MOVEMENT
// ============================================================

void beginMovement() {

  stopMotors();

  resetEncoders();

  movementStart = millis();
  movementEnd = 0;
}

// ============================================================
// 19. SAVE RESULTS
// ============================================================

void saveResult(CalibrationResult &result) {

  stopMotors();

  movementEnd = millis();

  noInterrupts();
  result.right = rightPulses;
  result.left = leftPulses;
  result.signedRight = rightTravel;
  result.signedLeft = leftTravel;
  interrupts();

  result.duration = movementEnd - movementStart;

  result.valid = true;
}

// ============================================================
// 20. LIVE ENCODER COUNTS
// ============================================================

void printLiveCounts() {

  unsigned long r, l;

  readEncoders(r, l);

  Serial.print("RIGHT: ");
  Serial.print(r);

  Serial.print(" | LEFT: ");
  Serial.println(l);
}

// ============================================================
// 21. PRINT RESULT
// ============================================================

void printResult(
  const char *name,
  CalibrationResult &result
) {

  Serial.println();
  Serial.println("----------------------------------------");

  Serial.println(name);

  if (!result.valid) {

    Serial.println("NOT COMPLETED");

    return;
  }

  Serial.print("Right encoder pulses: ");
  Serial.println(result.right);

  Serial.print("Left encoder pulses: ");
  Serial.println(result.left);

  Serial.print("Signed wheel counts (forward positive), R / L: ");
  Serial.print(result.signedRight);
  Serial.print(" / ");
  Serial.println(result.signedLeft);
  Serial.print("Net encoder direction: ");
  bool rightForward = &result != &clockwise;
  bool leftForward = &result != &counterclockwise;
  bool rightMatches = rightForward ? result.signedRight > 0 : result.signedRight < 0;
  bool leftMatches = leftForward ? result.signedLeft > 0 : result.signedLeft < 0;
  Serial.println(rightMatches && leftMatches ? "MATCH" : "CHECK WHEELS AND ENCODERS");

  Serial.print("Duration (ms): ");
  Serial.println(result.duration);

  Serial.println("----------------------------------------");
}

// ============================================================
// 22. FINAL REPORT
// ============================================================

void printFinalReport() {

  Serial.println();
  Serial.println("========================================");
  Serial.println("APCC CALIBRATED CHASSIS V5 REPORT");
  Serial.println("========================================");

  printResult("CLOCKWISE 90 DEGREE", clockwise);

  printResult("COUNTERCLOCKWISE 90 DEGREE", counterclockwise);

  printResult("STRAIGHT", straight);

  Serial.println();
  Serial.println("============== CSV RESULTS ==============");

  Serial.println(
    "TEST,RIGHT_PULSES,LEFT_PULSES,DURATION_MS,RIGHT_SIGNED,LEFT_SIGNED"
  );

  if (clockwise.valid) {

    Serial.print("CLOCKWISE,");
    Serial.print(clockwise.right);
    Serial.print(",");
    Serial.print(clockwise.left);
    Serial.print(",");
    Serial.print(clockwise.duration);
    Serial.print(',');
    Serial.print(clockwise.signedRight);
    Serial.print(',');
    Serial.println(clockwise.signedLeft);
  }

  if (counterclockwise.valid) {

    Serial.print("COUNTERCLOCKWISE,");
    Serial.print(counterclockwise.right);
    Serial.print(",");
    Serial.print(counterclockwise.left);
    Serial.print(",");
    Serial.print(counterclockwise.duration);
    Serial.print(',');
    Serial.print(counterclockwise.signedRight);
    Serial.print(',');
    Serial.println(counterclockwise.signedLeft);
  }

  if (straight.valid) {

    Serial.print("STRAIGHT,");
    Serial.print(straight.right);
    Serial.print(",");
    Serial.print(straight.left);
    Serial.print(",");
    Serial.print(straight.duration);
    Serial.print(',');
    Serial.print(straight.signedRight);
    Serial.print(',');
    Serial.println(straight.signedLeft);

    Serial.println();
    Serial.println("STRAIGHT PULSES PER METER:");

    Serial.print("RIGHT: ");
    Serial.println(
      straight.right * 1000.0 / STRAIGHT_DISTANCE_MM,
      2
    );

    Serial.print("LEFT: ");
    Serial.println(
      straight.left * 1000.0 / STRAIGHT_DISTANCE_MM,
      2
    );
  }

  Serial.println("========================================");
  Serial.println("ALL MOTORS STOPPED");
  Serial.println("========================================");
}

// ============================================================
// 23. OBSTACLE CONFIRMATION
// ============================================================

bool obstacleConfirmed() {

  unsigned long now = millis();

  if (now - lastObstacleCheck < 10) {
    return false;
  }

  lastObstacleCheck = now;

  if (digitalRead(FRONT_SENSOR) == OBSTACLE_LEVEL) {

    if (obstacleTimer == 0) {
      obstacleTimer = now;
    }

    if (now - obstacleTimer >= OBSTACLE_CONFIRM_MS) {

      obstacleTimer = 0;

      return true;
    }

  }

  else {

    obstacleTimer = 0;
  }

  return false;
}

// ============================================================
// 24. EMERGENCY STOP
// ============================================================

void emergencyStopNow() {

  stopMotors();

  // Only the operator endpoint commands certify a measured 90 degrees or 1 m.

  state = ABORTED;

  Serial.println();
  Serial.println("!!! EMERGENCY STOP !!!");

  printFinalReport();
}

// ============================================================
// 25. SERIAL COMMANDS
// ============================================================

void handleSerial() {

  while (Serial.available()) {

    char c = Serial.read();

    // X = EMERGENCY STOP

    if (c == 'X' || c == 'x') {

      emergencyStopNow();

      return;
    }

    // L = LIVE COUNTS

    if (c == 'L' || c == 'l') {

      printLiveCounts();

      continue;
    }

    // R = ARM CLOCKWISE

    if (c == 'R' || c == 'r') {

      if (state == IDLE ||
          state == COMPLETE ||
          state == ABORTED) {

        clockwise = {};
        counterclockwise = {};
        straight = {};

        stopMotors();

        obstacleTimer = 0;

        state = WAIT_CLOCKWISE_OBSTACLE;

        Serial.println();
        Serial.println("CLOCKWISE TEST ARMED");
        Serial.println("PLACE OBJECT IN FRONT OF A5");
        Serial.println("WAITING FOR OBSTACLE...");
      }

      else {

        Serial.println("R NOT VALID IN CURRENT STATE");
      }
    }

    // S = SAVE CLOCKWISE

    else if (c == 'S' || c == 's') {

      if (state == RUN_CLOCKWISE) {

        saveResult(clockwise);

        state = READY_COUNTERCLOCKWISE;

        Serial.println();
        Serial.println("CLOCKWISE CALIBRATION SAVED");

        printResult("CLOCKWISE 90 DEGREE", clockwise);

        Serial.println("SEND E TO ARM COUNTERCLOCKWISE");
      }

      else {

        Serial.println("S NOT VALID IN CURRENT STATE");
      }
    }

    // E = ARM COUNTERCLOCKWISE

    else if (c == 'E' || c == 'e') {

      if (state == READY_COUNTERCLOCKWISE) {

        stopMotors();

        obstacleTimer = 0;

        state = WAIT_COUNTERCLOCKWISE_OBSTACLE;

        Serial.println();
        Serial.println("COUNTERCLOCKWISE TEST ARMED");
        Serial.println("PLACE OBJECT IN FRONT OF A5");
        Serial.println("WAITING FOR OBSTACLE...");
      }

      else {

        Serial.println("E NOT VALID IN CURRENT STATE");
      }
    }

    // D = SAVE COUNTERCLOCKWISE

    else if (c == 'D' || c == 'd') {

      if (state == RUN_COUNTERCLOCKWISE) {

        saveResult(counterclockwise);

        state = READY_STRAIGHT;

        Serial.println();
        Serial.println("COUNTERCLOCKWISE CALIBRATION SAVED");

        printResult(
          "COUNTERCLOCKWISE 90 DEGREE",
          counterclockwise
        );

        Serial.println("SEND F TO START STRAIGHT TEST");
      }

      else {

        Serial.println("D NOT VALID IN CURRENT STATE");
      }
    }

    // F = START STRAIGHT

    else if (c == 'F' || c == 'f') {

      if (state == READY_STRAIGHT) {

        beginMovement();

        straightTrim = 0;
        lastStraightTrimMs = movementStart;
        state = RUN_STRAIGHT;

        Serial.println();
        Serial.println("STRAIGHT TEST STARTED");

        Serial.print("RIGHT PWM: ");
        Serial.println(STRAIGHT_RIGHT_PWM);

        Serial.print("LEFT PWM: ");
        Serial.println(STRAIGHT_LEFT_PWM);

        Serial.print("DISTANCE (mm): ");
        Serial.println(STRAIGHT_DISTANCE_MM, 0);
        Serial.println(USE_STRAIGHT_ENCODER_TRIM ? F("Encoder trim ON") : F("Encoder trim OFF"));
        Serial.println("SEND G AT THE CONFIGURED DISTANCE MARK");

        moveStraight();
      }

      else {

        Serial.println("F NOT VALID IN CURRENT STATE");
      }
    }

    // G = SAVE STRAIGHT

    else if (c == 'G' || c == 'g') {

      if (state == RUN_STRAIGHT) {

        saveResult(straight);

        state = COMPLETE;

        Serial.println();
        Serial.println("STRAIGHT CALIBRATION SAVED");

        printFinalReport();
      }

      else {

        Serial.println("G NOT VALID IN CURRENT STATE");
      }
    }
  }
}

// ============================================================
// 26. SETUP
// ============================================================

void setup() {

  Serial.begin(115200);

  // Motor pins

  pinMode(RIGHT_RPWM, OUTPUT);
  pinMode(RIGHT_LPWM, OUTPUT);

  pinMode(RIGHT_REN, OUTPUT);
  pinMode(RIGHT_LEN, OUTPUT);

  pinMode(LEFT_RPWM, OUTPUT);
  pinMode(LEFT_LPWM, OUTPUT);

  pinMode(LEFT_REN, OUTPUT);
  pinMode(LEFT_LEN, OUTPUT);

  // Enable drivers

  digitalWrite(RIGHT_REN, HIGH);
  digitalWrite(RIGHT_LEN, HIGH);

  digitalWrite(LEFT_REN, HIGH);
  digitalWrite(LEFT_LEN, HIGH);

  stopMotors();

  // Encoder pins

  pinMode(RIGHT_ENC_A, INPUT_PULLUP);
  pinMode(RIGHT_ENC_B, INPUT_PULLUP);

  pinMode(LEFT_ENC_A, INPUT_PULLUP);
  pinMode(LEFT_ENC_B, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(RIGHT_ENC_A),
    rightISR,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(LEFT_ENC_A),
    leftISR,
    CHANGE
  );

  // Front sensor

  pinMode(FRONT_SENSOR, INPUT);

  Serial.println();
  Serial.println("========================================");
  Serial.println("APCC CALIBRATED CHASSIS V5");
  Serial.println("ARDUINO MEGA 2560");
  Serial.println("========================================");

  Serial.println("RIGHT MOTOR: D6 / D7");
  Serial.println("LEFT MOTOR: D8 / D9");

  Serial.println("RIGHT ENCODER: D2 / D3");
  Serial.println("LEFT ENCODER: D20 / D12");

  Serial.println("FRONT OBSTACLE: A5");

  Serial.println("----------------------------------------");

  Serial.println("CLOCKWISE PWM: 50 / 50");
  Serial.println("COUNTERCLOCKWISE PWM: 50 / 50");

  Serial.print("STRAIGHT RIGHT PWM: ");
  Serial.println(STRAIGHT_RIGHT_PWM);
  Serial.print("STRAIGHT LEFT PWM: ");
  Serial.println(STRAIGHT_LEFT_PWM);

  Serial.print("STRAIGHT DISTANCE (mm): ");
  Serial.println(STRAIGHT_DISTANCE_MM, 0);

  Serial.println("----------------------------------------");

  Serial.println("R = CLOCKWISE TEST");
  Serial.println("S = SAVE CLOCKWISE");

  Serial.println("E = COUNTERCLOCKWISE TEST");
  Serial.println("D = SAVE COUNTERCLOCKWISE");

  Serial.println("F = STRAIGHT TEST");
  Serial.println("G = SAVE STRAIGHT");

  Serial.println("L = LIVE ENCODER COUNTS");
  Serial.println("X = EMERGENCY STOP");

  Serial.println("----------------------------------------");
  Serial.println("SYSTEM READY");
}

// ============================================================
// 27. MAIN LOOP
// ============================================================

void loop() {

  handleSerial();

  switch (state) {

    case IDLE:
    case READY_COUNTERCLOCKWISE:
    case READY_STRAIGHT:
    case COMPLETE:
    case ABORTED:

      stopMotors();

      break;

    case WAIT_CLOCKWISE_OBSTACLE:

      stopMotors();

      if (obstacleConfirmed()) {

        Serial.println();
        Serial.println("FRONT OBSTACLE DETECTED");
        Serial.println("CLOCKWISE ROTATION STARTED");

        beginMovement();

        state = RUN_CLOCKWISE;

        moveClockwise();
      }

      break;

    case RUN_CLOCKWISE:

      moveClockwise();

      break;

    case WAIT_COUNTERCLOCKWISE_OBSTACLE:

      stopMotors();

      if (obstacleConfirmed()) {

        Serial.println();
        Serial.println("FRONT OBSTACLE DETECTED");
        Serial.println("COUNTERCLOCKWISE ROTATION STARTED");

        beginMovement();

        state = RUN_COUNTERCLOCKWISE;

        moveCounterClockwise();
      }

      break;

    case RUN_COUNTERCLOCKWISE:

      moveCounterClockwise();

      break;

    case RUN_STRAIGHT:

      moveStraight();

      break;
  }
}
