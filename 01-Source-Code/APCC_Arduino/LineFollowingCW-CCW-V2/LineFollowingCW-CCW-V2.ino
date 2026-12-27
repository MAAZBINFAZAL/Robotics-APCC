/*
========================================================
 APCC - LineFollowingCW-CCW-V2: PID tape following
 Adapted from uploaded main.ino

 ARDUINO MEGA 2560

 SENSOR ORDER (ROBOT VIEW):
 A0 = LEFT
 A1 = LEFT CENTER
 A2 = CENTER
 A3 = RIGHT CENTER
 A4 = RIGHT

 BLACK = LOW
 WHITE = HIGH

 RIGHT MOTOR = MOTOR 1
 LEFT MOTOR  = MOTOR 2

 SERIAL:
 show
 help
 mode run
 mode align
 mode auto
 kp 55
 ki 0
 kd 20
 base 50
 minbase 20
 maxturn 50
 kspeed 0.6

 S = EMERGENCY STOP
========================================================
*/

// Set false for tape following + RFID only. The RFID final-advance stop stays active.
const bool ENABLE_OBSTACLE_AVOIDANCE = true;
const bool ENABLE_RFID = true;

#include <math.h>
#include <LiquidCrystal.h>
#include <SPI.h>
#include <MFRC522.h>

const byte RFID_SS = 53, RFID_RST = 49;
MFRC522 rfid(RFID_SS, RFID_RST);
const float RFID_REVERSE_CM = 20.0f, RFID_ADVANCE_CM = 10.0f;
enum RoutePhase { FOLLOW_TAPE, TAG_REVERSE, TAG_PIVOT, TAG_ADVANCE };
RoutePhase route = FOLLOW_TAPE;
bool tagClockwise;
long tagStartRight, tagStartLeft;
unsigned long tagLegMs;
const byte FRONT_IR_1 = A5, FRONT_IR_2 = A8, TRIG = 46, ECHO = 47;
// 16x2 LCD: RS, E, D4, D5, D6, D7. A9 senses the divider junction.
LiquidCrystal batteryLCD(22, 23, 24, 25, 26, 27);
const byte BATTERY_PIN = A9;
const float BATTERY_ANCHOR_ADC = 13.20f * 1023.0f / (5.0f * (11.40f / 2.62f));
char batteryRows[2][17];
byte batteryCursor = 32;

void beginBatteryMonitor() {
  batteryLCD.begin(16, 2);
  analogReference(DEFAULT);
  analogRead(BATTERY_PIN);
}

void prepareBatteryRows(float adc) {
  if (adc >= 1022.0f) {
    strcpy(batteryRows[0], "A9 out of range");
    strcpy(batteryRows[1], "Check input");
  } else {
    float volts = adc * 11.32f / BATTERY_ANCHOR_ADC * (11.40f / 10.60f);
    float level = constrain(volts * 100.0f / 12.80f, 0.0f, 100.0f);
    unsigned int cv = lround(volts * 100.0f);
    unsigned int pct = lround(level * 100.0f);
    snprintf(batteryRows[0], sizeof(batteryRows[0]), "Battery %u.%02u V", cv / 100U, cv % 100U);
    snprintf(batteryRows[1], sizeof(batteryRows[1]), "V level %u.%02u%%", pct / 100U, pct % 100U);
  }
  for (byte row = 0; row < 2; ++row) {
    byte length = strlen(batteryRows[row]);
    memset(batteryRows[row] + length, ' ', 16 - length);
  }
  batteryCursor = 0;
}

void serviceBatteryMonitor() {
  static unsigned long lastSample;
  static unsigned long sum; // Up to 100 * 1023 ADC counts.
  static byte samples;
  unsigned long now = millis();
  if (now - lastSample >= 4) {
    lastSample = now;
    sum += analogRead(BATTERY_PIN);
    if (++samples == 100) {
      prepareBatteryRows(sum / 100.0f);
      sum = 0;
      samples = 0;
    }
  }
  if (batteryCursor < 32) {
    byte column = batteryCursor % 16, row = batteryCursor / 16;
    if (column == 0) batteryLCD.setCursor(0, row);
    batteryLCD.write((byte)batteryRows[row][column]);
    ++batteryCursor;
  }
}


// =============== SENSOR PINS ===============

#define PI1 A0
#define PI2 A1
#define PI3 A2
#define PI4 A3
#define PI5 A4

// =============== MOTOR PINS ===============

// RIGHT MOTOR - MOTOR 1
#define M1_RPWM 6
#define M1_LPWM 7
#define M1_REN 4
#define M1_LEN 5

// LEFT MOTOR - MOTOR 2
#define M2_RPWM 8
#define M2_LPWM 9
#define M2_REN 10
#define M2_LEN 11

// ENCODERS
#define ENC1 2
#define ENC2 20

// =============== CONFIGURATION ===============

// A0 is robot-left when viewed from behind.
#define SENSOR_LEFT_IS_PI1 true

// Preserve your previously tested motor inversions.
const bool M1_INVERT = true;
const bool M2_INVERT = false;

// Steering sign: change to -1 only if
// physical steering is opposite to the intended correction.
const int STEERING_SIGN = 1;

// =============== PID PARAMETERS ===============

float Kp = 55.0;
float Ki = 0.0;
float Kd = 20.0;
float Kaw = 0.40;

// PWM SETTINGS
// Right / left PWM magnitudes from the ground calibration.
const int STRAIGHT_RIGHT_PWM = 50, STRAIGHT_LEFT_PWM = 50;
const int CW_RIGHT_PWM = 50, CW_LEFT_PWM = 50;
const int CCW_RIGHT_PWM = 50, CCW_LEFT_PWM = 50;
const bool USE_ENCODER_FEEDBACK = true;
int basePWM = STRAIGHT_LEFT_PWM;
int minPWM = 0;
const int maxPWM = 50;
int maxTurn = 50;

// DYNAMIC SPEED
int minBase = 20;
float kSpeed = 0.60;

// ALIGN DEAD BAND
float alignDeadbandE = 0.12;

// TIMING
#define PID_DT_MS 5
#define SERIAL_THROTTLE_MS 100

// DERIVATIVE FILTER
float derFilt = 0.0;
const float DER_ALPHA = 0.25;

// INTEGRAL LIMITS
const float I_MIN = -1000;
const float I_MAX = 1000;

// =============== ENCODER ===============

const byte RIGHT_ENC_B = 3, LEFT_ENC_B = 12;
const float COUNTS_PER_METER = 1844.665f;
const bool USE_ONE_METER_SEARCH_STOP = true;
const float OBSTACLE_CLEARANCE_CM = 20.0f; // After either obstacle edge clears the selected side sensor.
const float TAPE_CROSSING_CM = 5.0f;     // After the center and outer sensors both clear the tape.
const long OBSTACLE_CLEARANCE_COUNTS = lround(OBSTACLE_CLEARANCE_CM * COUNTS_PER_METER / 100.0f);
const long TAPE_CROSSING_COUNTS = lround(TAPE_CROSSING_CM * COUNTS_PER_METER / 100.0f);
const byte BACK_LEFT_OBSTACLE = A6; // Active LOW.
const byte BACK_RIGHT_OBSTACLE = A7; // Active LOW.
enum BypassStage { FOLLOW, TURN_OUT, REVERSE_FIRST, REVERSE_SECOND, CHECK_FRONT, SEARCH_SIDE, CLEAR_SIDE,
                   TURN_ALONG, TURN_TO_TAPE, SEARCH_TAPE, CROSS_TAPE, ALIGN_TAPE };
BypassStage stage = FOLLOW;
bool secondSide = false, sawObstacle = false;
bool seekingCenter = false, sawWhite = false;
bool mirroredBypass = false;

byte sideObstaclePin() {
  return mirroredBypass ? BACK_RIGHT_OBSTACLE : BACK_LEFT_OBSTACLE;
}

byte outerTapeMask() {
  return mirroredBypass ? (1 << 0) : (1 << 4);
}
byte approachWhite = 0, crossedOntoBlack = 0;
long legRight, legLeft;
unsigned long alignmentStart;
volatile long rightCount = 0, leftCount = 0;

void encoder1ISR() {
  rightCount += digitalRead(ENC1) == digitalRead(RIGHT_ENC_B) ? -1 : 1;
}

void encoder2ISR() {
  leftCount += digitalRead(ENC2) == digitalRead(LEFT_ENC_B) ? 1 : -1;
}

void readCounts(long &right, long &left) {
  noInterrupts();
  right = rightCount;
  left = leftCount;
  interrupts();
}

// Balance relative wheel travel over 250 ms. Integrate the nominal PWM ratio
// across the window so deliberate PID steering remains part of the target.
unsigned long balanceStart, balanceLast;
long balanceRight, balanceLeft;
float demandRight, demandLeft;
int previousRight, previousLeft, balanceTrim;
bool balancing = false;

void resetBalance() {
  balancing = false;
  balanceTrim = 0;
}

void balanceWheels(unsigned long now, int &right, int &left) {
  if (!USE_ENCODER_FEEDBACK || right <= 0 || left <= 0) {
    resetBalance();
    return;
  }
  long r, l;
  readCounts(r, l);
  if (!balancing) {
    balanceStart = balanceLast = now;
    balanceRight = r;
    balanceLeft = l;
    demandRight = demandLeft = 0;
    balancing = true;
  }
  unsigned long elapsed = now - balanceLast;
  demandRight += elapsed * float(previousRight) / STRAIGHT_RIGHT_PWM;
  demandLeft += elapsed * float(previousLeft) / STRAIGHT_LEFT_PWM;
  balanceLast = now;
  if (now - balanceStart >= 250) {
    long dr = r - balanceRight, dl = l - balanceLeft;
    float totalDemand = demandRight + demandLeft;
    if (dr > 0 && dl > 0 && totalDemand > 0) {
      float error = (dr + dl) * demandRight / totalDemand - dr;
      balanceTrim = constrain((int)round(0.5f * error), -4, 4);
    } else {
      balanceTrim = 0;
    }
    balanceStart = now;
    balanceRight = r;
    balanceLeft = l;
    demandRight = demandLeft = 0;
  }
  previousRight = right;
  previousLeft = left;
  right = constrain(right + balanceTrim, 0, maxPWM);
  left = constrain(left - balanceTrim, 0, maxPWM);
}

// =============== SENSOR STATE ===============

volatile uint8_t g_sensors = 0;

float lastError = 0;
float integral = 0;
float u_prev = 0;

unsigned long lastPidMs = 0;
unsigned long lastPrintMs = 0;

// =============== MODES ===============

enum Mode {
  MODE_AUTO,
  MODE_ALIGN,
  MODE_RUN
};

Mode forceMode = MODE_AUTO;

// Start in RUN mode
bool runEnabled = true;

bool emergencyStop = false;

// =============== HELPERS ===============

float clamp(float x, float a, float b) {
  return x < a ? a : (x > b ? b : x);
}

int clampi(int x, int a, int b) {
  return x < a ? a : (x > b ? b : x);
}

// =============== SENSOR READING ===============

// Sensors are polled because A0-A4 are not
// external interrupt pins on Arduino Mega.

void updateSensors() {

  uint8_t bits = 0;

  if (digitalRead(PI1) == LOW) bits |= (1 << 0);
  if (digitalRead(PI2) == LOW) bits |= (1 << 1);
  if (digitalRead(PI3) == LOW) bits |= (1 << 2);
  if (digitalRead(PI4) == LOW) bits |= (1 << 3);
  if (digitalRead(PI5) == LOW) bits |= (1 << 4);

  g_sensors = bits;
}

// =============== LINE ERROR ===============

float computeLineError() {

  uint8_t s = g_sensors;

  int b[5] = {
    (s >> 0) & 1,
    (s >> 1) & 1,
    (s >> 2) & 1,
    (s >> 3) & 1,
    (s >> 4) & 1
  };

  int w[5];

  if (SENSOR_LEFT_IS_PI1) {

    int t[5] = {-2, -1, 0, 1, 2};

    for (int i = 0; i < 5; i++) {
      w[i] = t[i];
    }

  } else {

    int t[5] = {2, 1, 0, -1, -2};

    for (int i = 0; i < 5; i++) {
      w[i] = t[i];
    }
  }

  int sumB = b[0] + b[1] + b[2] + b[3] + b[4];

  // Preserve previous direction when line is lost
  if (sumB == 0) {
    return lastError;
  }

  int numerator = 0;

  for (int i = 0; i < 5; i++) {
    numerator += w[i] * b[i];
  }

  return (float)numerator / sumB;
}

// =============== BTS7960 MOTOR CONTROL ===============

void driveHBridge(
  int RPWM,
  int LPWM,
  int pwm
) {

  pwm = clampi(pwm, -maxPWM, maxPWM);

  if (pwm == 0) {

    analogWrite(RPWM, 0);
    analogWrite(LPWM, 0);

    return;
  }

  int magnitude = abs(pwm);

  if (magnitude > 0) {
    magnitude = max(magnitude, minPWM);
  }

  if (pwm > 0) {

    analogWrite(LPWM, 0);
    analogWrite(RPWM, magnitude);

  } else {

    analogWrite(RPWM, 0);
    analogWrite(LPWM, magnitude);

  }
}

// APPLY MOTOR INVERSION
void setMotors(int pwmL, int pwmR) {

  driveHBridge(M1_RPWM, M1_LPWM, M1_INVERT ? -pwmR : pwmR);
  driveHBridge(M2_RPWM, M2_LPWM, M2_INVERT ? -pwmL : pwmL);
}

// STOP
void motorsStop() {

  analogWrite(M1_RPWM, 0);
  analogWrite(M1_LPWM, 0);

  analogWrite(M2_RPWM, 0);
  analogWrite(M2_LPWM, 0);
}

// Future route command. Call startSharpTurn(true) for CW or false for CCW.
bool turning = false, turnCW = false;
long turnStartR, turnStartL;
unsigned long turnStartMs;

void startSharpTurn(bool clockwise) {
  if (emergencyStop || turning) return;
  motorsStop();
  resetBalance();
  readCounts(turnStartR, turnStartL);
  turnCW = clockwise;
  turnStartMs = millis();
  turning = true;
}

void serviceSharpTurn() {
  long r, l;
  readCounts(r, l);
  long progressR = turnCW ? turnStartR - r : r - turnStartR;
  long progressL = turnCW ? l - turnStartL : turnStartL - l;
  bool rightDone = progressR >= (turnCW ? 556 : 540);
  bool leftDone = progressL >= (turnCW ? 543 : 544);
  if ((rightDone && leftDone) || millis() - turnStartMs >= 4000) {
    motorsStop();
    turning = false;
    emergencyStop = (stage == FOLLOW && route != TAG_PIVOT) || !(rightDone && leftDone);
    Serial.println(rightDone && leftDone ? F("Turn complete") : F("Turn timeout"));
    return;
  }
  setMotors(leftDone ? 0 : (turnCW ? CW_LEFT_PWM : -CCW_LEFT_PWM),
            rightDone ? 0 : (turnCW ? -CW_RIGHT_PWM : CCW_RIGHT_PWM));
}

void beginTagLeg() {
  motorsStop();
  resetBalance();
  readCounts(tagStartRight, tagStartLeft);
  tagLegMs = millis();
}

bool readRouteTag(bool checkNow) {
  static unsigned long lastPoll;
  if (!checkNow && millis() - lastPoll < 30) return false;
  lastPoll = millis();
  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) return false;
  const byte right1[] = {0xE1, 0x94, 0xD6, 0x05};
  const byte right2[] = {0x21, 0xE5, 0xD5, 0x05};
  const byte left[] = {0x13, 0x81, 0xD5, 0x05};
  const byte *uid = rfid.uid.uidByte;
  bool cw = rfid.uid.size == 4 && (!memcmp(uid, right1, 4) || !memcmp(uid, right2, 4));
  bool ccw = rfid.uid.size == 4 && !memcmp(uid, left, 4);
  if (cw || ccw) beginTagLeg();
  rfid.PICC_HaltA();
  if (!cw && !ccw) return false;
  route = TAG_REVERSE;
  tagClockwise = cw;
  Serial.println(cw ? F("RFID right: reversing") : F("RFID left: reversing"));
  return true;
}

bool frontBlocked() {
  if (digitalRead(FRONT_IR_1) == LOW || digitalRead(FRONT_IR_2) == LOW) return true;
  static unsigned long lastPing;
  static bool pinged, nearEcho;
  if (pinged && millis() - lastPing < 60) return nearEcho;
  pinged = true;
  lastPing = millis();
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long echo = pulseIn(ECHO, HIGH, 2500UL);
  nearEcho = echo > 0 && echo <= 580UL;
  return nearEcho;
}

void serviceTagRoute() {
  if (route == TAG_PIVOT) {
    serviceSharpTurn();
    if (turning || emergencyStop) return;
    route = TAG_ADVANCE;
    beginTagLeg();
  }
  bool forward = route == TAG_ADVANCE;
  float cm = forward ? RFID_ADVANCE_CM : RFID_REVERSE_CM;
  long target = lround(cm * COUNTS_PER_METER / 100.0f);
  int direction = forward ? 1 : -1;
  long right, left;
  readCounts(right, left);
  bool rightDone = direction * (right - tagStartRight) >= target;
  bool leftDone = direction * (left - tagStartLeft) >= target;
  if (forward && frontBlocked()) {
    Serial.println(F("RFID: front blocked, holding"));
  } else if (rightDone && leftDone) {
    if (!forward) {
      route = TAG_PIVOT;
      startSharpTurn(tagClockwise);
      return;
    }
    Serial.println(F("RFID: route complete, holding"));
  } else if (millis() - tagLegMs >= 2000UL + (unsigned long)(cm * 250.0f)) {
    Serial.println(F("RFID: travel timeout, holding"));
  } else {
    setMotors(leftDone ? 0 : direction * STRAIGHT_LEFT_PWM,
              rightDone ? 0 : direction * STRAIGHT_RIGHT_PWM);
    return;
  }
  motorsStop();
  emergencyStop = true;
}

void startForwardLeg() {
  readCounts(legRight, legLeft);
  resetBalance();
}

void startSideSearch() {
  startForwardLeg();
  sawObstacle = digitalRead(sideObstaclePin()) == LOW;
  stage = SEARCH_SIDE;
  Serial.println(mirroredBypass ? F("Side search: A7") : F("Side search: A6"));
}

// Track the two sensors independently so either one can reach the tape first.
bool bothSensorsCrossedTape(byte blackSensors) {
  const byte crossingSensors = (1 << 2) | outerTapeMask();
  byte white = crossingSensors & ~blackSensors;
  approachWhite |= white;
  crossedOntoBlack |= approachWhite & blackSensors;
  return crossedOntoBlack == crossingSensors && white == crossingSensors;
}

void serviceBypass() {
  if (turning) {
    serviceSharpTurn();
    if (turning || emergencyStop) return;
    if (stage == TURN_OUT) {
      if (frontBlocked()) {
        mirroredBypass = true;
        stage = REVERSE_FIRST;
        Serial.println(F("Front blocked: starting two CCW turns"));
        startSharpTurn(false);
        return;
      }
      startSideSearch();
    } else if (stage == REVERSE_FIRST) {
      stage = REVERSE_SECOND;
      startSharpTurn(false);
      return;
    } else if (stage == REVERSE_SECOND) {
      stage = CHECK_FRONT;
      Serial.println(F("Waiting for clear front sensors"));
    } else if (stage == TURN_ALONG) {
      secondSide = true;
      approachWhite = crossedOntoBlack = 0;
      startSideSearch();
    } else {
      startForwardLeg();
      stage = SEARCH_TAPE;
      approachWhite = crossedOntoBlack = 0;
      Serial.println(mirroredBypass ? F("Crossing tape: A2 and A0") : F("Crossing tape: A2 and A4"));
    }
  }

  if (stage == CHECK_FRONT) {
    if (frontBlocked()) return; // Drivers already stopped.
    startSideSearch();
  }

  if (stage == ALIGN_TAPE) {
    bool black = g_sensors & (seekingCenter ? (1 << 2) : outerTapeMask());
    if (!black) sawWhite = true;
    if (black && sawWhite) {
      if (seekingCenter) {
        motorsStop();
        stage = FOLLOW;
        lastError = computeLineError();
        integral = derFilt = 0;
        lastPidMs = millis();
        Serial.println(F("A2 reacquired: following tape"));
        return;
      }
      seekingCenter = true;
      sawWhite = !(g_sensors & (1 << 2));
      Serial.println(mirroredBypass ? F("A0 reacquired: seeking A2") : F("A4 reacquired: seeking A2"));
    }
    if (millis() - alignmentStart >= 4000) {
      motorsStop();
      emergencyStop = true;
      Serial.println(F("STOP: tape alignment timed out"));
      return;
    }
    if (mirroredBypass) setMotors(-CCW_LEFT_PWM, CCW_RIGHT_PWM);
    else setMotors(CW_LEFT_PWM, -CW_RIGHT_PWM);
    return;
  }

  long right, left;
  readCounts(right, left);
  long travel = ((right - legRight) + (left - legLeft)) / 2;
  bool onSideLeg = stage == SEARCH_SIDE || stage == CLEAR_SIDE;
  if ((stage == SEARCH_TAPE || (secondSide && onSideLeg)) && bothSensorsCrossedTape(g_sensors)) {
    stage = CROSS_TAPE;
    startForwardLeg();
    Serial.println(F("Tape crossed: starting tape advance"));
  } else if (onSideLeg && digitalRead(sideObstaclePin()) == LOW) {
    if (stage == CLEAR_SIDE) {
      // Keep driving. Measure a fresh clearance only after this edge clears.
      stage = SEARCH_SIDE;
      startForwardLeg();
      travel = 0;
      Serial.println(F("Obstacle detected again: waiting for next clear edge"));
    }
    sawObstacle = true;
  } else if (stage == SEARCH_SIDE && sawObstacle) {
    stage = CLEAR_SIDE;
    startForwardLeg();
    Serial.println(F("Obstacle edge cleared: starting clearance"));
  }
  if ((stage == SEARCH_SIDE || stage == SEARCH_TAPE) &&
      USE_ONE_METER_SEARCH_STOP && travel >= COUNTS_PER_METER) {
    motorsStop();
    emergencyStop = true;
    Serial.println(F("STOP: 1 m search limit"));
    return;
  }

  if (stage == CLEAR_SIDE || stage == CROSS_TAPE) {
    // Re-read the origin because an edge can have been detected this cycle.
    travel = ((right - legRight) + (left - legLeft)) / 2;
    const long targetCounts = stage == CLEAR_SIDE ? OBSTACLE_CLEARANCE_COUNTS : TAPE_CROSSING_COUNTS;
    if (travel >= targetCounts) {
      motorsStop();
      resetBalance();
      if (stage == CROSS_TAPE) {
        stage = ALIGN_TAPE;
        seekingCenter = false;
        sawWhite = !(g_sensors & outerTapeMask());
        alignmentStart = millis();
        Serial.println(mirroredBypass ? F("Starting CCW tape alignment") : F("Starting CW tape alignment"));
      } else {
        stage = secondSide ? TURN_TO_TAPE : TURN_ALONG;
        startSharpTurn(mirroredBypass);
      }
      return;
    }
  }
  int pwmR = STRAIGHT_RIGHT_PWM, pwmL = STRAIGHT_LEFT_PWM;
  balanceWheels(millis(), pwmR, pwmL);
  setMotors(pwmL, pwmR);
}

// =============== SERIAL COMMANDS ===============

String readLine = "";

String nextToken(String &s) {

  s.trim();

  if (!s.length()) return "";

  int sp = s.indexOf(' ');

  if (sp < 0) {

    String t = s;
    s = "";

    return t;
  }

  String t = s.substring(0, sp);
  s = s.substring(sp + 1);

  return t;
}

void printParams() {

  Serial.print("Kp=");
  Serial.print(Kp);

  Serial.print(" Ki=");
  Serial.print(Ki);

  Serial.print(" Kd=");
  Serial.print(Kd);

  Serial.print(" BASE=");
  Serial.print(basePWM);

  Serial.print(" MINBASE=");
  Serial.print(minBase);

  Serial.print(" MAXTURN=");
  Serial.print(maxTurn);

  Serial.print(" KSPEED=");
  Serial.println(kSpeed);
}

void printHelp() {

  Serial.println("AVAILABLE COMMANDS:");

  Serial.println("show");
  Serial.println("help");

  Serial.println("mode run");
  Serial.println("mode align");
  Serial.println("mode auto");

  Serial.println("kp 55");
  Serial.println("ki 0");
  Serial.println("kd 20");

  Serial.println("base 50");
  Serial.println("minbase 20");
  Serial.println("maxturn 50");

  Serial.println("kspeed 0.6");

  Serial.println("S = EMERGENCY STOP");
  Serial.println("Manual only: turn cw / turn ccw. Send mode run to resume.");
}

void handleSerial() {

  while (Serial.available()) {

    char ch = Serial.read();

    if (ch == 'S') {

      emergencyStop = true;
      turning = false;
      readLine = "";
      resetBalance();
      motorsStop();

      Serial.println("EMERGENCY STOP");

      continue;
    }

    if (ch == '\r') continue;

    if (ch == '\n') {

      String cmd = readLine;
      readLine = "";

      cmd.trim();

      if (!cmd.length()) continue;

      String s = cmd;
      String op = nextToken(s);

      op.toLowerCase();

      if (op == "s") {
        turning = false;
        emergencyStop = true;
        motorsStop();
        resetBalance();
      } else if (op == "turn") {
        String direction = nextToken(s);
        if (stage == FOLLOW && route == FOLLOW_TAPE && (direction == "cw" || direction == "ccw")) startSharpTurn(direction == "cw");
      } else if (op == "show") {
        printParams();
      }

      else if (op == "help" || op == "h") {
        printHelp();
      }

      else if (op == "mode") {

        String m = nextToken(s);
        m.toLowerCase();

        if (m == "run") {
          if (emergencyStop) {
            route = FOLLOW_TAPE;
            stage = FOLLOW;
          }
          forceMode = MODE_RUN;
          emergencyStop = false;
        }

        else if (m == "align") {
          forceMode = MODE_ALIGN;
        }

        else {
          forceMode = MODE_AUTO;
        }

        resetBalance();
        integral = 0;
        derFilt = 0;
        lastError = 0;
        lastPidMs = millis();

        Serial.print("MODE: ");
        Serial.println(m);
      }

      else if (op == "kp") {
        Kp = s.toFloat();
        integral = 0;
        printParams();
      }

      else if (op == "ki") {
        Ki = s.toFloat();
        integral = 0;
        printParams();
      }

      else if (op == "kd") {
        Kd = s.toFloat();
        printParams();
      }

      else if (op == "base") {
        basePWM = clampi(s.toInt(), 0, maxPWM);
        printParams();
      }

      else if (op == "minbase") {
        minBase = clampi(s.toInt(), 0, basePWM);
        printParams();
      }

      else if (op == "maxturn") {
        maxTurn = clampi(s.toInt(), 0, maxPWM);
        printParams();
      }

      else if (op == "kspeed") {
        kSpeed = clamp(s.toFloat(), 0, 1);
        printParams();
      }

      else {
        Serial.println("UNKNOWN COMMAND - type help");
      }
    }

    else {

      readLine += ch;

      if (readLine.length() > 100) {
        readLine = "";
      }
    }
  }
}

// =============== SETUP ===============

void setup() {

  Serial.begin(115200);
  beginBatteryMonitor();
  if (ENABLE_RFID) {
    SPI.begin();
    rfid.PCD_Init();
  }
  if (ENABLE_OBSTACLE_AVOIDANCE) {
    pinMode(BACK_LEFT_OBSTACLE, INPUT);
    pinMode(BACK_RIGHT_OBSTACLE, INPUT);
  }
  pinMode(FRONT_IR_1, INPUT_PULLUP);
  pinMode(FRONT_IR_2, INPUT_PULLUP);
  pinMode(TRIG, OUTPUT);
  digitalWrite(TRIG, LOW);
  pinMode(ECHO, INPUT);
  // Sensor inputs
  pinMode(PI1, INPUT);
  pinMode(PI2, INPUT);
  pinMode(PI3, INPUT);
  pinMode(PI4, INPUT);
  pinMode(PI5, INPUT);
  // Motor outputs
  pinMode(M1_RPWM, OUTPUT);
  pinMode(M1_LPWM, OUTPUT);

  pinMode(M1_REN, OUTPUT);
  pinMode(M1_LEN, OUTPUT);

  pinMode(M2_RPWM, OUTPUT);
  pinMode(M2_LPWM, OUTPUT);

  pinMode(M2_REN, OUTPUT);
  pinMode(M2_LEN, OUTPUT);

  // Encoder inputs
  pinMode(ENC1, INPUT_PULLUP);
  pinMode(ENC2, INPUT_PULLUP);
  pinMode(RIGHT_ENC_B, INPUT_PULLUP);
  pinMode(LEFT_ENC_B, INPUT_PULLUP);

  // Enable BTS7960 drivers
  digitalWrite(M1_REN, HIGH);
  digitalWrite(M1_LEN, HIGH);

  digitalWrite(M2_REN, HIGH);
  digitalWrite(M2_LEN, HIGH);

  motorsStop();

  attachInterrupt(
    digitalPinToInterrupt(ENC1),
    encoder1ISR,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(ENC2),
    encoder2ISR,
    CHANGE
  );

  updateSensors();

  lastPidMs = millis();
  lastPrintMs = millis();

  Serial.println();
  Serial.println("================================");
  Serial.println(F("APCC LineFollowingCW-CCW-V2"));
  Serial.println("================================");

  Serial.println("A0 = LEFT");
  Serial.println("A1 = LEFT CENTER");
  Serial.println("A2 = CENTER");
  Serial.println("A3 = RIGHT CENTER");
  Serial.println("A4 = RIGHT");

  Serial.println("BLACK = LOW");
  Serial.println("BASE PWM = 50");
  Serial.println("Centered R/L = 50/50; PWM cap = 50");
  Serial.println(USE_ENCODER_FEEDBACK ? F("Encoder trim ON") : F("Encoder trim OFF"));

  Serial.println("DEFAULT MODE = RUN");

  printHelp();

  Serial.println("SYSTEM READY");
}

// =============== MAIN LOOP ===============

void loop() {
  serviceBatteryMonitor();

  handleSerial();

  if (emergencyStop) {
    motorsStop();
    return;
  }

  if (route != FOLLOW_TAPE) {
    serviceTagRoute();
    return;
  }
  updateSensors();
  if (stage != FOLLOW) {
    serviceBypass();
    return;
  }
  if (turning) {
    serviceSharpTurn();
    return;
  }
  bool following = forceMode == MODE_RUN || (forceMode == MODE_AUTO && runEnabled);
  bool obstacle = following && ENABLE_OBSTACLE_AVOIDANCE && frontBlocked();
  if (following && ENABLE_RFID && readRouteTag(obstacle)) return;
  if (obstacle) {
    mirroredBypass = secondSide = false;
    stage = TURN_OUT;
    startSharpTurn(true);
    return;
  }
  unsigned long now = millis();

  if (now - lastPidMs >= PID_DT_MS) {

    const float dt =
      (now - lastPidMs) / 1000.0f;

    lastPidMs = now;

    // Select operating mode
    Mode modeNow = forceMode;

    if (modeNow == MODE_AUTO) {
      modeNow = runEnabled ? MODE_RUN : MODE_ALIGN;
    }

    // Calculate line error
    float e = computeLineError();

    // Derivative
    float rawDer = (e - lastError) / dt;

    derFilt =
      DER_ALPHA * rawDer +
      (1.0 - DER_ALPHA) * derFilt;

    // PID
    float u_pid =
      Kp * e +
      Ki * integral +
      Kd * derFilt;

    u_pid *= STEERING_SIGN;

    float u_sat = clamp(
      u_pid,
      -maxTurn,
      maxTurn
    );

    // Anti-windup
    float I_dot = e + Kaw * (u_sat - u_pid);

    bool saturated = (u_sat != u_pid);

    if (saturated) {

      if (
        (u_sat > 0 && I_dot > 0) ||
        (u_sat < 0 && I_dot < 0)
      ) {
        I_dot = 0;
      }
    }

    integral += I_dot * dt;

    integral = clamp(
      integral,
      I_MIN,
      I_MAX
    );

    // Final steering correction
    float u_cmd =
      (Kp * e + Ki * integral + Kd * derFilt)
      * STEERING_SIGN;

    u_cmd = clamp(
      u_cmd,
      -maxTurn,
      maxTurn
    );

    if (g_sensors != 0 && fabs(e) <= alignDeadbandE) {
      u_cmd = 0;
      integral = derFilt = 0;
    }

    // Dynamic speed
    int baseNow;

    if (modeNow == MODE_RUN) {

      float scale =
        1.0 -
        kSpeed * (fabs(u_cmd) / max(1, maxTurn));

      baseNow = clampi(
        (int)(basePWM * scale),
        minBase,
        basePWM
      );

    } else {

      // ALIGN mode: rotate in place
      baseNow = 0;
    }

    // Differential steering
    // Positive error means tape on robot-right: drive the left wheel faster.
    int pwmL = baseNow + (int)u_cmd;
    int pwmR = (int)round(baseNow * (float)STRAIGHT_RIGHT_PWM / STRAIGHT_LEFT_PWM) - (int)u_cmd;
    if (modeNow == MODE_RUN) {
      pwmR = clampi(pwmR, 0, baseNow);
      pwmL = clampi(pwmL, 0, baseNow);
      balanceWheels(now, pwmR, pwmL);
    } else {
      resetBalance();
    }

    // Center deadband in ALIGN
    if (
      baseNow == 0 &&
      fabs(e) <= alignDeadbandE
    ) {

      pwmL = 0;
      pwmR = 0;
    }

    // Apply motor commands
    setMotors(pwmL, pwmR);

    lastError = e;

    // Serial telemetry
    if (
      now - lastPrintMs >=
      SERIAL_THROTTLE_MS
    ) {

      lastPrintMs = now;

      Serial.print(
        modeNow == MODE_ALIGN
        ? "ALIGN "
        : "RUN   "
      );

      Serial.print("BITS=");

      Serial.print(g_sensors, BIN);

      Serial.print(" ERROR=");

      Serial.print(e, 2);

      Serial.print(" CORRECTION=");

      Serial.print(u_cmd, 1);

      Serial.print(" BASE=");

      Serial.print(baseNow);

      Serial.print(" LEFT=");

      Serial.print(pwmL);

      Serial.print(" RIGHT=");

      Serial.print(pwmR);
      long r, l;
      readCounts(r, l);
      Serial.print(F(" ENC_R=")); Serial.print(r);
      Serial.print(F(" ENC_L=")); Serial.print(l);
      Serial.print(F(" NET_TRAVEL_M_EST=")); Serial.print((0.5f*r + 0.5f*l) / COUNTS_PER_METER, 3);
      Serial.print(F(" TRIM=")); Serial.println(balanceTrim);
    }
  }
}
