// APCC Team B | Arduino Mega 2560 | Encoder-based obstacle avoidance
#include <Arduino.h>
#include <LiquidCrystal.h>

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

// Main adjustment: extra forward travel after either rear-side obstacle edge.
const float OBSTACLE_CLEARANCE_CM = 20.0f;
const bool STOP_AT_DOWN_PATH_LIMIT = true;
const float DOWN_PATH_LIMIT_M = 6.0f;
const byte MAX_BYPASS_RESTARTS = 4; // In addition to the initial bypass.
const float COUNTS_PER_METER = 1844.665f;
const bool USE_ONE_METER_SEARCH_STOP = true;

// Identical active-LOW digital obstacle outputs. Set trip range on each module.
const byte FRONT_1 = A5, FRONT_2 = A8;
const byte REAR_LEFT = A6, REAR_RIGHT = A7;
const byte RIGHT_PWM_POS = 6, RIGHT_PWM_NEG = 7, LEFT_PWM_POS = 8, LEFT_PWM_NEG = 9;
const byte ENABLE_PINS[] = {4, 5, 10, 11};
const byte RIGHT_A = 2, RIGHT_B = 3, LEFT_A = 20, LEFT_B = 12;
const int CRUISE_PWM = 150;
const unsigned int ULTRASONIC_TRIGGER_CM = 30, IMMEDIATE_STOP_CM = 12;
const unsigned long RAMP_STEP_MS = 5; // One PWM unit per step during acceleration or obstacle braking.
unsigned long echoUs, rampTime;
int rampPWM;
const int TURN_PWM = 50;

volatile long rightCount = 0, leftCount = 0;
long originR, originL;
long trimR, trimL;
unsigned long trimTime;
int trim;
bool halted = false;

void rightISR() { rightCount += digitalRead(RIGHT_A) == digitalRead(RIGHT_B) ? -1 : 1; }
void leftISR()  { leftCount += digitalRead(LEFT_A) == digitalRead(LEFT_B) ? 1 : -1; }

void counts(long &r, long &l) {
  noInterrupts();
  r = rightCount;
  l = leftCount;
  interrupts();
}

void bridge(byte pos, byte neg, int pwm) {
  analogWrite(pwm >= 0 ? neg : pos, 0);
  analogWrite(pwm >= 0 ? pos : neg, abs(pwm));
}

void drive(int right, int left) {
  bridge(RIGHT_PWM_POS, RIGHT_PWM_NEG, -right); // Calibrated motor inversions
  bridge(LEFT_PWM_POS, LEFT_PWM_NEG, left);
}

void stopWith(const __FlashStringHelper *reason) {
  drive(0, 0);
  halted = true;
  Serial.println(reason);
}

bool running() {
  serviceBatteryMonitor();
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'S' || c == 's') stopWith(F("Stopped. Reposition and reset to restart."));
  }
  return !halted;
}


void resetTrim() {
  counts(trimR, trimL);
  trimTime = millis();
  trim = 0;
  rampPWM = 0;
  rampTime = millis();
}

void forward(int target, bool braking) {
  if (millis() - trimTime >= 250) {
    long r, l;
    counts(r, l);
    long error = (l - trimL) - (r - trimR);
    trim = constrain(error / 4, -4L, 4L);
    trimR = r;
    trimL = l;
    trimTime = millis();
  }
  unsigned long now = millis();
  unsigned long steps = min((now - rampTime) / RAMP_STEP_MS, 255UL);
  if (steps) {
    rampTime += steps * RAMP_STEP_MS;
    rampPWM = braking ? max(target, rampPWM - (int)steps) : min(target, rampPWM + (int)steps);
  }
  // Honor a falling distance-based limit immediately, even between ramp steps.
  if (!braking) rampPWM = min(rampPWM, target);
  drive(max(0, rampPWM + min(trim, 0)), max(0, rampPWM - max(trim, 0)));
}

void beginLeg() {
  counts(originR, originL);
  resetTrim();
}

long legCounts() {
  long r, l;
  counts(r, l);
  return ((r - originR) + (l - originL)) / 2;
}

bool turn90(bool cw) {
  drive(0, 0);
  long startR, startL;
  counts(startR, startL);
  unsigned long start = millis();
  while (running()) {
    long r, l;
    counts(r, l);
    bool doneR = cw ? startR - r >= 556 : r - startR >= 540;
    bool doneL = cw ? l - startL >= 543 : startL - l >= 544;
    if (doneR && doneL) {
      drive(0, 0);
      return true;
    }
    if (millis() - start >= 4000) {
      stopWith(F("Turn timed out. Reposition and reset."));
      return false;
    }
    drive(doneR ? 0 : (cw ? -TURN_PWM : TURN_PWM),
          doneL ? 0 : (cw ? TURN_PWM : -TURN_PWM));
  }
  return false;
}

enum Phase { CRUISE, RETRACE_X, ACROSS, DOWN_COURSE, RETURN_ACROSS };
Phase phase = CRUISE;
bool bypassRight, seenSide, holding;
byte restarts;
long totalAcross, clearStart;
long retraceTarget; // X in encoder counts, kept separate from the final return target.
long lastPathR, lastPathL;
int64_t pathWheelSum = 0; // Sum before averaging to retain half-count increments.
const unsigned long FRONT_CONFIRM_MS = 60;
const byte ULTRASONIC_TRIG = 46, ULTRASONIC_ECHO = 47;
const unsigned long PING_INTERVAL_MS = 60;

// Refresh at most once per ping interval. Zero duration means no near echo.
bool ultrasonicBlocked() {
  static bool nearObstacle = false;
  static unsigned long lastPing = 0;
  static bool hasPing = false;
  unsigned long now = millis();
  if (!hasPing || now - lastPing >= PING_INTERVAL_MS) {
    hasPing = true;
    lastPing = now;
    digitalWrite(ULTRASONIC_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(ULTRASONIC_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(ULTRASONIC_TRIG, LOW);
    echoUs = pulseIn(ULTRASONIC_ECHO, HIGH, 4000UL);
    nearObstacle = echoUs > 0 && echoUs <= ULTRASONIC_TRIGGER_CM * 58UL;
  }
  return nearObstacle;
}
bool trackingLow[3];
unsigned long lowSince[3];

void startLeg() {
  beginLeg();
  lastPathR = originR;
  lastPathL = originL;
  seenSide = holding = false;
  clearStart = -1;
  trackingLow[0] = trackingLow[1] = trackingLow[2] = false;
}

bool updateDownPath() {
  if (phase != CRUISE && phase != DOWN_COURSE) return true;
  long r, l;
  counts(r, l);
  pathWheelSum += (r - lastPathR) + (l - lastPathL);
  lastPathR = r;
  lastPathL = l;
  if (STOP_AT_DOWN_PATH_LIMIT &&
      pathWheelSum >= (int64_t)ceil(2.0f * DOWN_PATH_LIMIT_M * COUNTS_PER_METER)) {
    stopWith(F("Down-path limit reached. Reset to restart."));
    return false;
  }
  return true;
}

// 0 = clear, 1 = pending, 2 = A5 confirmed, 3 = A8 confirmed, 4 = ultrasonic confirmed.
byte frontStatus() {
  byte status = 0;
  unsigned long now = millis();
  const bool blocked[] = {digitalRead(FRONT_1) == LOW, digitalRead(FRONT_2) == LOW, ultrasonicBlocked()};
  for (byte i = 0; i < 3; ++i) {
    if (!blocked[i]) {
      trackingLow[i] = false;
    } else if (!trackingLow[i]) {
      trackingLow[i] = true;
      lowSince[i] = now;
      status = max(status, (byte)1);
    } else if (now - lowSince[i] >= FRONT_CONFIRM_MS) {
      status = 2 + i;
    } else {
      status = max(status, (byte)1);
    }
  }
  return status;
}

// Observe a fresh heading before accepting the first right route.
bool waitForClearRightRoute() {
  trackingLow[0] = trackingLow[1] = trackingLow[2] = false;
  unsigned long lastPossibleHit = millis();
  while (running()) {
    byte status = frontStatus();
    if (status != 0) lastPossibleHit = millis();
    else if (millis() - lastPossibleHit >= 200) return true;
  }
  return false;
}

bool faceLeftFromRight() {
  return turn90(false) && turn90(false);
}

void startBypass(bool first) {
  if (first) {
    totalAcross = 0;
    restarts = 0;
    if (!turn90(true)) return;
    Serial.println(F("Checking front after CW turn; holding until clear."));
    if (!waitForClearRightRoute()) return;
    bypassRight = true;
  } else {
    ++restarts;
    if (!turn90(bypassRight)) return;
  }
  phase = ACROSS;
  startLeg();
  Serial.println(bypassRight ? F("Across right, watching A6") : F("Across left, watching A7"));
}

// A new clear edge restarts clearance only. The leg origin stays fixed.
bool edgeCleared(long travel) {
  byte side = bypassRight ? REAR_LEFT : REAR_RIGHT;
  if (digitalRead(side) == LOW) {
    seenSide = true;
    clearStart = -1;
  } else if (seenSide && clearStart < 0) {
    clearStart = travel;
  }
  if (USE_ONE_METER_SEARCH_STOP && clearStart < 0 && travel >= COUNTS_PER_METER) {
    stopWith(F("No clear side edge within 1 m. Reposition and reset."));
    return false;
  }
  return clearStart >= 0 &&
         travel - clearStart >= lround(OBSTACLE_CLEARANCE_CM * COUNTS_PER_METER / 100.0f);
}

void setup() {
  Serial.begin(115200);
  beginBatteryMonitor();
  const byte outputs[] = {RIGHT_PWM_POS, RIGHT_PWM_NEG, LEFT_PWM_POS, LEFT_PWM_NEG};
  for (byte p : outputs) pinMode(p, OUTPUT);
  drive(0, 0);
  for (byte p : ENABLE_PINS) {
    pinMode(p, OUTPUT);
    digitalWrite(p, HIGH);
  }
  pinMode(ULTRASONIC_TRIG, OUTPUT);
  digitalWrite(ULTRASONIC_TRIG, LOW);
  pinMode(ULTRASONIC_ECHO, INPUT);
  pinMode(FRONT_1, INPUT_PULLUP);
  pinMode(FRONT_2, INPUT_PULLUP);
  const byte sensors[] = {REAR_LEFT, REAR_RIGHT};
  for (byte p : sensors) pinMode(p, INPUT);
  const byte encoders[] = {RIGHT_A, RIGHT_B, LEFT_A, LEFT_B};
  for (byte p : encoders) pinMode(p, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RIGHT_A), rightISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_A), leftISR, CHANGE);
  resetTrim();
  Serial.println(F("Ready. S stops motion. Checking front sensors."));
  delay(100); // Allow digital modules to settle with motors stopped.
  startLeg();
  Serial.println(F("STRAIGHT"));
}
 
void loop() {
  if (!running() || !updateDownPath()) return;
  // Cross the virtual centerline exactly once. Keep any encoder overshoot
  // beyond X as part of D1. Pivot pulses were excluded by startLeg().
  if (phase == RETRACE_X && legCounts() >= retraceTarget) {
    originR += retraceTarget;
    originL += retraceTarget;
    phase = ACROSS;
    seenSide = digitalRead(REAR_RIGHT) == LOW;
    clearStart = -1;
    Serial.println(F("Original path reached. Measuring left D1 with A7."));
  }
  byte front = frontStatus();
  if (front) {
    bool immediateStop = echoUs > 0 && echoUs <= IMMEDIATE_STOP_CM * 58UL;
    if (phase == CRUISE && rampPWM > TURN_PWM && !immediateStop) {
      forward(TURN_PWM, true);
      return;
    }
    drive(0, 0);
    if (!holding) resetTrim();
    holding = true;
    if (front >= 2 && phase == ACROSS && bypassRight && restarts == 0) {
      retraceTarget = legCounts(); // Includes any extra clearance already traveled.
      Serial.print(F("Case C: retracing X (cm): "));
      Serial.println(retraceTarget * 100.0f / COUNTS_PER_METER);
      if (!faceLeftFromRight()) return;
      bypassRight = false;
      phase = RETRACE_X;
      startLeg();
      return;
    }
    if (front >= 2 && (phase == CRUISE ||
                       (phase == DOWN_COURSE && restarts < MAX_BYPASS_RESTARTS))) {
      Serial.println(front == 2 ? F("BYPASS triggered by A5") : front == 3 ? F("BYPASS triggered by A8") : F("BYPASS triggered by ultrasonic"));
      if (updateDownPath()) startBypass(phase == CRUISE);
    }
    return; // Hold on across/return legs, or when all four restarts are used.
  }
  if (holding) {
    holding = false;
    resetTrim();
  }
  long travel = legCounts();
  if (phase == ACROSS || phase == DOWN_COURSE) {
    if (edgeCleared(travel)) {
      drive(0, 0);
      if (phase == ACROSS) {
        totalAcross += travel; // Includes the actual edge search AND its clearance once.
        Serial.print(F("Return target (cm): "));
        Serial.println(totalAcross * 100.0f / COUNTS_PER_METER);
        phase = DOWN_COURSE;
      } else {
        if (!updateDownPath()) return;
        phase = RETURN_ACROSS;
      }
      if (turn90(!bypassRight)) startLeg();
      return;
    }
    if (halted) return;
  } else if (phase == RETURN_ACROSS && travel >= totalAcross) {
    if (!turn90(bypassRight)) return;
    phase = CRUISE;
    startLeg();
    Serial.println(F("Return complete. STRAIGHT"));
    return;
  }
  int target = TURN_PWM;
  if (phase == CRUISE) {
    target = CRUISE_PWM;
    if (STOP_AT_DOWN_PATH_LIMIT) {
      float remaining = DOWN_PATH_LIMIT_M - pathWheelSum / (2.0f * COUNTS_PER_METER);
      float fraction = constrain(remaining / 0.4f, 0.0f, 1.0f);
      target = min(target, (int)lround(TURN_PWM + fraction * (CRUISE_PWM - TURN_PWM)));
    }
  }
  forward(target, false);
}
