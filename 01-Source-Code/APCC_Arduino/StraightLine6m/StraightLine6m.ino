// APCC Team B | Selectable straight-line tests | Mega 2560
#include <Arduino.h>

const int MAX_PWM = 255;
const int RIGHT_TARGET_PWM = 253, LEFT_TARGET_PWM = 253;
const float MAX_DISTANCE_M = 7.0f;
const float STRAIGHT_TEST_M = 3.0f;
const int STRAIGHT_RIGHT_PWM = 50, STRAIGHT_LEFT_PWM = 50;
const unsigned long START_DELAY_MS = 5000;
const float RAMP_UP_M = 0.2f, RAMP_DOWN_M = 1.0f;
const float COUNTS_PER_METER = 1844.665f;
const int LOW_SPEED_PWM = 50, MAX_TRIM = 2;

const byte RIGHT_PWM_POS = 6, RIGHT_PWM_NEG = 7, LEFT_PWM_POS = 8, LEFT_PWM_NEG = 9;
const byte ENABLE_PINS[] = {4, 5, 10, 11};
const byte RIGHT_A = 2, RIGHT_B = 3, LEFT_A = 20, LEFT_B = 12;
volatile long rightCount, leftCount;
enum State { SELECT_TEST, READY, COUNTDOWN, DRIVING };
State state = SELECT_TEST;
bool speedTest;
unsigned long countdownStart;
float targetDistance;

void showMenu() {
  Serial.println(F("Select a test (encoder trim enabled):"));
  Serial.print(F("1 = straightness, meters: ")); Serial.println(STRAIGHT_TEST_M);
  Serial.print(F("2 = speed, meters: ")); Serial.println(MAX_DISTANCE_M);
}
unsigned long started, trimAt, rightProgressAt, leftProgressAt;
long prevRight, prevLeft;
int trim;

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

void finish(const __FlashStringHelper *message) {
  drive(0, 0);
  state = SELECT_TEST;
  unsigned long elapsed = millis() - started;
  long r, l;
  counts(r,l);
  float meters = (r + l) / (2.0f * COUNTS_PER_METER);
  Serial.println(message);
  Serial.print(F("Elapsed ms: ")); Serial.println(elapsed);
  Serial.print(F("Encoder distance m: ")); Serial.println(meters, 3);
  Serial.print(F("Average m/s: ")); Serial.println(elapsed ? meters * 1000.0f / elapsed : 0, 3);
  showMenu();
}

void setup() {
  Serial.begin(115200);
  const byte outputs[] = {RIGHT_PWM_POS, RIGHT_PWM_NEG, LEFT_PWM_POS, LEFT_PWM_NEG};
  for (byte p : outputs) pinMode(p, OUTPUT);
  drive(0, 0);
  for (byte p : ENABLE_PINS) { pinMode(p, OUTPUT); digitalWrite(p, HIGH); }
  const byte inputs[] = {RIGHT_A, RIGHT_B, LEFT_A, LEFT_B};
  for (byte p : inputs) pinMode(p, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RIGHT_A), rightISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_A), leftISR, CHANGE);
  showMenu();
}

int wheelPWM(int target, float fraction, int correction, unsigned long elapsed) {
  int cap = constrain(MAX_PWM, 0, 255);
  target = constrain(target, 0, cap);
  if (!target) return 0;
  int low = min(speedTest ? LOW_SPEED_PWM : 40, target);
  int demand = lround(low + fraction * (target - low)) + correction;
  int launchLimit = min(elapsed, 255UL); // Smooth initial rise from zero
  return constrain(demand, 0, min(cap, launchLimit));
}

void loop() {
  bool stopped = false;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'S' || c == 's') {
      if (state == DRIVING) finish(F("Stopped by operator"));
      else {
        drive(0, 0);
        state = SELECT_TEST;
        showMenu();
      }
      stopped = true;
    } else if (!stopped && (state == SELECT_TEST || state == READY)) {
      if (c == '1' || c == '2') {
        speedTest = c == '2';
        targetDistance = speedTest ? MAX_DISTANCE_M : STRAIGHT_TEST_M;
        state = READY;
        Serial.print(F("Selected right/left PWM: "));
        Serial.print(speedTest ? RIGHT_TARGET_PWM : STRAIGHT_RIGHT_PWM);
        Serial.print('/');
        Serial.println(speedTest ? LEFT_TARGET_PWM : STRAIGHT_LEFT_PWM);
        Serial.println(F("Send F to start the 5-second countdown. S cancels."));
      } else if ((c == 'F' || c == 'f') && state == READY) {
        countdownStart = millis();
        state = COUNTDOWN;
        Serial.println(F("Starting in 5 seconds."));
      }
    }
  }
  if (state == COUNTDOWN && millis() - countdownStart >= START_DELAY_MS) {
    noInterrupts();
    rightCount = leftCount = 0;
    interrupts();
    prevRight = prevLeft = trim = 0;
    started = trimAt = rightProgressAt = leftProgressAt = millis();
    state = DRIVING;
  }
  if (state != DRIVING) return;
  long r,l;
  counts(r,l);
  float distance = (r + l) / (2.0f * COUNTS_PER_METER);
  if (distance >= targetDistance) { finish(F("Distance reached")); return; }
  unsigned long now = millis();
  if (now - trimAt >= 100) {
    if (r > prevRight) rightProgressAt = now;
    if (l > prevLeft) leftProgressAt = now;
    if (now - rightProgressAt >= 1200 || now - leftProgressAt >= 1200) {
      finish(F("Encoder progress lost")); return;
    }
    prevRight = r;
    prevLeft = l;
    trimAt = now;
    trim = constrain((r - l) / 8, -(long)MAX_TRIM, (long)MAX_TRIM);
  }
  float up = RAMP_UP_M > 0 ? distance / RAMP_UP_M : 1.0f;
  float down = RAMP_DOWN_M > 0 ? (targetDistance - distance) / RAMP_DOWN_M : 1.0f;
  float fraction = constrain(min(up, down), 0.0f, 1.0f);
  drive(wheelPWM(speedTest ? RIGHT_TARGET_PWM : STRAIGHT_RIGHT_PWM, fraction, -trim, now - started),
        wheelPWM(speedTest ? LEFT_TARGET_PWM : STRAIGHT_LEFT_PWM, fraction, trim, now - started));
}
