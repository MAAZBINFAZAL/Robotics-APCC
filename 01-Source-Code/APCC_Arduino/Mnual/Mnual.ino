#include <Arduino.h>
#include <LiquidCrystal.h>

// Edit each motor independently (0 to 255), then upload.
const int RIGHT_DRIVE_PWM = 200;
const int LEFT_DRIVE_PWM = 200;
// Inside wheel during a steering turn. The outside wheel uses its drive PWM.
const int RIGHT_INNER_PWM = 30;
const int LEFT_INNER_PWM = 30;

const byte RIGHT_RPWM = 6, RIGHT_LPWM = 7;
const byte RIGHT_REN = 4, RIGHT_LEN = 5;
const byte LEFT_RPWM = 8, LEFT_LPWM = 9;
const byte LEFT_REN = 10, LEFT_LEN = 11;

const unsigned long BT_BAUD = 9600;
const unsigned long TIMEOUT_MS = 500;
const unsigned long CHANGE_PAUSE_MS = 100;

char requested = 0, applied = 0;
unsigned long lastMoveAt = 0, stoppedAt = 0;
bool usbLocked = false;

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

void enableDrivers(bool on) {
  digitalWrite(RIGHT_REN, on);
  digitalWrite(RIGHT_LEN, on);
  digitalWrite(LEFT_REN, on);
  digitalWrite(LEFT_LEN, on);
}

void stopMotors() {
  enableDrivers(false);
  analogWrite(RIGHT_RPWM, 0);
  analogWrite(RIGHT_LPWM, 0);
  analogWrite(LEFT_RPWM, 0);
  analogWrite(LEFT_LPWM, 0);
  if (applied) stoppedAt = millis();
  applied = 0;
}

void setWheel(byte rpwm, byte lpwm, int speed) {
  speed = constrain(speed, -255, 255);
  analogWrite(rpwm, speed > 0 ? speed : 0);
  analogWrite(lpwm, speed < 0 ? -speed : 0);
}

void drive(char command) {
  int right = 0, left = 0;
  switch (command) {
    case 'F': right = RIGHT_DRIVE_PWM; left = LEFT_DRIVE_PWM; break;
    case 'B': right = -RIGHT_DRIVE_PWM; left = -LEFT_DRIVE_PWM; break;
    case 'L': right = RIGHT_DRIVE_PWM; left = LEFT_INNER_PWM; break;
    case 'R': right = RIGHT_INNER_PWM; left = LEFT_DRIVE_PWM; break;
    default: return;
  }

  setWheel(RIGHT_RPWM, RIGHT_LPWM, -right);  // Right motor inverted
  setWheel(LEFT_RPWM, LEFT_LPWM, left);
  enableDrivers(true);
  applied = command;
}

void setup() {
  const byte outputs[] = {
    RIGHT_RPWM, RIGHT_LPWM, RIGHT_REN, RIGHT_LEN,
    LEFT_RPWM, LEFT_LPWM, LEFT_REN, LEFT_LEN
  };
  for (byte pin : outputs) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }

  stopMotors();
  stoppedAt = millis();
  Serial.begin(115200);
  Serial1.begin(BT_BAUD);
  beginBatteryMonitor();
  Serial.println(F("APCC Bluetooth ready: F/B/L/R move, S stops."));
  Serial.println(F("USB X locks motors off until Reset."));
}

void loop() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == 'X' || c == 'x') {
      usbLocked = true;
      requested = 0;
      stopMotors();
    }
  }

  if (requested && millis() - lastMoveAt >= TIMEOUT_MS) {
    requested = 0;
    stopMotors();
    Serial.println(F("Bluetooth timeout: stopped"));
  }

  bool stopInBatch = false;
  for (byte i = 0; i < 32 && Serial1.available(); ++i) {
    int c = Serial1.read();
    if (c == '\r' || c == '\n' || c == ' ') continue;

    if (Serial.availableForWrite() >= 24) {
      Serial.print(F("BT RX 0x"));
      Serial.print(c, HEX);
      if (c >= 32 && c <= 126) {
        Serial.print(' ');
        Serial.write((byte)c);
      }
      Serial.println();
    }

    if (c >= 'a' && c <= 'z') c -= 'a' - 'A';

    if (c == 'F' || c == 'B' || c == 'L' || c == 'R') {
      if (!usbLocked && !stopInBatch) {
        requested = (char)c;
        lastMoveAt = millis();
      }
    } else {
      // Stop, mode changes, and unexpected bytes never start motion.
      requested = 0;
      stopMotors();
      stopInBatch = true;
    }
  }

  serviceBatteryMonitor();
  if (usbLocked || !requested || requested == applied) return;
  if (applied) stopMotors();
  if (millis() - stoppedAt >= CHANGE_PAUSE_MS) drive(requested);
}