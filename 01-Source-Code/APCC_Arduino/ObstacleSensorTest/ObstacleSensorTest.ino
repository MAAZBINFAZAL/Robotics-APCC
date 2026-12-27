// APCC Arduino Mega 2560 - stationary obstacle sensor diagnostic
const byte FRONT_1 = A5, FRONT_2 = A8;
const byte SIDE_LEFT = A6, SIDE_RIGHT = A7;
const byte TRIG_PIN = 46, ECHO_PIN = 47;
const unsigned int TRIGGER_CM = 10;

void printIR(byte pin) {
  Serial.print(digitalRead(pin) == LOW ? F("BLOCKED") : F("clear"));
}

void setup() {
  const byte driverEnables[] = {4, 5, 10, 11};
  for (byte pin : driverEnables) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  pinMode(FRONT_1, INPUT_PULLUP);
  pinMode(FRONT_2, INPUT_PULLUP);
  pinMode(SIDE_LEFT, INPUT);
  pinMode(SIDE_RIGHT, INPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  Serial.begin(115200);
  Serial.println(F("APCC obstacle sensor test | IR LOW = BLOCKED | ultrasonic threshold = 10 cm"));
}

void loop() {
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long echoUs = pulseIn(ECHO_PIN, HIGH, 30000UL);

  Serial.print(F("Front A5=")); printIR(FRONT_1);
  Serial.print(F(" | Front A8=")); printIR(FRONT_2);
  Serial.print(F(" | Left side A6=")); printIR(SIDE_LEFT);
  Serial.print(F(" | Right side A7=")); printIR(SIDE_RIGHT);
  Serial.print(F(" | Ultrasonic="));
  if (echoUs == 0) {
    Serial.println(F("NO ECHO"));
  } else {
    Serial.print(echoUs / 58.0f, 1);
    Serial.println(echoUs <= TRIGGER_CM * 58UL ? F(" cm BLOCKED") : F(" cm clear"));
  }
  delay(250);
}
