// HC-SR04 Ultrasonic Sensor Test
// Arduino Mega 2560 wiring:
// HC-SR04 VCC  -> 5V
// HC-SR04 GND  -> GND
// HC-SR04 TRIG -> digital pin 46
// HC-SR04 ECHO -> digital pin 47

const int TRIG_PIN = 46;
const int ECHO_PIN = 47;

void setup() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  Serial.begin(115200);
}

void loop() {
  // Send a short trigger pulse to start a measurement.
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Measure how long the echo pin stays HIGH (timeout after 30 ms).
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 30000UL);

  if (duration == 0) {
    Serial.println("No echo (out of range or no reading)");
  } else {
    // Sound travels to the object and back, so divide by 58 for cm.
    float distanceCm = duration / 58.0;
    Serial.print("Distance: ");
    Serial.print(distanceCm, 1);
    Serial.println(" cm");
  }

  delay(500);
}
