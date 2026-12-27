const byte pins[] = {A0, A1, A2, A3, A4};

void setup() {
  Serial.begin(115200);
  for (byte pin : pins) {
    pinMode(pin, INPUT);
  }
  Serial.println("A0 A1 A2 A3 A4");
}

void loop() {
  for (byte pin : pins) {
    Serial.print(digitalRead(pin));
    Serial.print("  ");
  }
  Serial.println();
  delay(200);
}