
#include <SPI.h>
#include <MFRC522.h>

// =====================================
// APCC RFID RC522 - ARDUINO MEGA 2560
// =====================================

#define SS_PIN  53
#define RST_PIN 49

MFRC522 rfid(SS_PIN, RST_PIN);

void setup() {

  Serial.begin(9600);

  Serial.println();
  Serial.println("================================");
  Serial.println("     APCC RFID MEGA TEST");
  Serial.println("================================");

  // Mega hardware SPI configuration
  pinMode(53, OUTPUT);
  digitalWrite(53, HIGH);

  pinMode(49, OUTPUT);
  digitalWrite(49, HIGH);

  SPI.begin();

  Serial.println("SPI INITIALIZED");

  rfid.PCD_Init();

  delay(100);

  Serial.println("RFID INITIALIZED");

  // Read firmware version repeatedly

  Serial.println("--------------------------------");
  Serial.println("FIRMWARE DIAGNOSTIC");

  for (int i = 1; i <= 10; i++) {

    byte version =
      rfid.PCD_ReadRegister(MFRC522::VersionReg);

    Serial.print("Test ");
    Serial.print(i);

    Serial.print(" | RFID Firmware Response: 0x");
    Serial.println(version, HEX);

    delay(500);
  }

  Serial.println("--------------------------------");

  byte version =
    rfid.PCD_ReadRegister(MFRC522::VersionReg);

  if (version == 0x91 || version == 0x92) {

    Serial.println("SUCCESS: RFID MODULE DETECTED");

  }

  else if (version == 0x00 || version == 0xFF) {

    Serial.println("ERROR: RFID NOT COMMUNICATING");

  }

  else {

    Serial.println("UNKNOWN RFID FIRMWARE RESPONSE");

  }

  Serial.println("--------------------------------");
  Serial.println("PLACE RFID CARD NEAR READER");
}

// =====================================
// MAIN LOOP
// =====================================

void loop() {

  if (!rfid.PICC_IsNewCardPresent()) {
    return;
  }

  if (!rfid.PICC_ReadCardSerial()) {

    Serial.println("CARD DETECTED BUT UID FAILED");

    return;
  }

  Serial.println();
  Serial.println("================================");
  Serial.println("       RFID CARD DETECTED");
  Serial.println("================================");

  Serial.print("CARD UID: ");

  for (byte i = 0; i < rfid.uid.size; i++) {

    if (rfid.uid.uidByte[i] < 0x10) {
      Serial.print("0");
    }

    Serial.print(rfid.uid.uidByte[i], HEX);
    Serial.print(" ");
  }

  Serial.println();

  Serial.print("UID LENGTH: ");
  Serial.println(rfid.uid.size);

  MFRC522::PICC_Type cardType =
    rfid.PICC_GetType(rfid.uid.sak);

  Serial.print("CARD TYPE: ");
  Serial.println(rfid.PICC_GetTypeName(cardType));

  Serial.println("RFID READING SUCCESSFUL");
  Serial.println("================================");

  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();

  delay(1000);
}
