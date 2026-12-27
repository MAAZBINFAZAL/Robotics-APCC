// Mega 2560 SPI: SDA/SS D53, SCK D52, MOSI D51, MISO D50, RST D49.

#include <SPI.h>
#include <MFRC522.h>

#define SS_PIN 53
#define RST_PIN 49

MFRC522 rfid(SS_PIN, RST_PIN);

void setup() {
  Serial.begin(9600);
  SPI.begin();
  rfid.PCD_Init();

  Serial.println("RFID reader ready.");
  Serial.println("Place a tag near the reader.");
}

void loop() {

  // Check if a tag is present
  if (!rfid.PICC_IsNewCardPresent()) {
    return;
  }

  // Read the tag
  if (!rfid.PICC_ReadCardSerial()) {
    return;
  }

  // Display the tag UID
  Serial.print("Tag UID: ");

  for (byte i = 0; i < rfid.uid.size; i++) {
    if (rfid.uid.uidByte[i] < 0x10) {
      Serial.print("0");
    }

    Serial.print(rfid.uid.uidByte[i], HEX);
    Serial.print(" ");
  }

  Serial.println();

  // End communication with the tag
  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
}
