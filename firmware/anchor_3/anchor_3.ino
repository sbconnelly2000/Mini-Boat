// DW1000 ANCHOR - XIAO ESP32S3 custom PCB
// Requires the bit-bang patched DW1000 library. Do NOT call SPI.begin().

#include <SPI.h>
#include "DW1000Ranging.h"
#include "DW1000.h"

const uint8_t PIN_RST = D0;
const uint8_t PIN_IRQ = D7;
const uint8_t PIN_SS  = D2;

// Unique address for this anchor (change for each additional anchor)
char ANCHOR_ADDR[] = "33:33:5B:D5:A9:9A:E2:9C";

// Antenna delay: 16384 is uncalibrated; ~16436 is a common starting point.
// Calibrate later for accurate distances.
const uint16_t ANTENNA_DELAY = 16436;

void newRange() {
  Serial.print("From tag ");
  Serial.print(DW1000Ranging.getDistantDevice()->getShortAddress(), HEX);
  Serial.print("\t Range: ");
  Serial.print(DW1000Ranging.getDistantDevice()->getRange());
  Serial.print(" m\t RX power: ");
  Serial.print(DW1000Ranging.getDistantDevice()->getRXPower());
  Serial.println(" dBm");
}

void newBlink(DW1000Device* device) {
  Serial.print("Blink; new tag added, short address: ");
  Serial.println(device->getShortAddress(), HEX);
}

void inactiveDevice(DW1000Device* device) {
  Serial.print("Tag inactive, removed: ");
  Serial.println(device->getShortAddress(), HEX);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  DW1000Ranging.initCommunication(PIN_RST, PIN_SS, PIN_IRQ);
  DW1000.setAntennaDelay(ANTENNA_DELAY);

  DW1000Ranging.attachNewRange(newRange);
  DW1000Ranging.attachBlinkDevice(newBlink);
  DW1000Ranging.attachInactiveDevice(inactiveDevice);

  DW1000Ranging.startAsAnchor(ANCHOR_ADDR, DW1000.MODE_LONGDATA_RANGE_LOWPOWER);
  Serial.println("Anchor started");
}

void loop() {
  DW1000Ranging.loop();
}
