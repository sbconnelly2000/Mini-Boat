// DW1000 TAG - XIAO ESP32S3 custom PCB
// Requires the bit-bang patched DW1000 library. Do NOT call SPI.begin().

#include <SPI.h>
#include "DW1000Ranging.h"
#include "DW1000.h"

const uint8_t PIN_RST = D0;
const uint8_t PIN_IRQ = D7;
const uint8_t PIN_SS  = D2;

// Unique address for this tag
char TAG_ADDR[] = "7D:00:22:EA:82:60:3B:9C";

void newRange() {
  Serial.print("From anchor ");
  Serial.print(DW1000Ranging.getDistantDevice()->getShortAddress(), HEX);
  Serial.print("\t Range: ");
  Serial.print(DW1000Ranging.getDistantDevice()->getRange());
  Serial.print(" m\t RX power: ");
  Serial.print(DW1000Ranging.getDistantDevice()->getRXPower());
  Serial.println(" dBm");
}

void newDevice(DW1000Device* device) {
  Serial.print("Ranging init; new anchor added, short address: ");
  Serial.println(device->getShortAddress(), HEX);
}

void inactiveDevice(DW1000Device* device) {
  Serial.print("Anchor inactive, removed: ");
  Serial.println(device->getShortAddress(), HEX);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_IRQ, INPUT_PULLDOWN);

  delay(1000);

  DW1000Ranging.initCommunication(PIN_RST, PIN_SS, PIN_IRQ);

  DW1000Ranging.attachNewRange(newRange);
  DW1000Ranging.attachNewDevice(newDevice);
  DW1000Ranging.attachInactiveDevice(inactiveDevice);

  DW1000Ranging.startAsTag(TAG_ADDR, DW1000.MODE_LONGDATA_RANGE_LOWPOWER);
  Serial.println("Tag started");
}

void loop() {
  DW1000Ranging.loop();
}
