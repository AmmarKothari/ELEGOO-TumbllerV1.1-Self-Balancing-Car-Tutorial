// Timeout-guarded I2C bus scan.
//
// The factory sketch calls carInitialize() -> MPU6050 init at the end of
// setup(), and Wire has no timeout by default: if SDA is held low (typically
// because the robot's battery rail is off, so the MPU6050 is unpowered) the
// call blocks forever and setup() never returns. The symptom is a board that
// flashes fine and prints nothing at all.
//
// This sketch prints first, then scans with Wire.setWireTimeout() armed, so it
// reports the bus state instead of hanging.
//
//   arduino-cli compile --fqbn arduino:avr:nano --output-dir i2cbuild tools/I2CScan
//   arduino-cli upload  --fqbn arduino:avr:nano -p /dev/ttyUSB0 --input-dir i2cbuild

#include <Wire.h>

#define MPU6050_ADDR 0x68

void setup() {
  Serial.begin(9600);
  Serial.println(F("I2CSCAN: setup reached"));

  Wire.begin();
  // 25 ms per transaction, reset the bus on timeout so one stuck slave does
  // not wedge the whole scan.
  Wire.setWireTimeout(25000, true);
  Serial.println(F("I2CSCAN: wire begun"));
}

void loop() {
  static unsigned long t;
  if (millis() - t < 3000) return;
  t = millis();

  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.clearWireTimeoutFlag();
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (Wire.getWireTimeoutFlag()) {
      Serial.print(F("  0x"));
      Serial.print(addr, HEX);
      Serial.println(F(" TIMEOUT (bus held low)"));
      continue;
    }
    if (err == 0) {
      found++;
      Serial.print(F("  FOUND 0x"));
      Serial.print(addr, HEX);
      if (addr == MPU6050_ADDR) Serial.print(F("  <- MPU6050"));
      Serial.println();
    }
  }

  Serial.print(F("I2CSCAN: devices="));
  Serial.println(found);
  if (found == 0) {
    Serial.println(F("I2CSCAN: bus empty -> MPU6050 unpowered or disconnected."));
    Serial.println(F("I2CSCAN: check the robot's power switch and battery."));
  }
}
