// Battery rail probe.
//
// Draws almost no current and initializes no peripherals, so it keeps running
// even when the full sketch brown-out resets. Reports the pack voltage using
// the factory divider so you can tell "battery off / flat" apart from a real
// firmware fault.
//
// Divider (voltage.h): analogRead(A2) * 1.1 / 1024 * (10 + 1.5) / 1.5
// Factory thresholds:  > 7.8 V healthy, < 7.0 V low-voltage shutdown.
//
//   arduino-cli compile --fqbn arduino:avr:nano --output-dir pwrbuild tools/PowerCheck
//   arduino-cli upload  --fqbn arduino:avr:nano -p /dev/ttyUSB0 --input-dir pwrbuild

#define VOL_MEASURE_PIN A2

void setup() {
  Serial.begin(9600);
  Serial.println(F("POWER: setup reached"));
  Serial.flush();
  analogReference(INTERNAL);
  // First reads after switching reference are invalid; discard them.
  for (int i = 0; i < 8; i++) { analogRead(VOL_MEASURE_PIN); delay(10); }
  Serial.println(F("POWER: ref set"));
  Serial.flush();
}

void loop() {
  static unsigned long t;
  if (millis() - t < 1000) return;
  t = millis();

  long raw = 0;
  for (int i = 0; i < 16; i++) raw += analogRead(VOL_MEASURE_PIN);
  raw /= 16;

  double volts = (raw * 1.1 / 1024.0) * ((10.0 + 1.5) / 1.5);

  Serial.print(F("POWER raw="));
  Serial.print(raw);
  Serial.print(F(" volts="));
  Serial.print(volts, 2);
  if (volts < 1.0)      Serial.println(F("  -> BATTERY OFF or disconnected"));
  else if (volts < 7.0) Serial.println(F("  -> FLAT (below 7.0 V cutoff)"));
  else if (volts < 7.8) Serial.println(F("  -> LOW (factory warns below 7.8 V)"));
  else                  Serial.println(F("  -> OK"));
  Serial.flush();
}
