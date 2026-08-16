// Minimal liveness probe. Prints immediately, before any I2C or peripheral
// init, so it isolates one question:
//
//   Is the ATmega running at all?
//
// If this streams "PORTCHECK alive" but the factory sketch is silent, the
// factory sketch is hanging later in setup() -- carInitialize() -> MPU6050
// over I2C is the prime suspect, which happens when the robot's battery rail
// is off and SDA floats.
//
//   arduino-cli compile --fqbn arduino:avr:nano --output-dir build tools/PortCheck
//   arduino-cli upload  --fqbn arduino:avr:nano -p /dev/ttyUSB0 --input-dir build
//   arduino-cli monitor -p /dev/ttyUSB0 -c baudrate=9600

void setup() {
  Serial.begin(9600);
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.println(F("PORTCHECK: setup reached"));
}

void loop() {
  static unsigned long t;
  static unsigned long n;
  if (millis() - t > 500) {
    t = millis();
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    Serial.print(F("PORTCHECK alive n="));
    Serial.println(n++);
  }
}
