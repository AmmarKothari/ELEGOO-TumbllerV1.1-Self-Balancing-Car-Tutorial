/*
 * Playful — a toddler-facing wander/avoid behaviour for the Tumbller.
 *
 * Built on the factory balance loop (BalanceCar.h drives a 5 ms MsTimer2 ISR
 * that does the Kalman filter, the balance PID and the speed PID). Everything
 * here runs in loop() and steers that controller by writing the two setpoints
 * it consumes:
 *
 *     setting_car_speed   drive  (sign is inverted on this robot: positive
 *                                drives AWAY from the ultrasonic sensor, so
 *                                all code here goes through drive())
 *     setting_turn_speed  rotation             (+ one way, - the other)
 *
 * Deliberately does NOT call the factory setMotionState(): that function
 * rewrites both setpoints from motion_mode every iteration and zeroes them in
 * STANDBY, which would fight this state machine. motion_mode is parked in
 * STANDBY instead, which keeps the ISR's fall-detect active (BalanceCar.h
 * forces STOP whenever the tilt leaves +/-22 degrees and motion_mode is
 * neither START nor STOP) while leaving the setpoints under our control.
 *
 * Behaviour contract:
 *   - anything closer than AVOID_CM triggers a back-off-and-turn, preempting
 *     whatever else was happening
 *   - otherwise it wanders: cruising, spinning, reversing, wiggling, pausing
 *     to "look around", and occasionally dancing
 *
 * Power note: the pack must be switched on and charged. On USB alone the 5V
 * rail sags as soon as the LEDs and motors engage and the board brown-out
 * reset-loops at roughly 1 Hz. tools/PowerCheck reports the pack voltage.
 */
#include <Arduino.h>
// We provide our own PCINT2 (port D) handler for the right encoder, so stop
// PinChangeInt.h defining a competing ISR for that vector. The library is
// still included because other factory headers reference its symbols; we
// simply never call attachPinChangeInterrupt, which restarts this board.
#define NO_PORTD_PINCHANGES
#include "PinChangeInt.h"
#include "Pins.h"
#include "mode.h"
#include "Command.h"
#include "BalanceCar.h"
#include "Rgb.h"
#include "Ultrasonic.h"
#include "voltage.h"

unsigned long start_prev_time = 0;
boolean carInitialize_en = true;

// --------------------------------------------------------------------------
// Tuning
// --------------------------------------------------------------------------
#define AVOID_CM        10.0   // back away from anything closer than this
#define CLEAR_CM        18.0   // hysteresis: resume wandering past this

// One avoid cycle = a short blind reverse to break contact, then a longer
// turn to point somewhere the sensor can actually see, then back to cruising.
// The reverse is kept brief on purpose: there is no rear sensor, so every
// millisecond spent going backwards is travelled blind. Turning is the safe
// way to escape, reversing is only to unstick.
#define AVOID_REVERSE_MS  350UL
#define AVOID_CYCLE_MS   1500UL

// Sign convention: positive setting_car_speed drives TOWARD the ultrasonic
// sensor, i.e. the direction it looks. Everything below is written in those
// terms and goes through drive(), so there is one place to flip if a rebuild
// ever changes the wiring.
//
// Determined on the robot. An earlier build had this inverted, on the mistaken
// reading that cruise ran backwards — in fact phantom sub-centimetre echoes had
// it stuck in the avoid manoeuvre, and what looked like "cruise going the wrong
// way" was avoid correctly reversing.
#define FORWARD_SIGN   (1)

#define SPEED_CRUISE    32   // forward, the way the sensor looks
// Reversing is blind: the only ranger faces forward, so nothing sees what is
// behind. Back off just far enough to clear, then turn and drive away facing
// where we can actually see.
#define SPEED_BACK      24   // magnitude; always applied as reverse
#define SPEED_WIGGLE    46
#define TURN_GENTLE     18
#define TURN_SPIN       68
#define TURN_LOOK       26

// How long to stay upright before play starts, so the balance loop settles.
#define SETTLE_MS     3500UL

// --------------------------------------------------------------------------
// Behaviour state machine
// --------------------------------------------------------------------------
enum Behaviour {
  B_SETTLE,   // hold still while balance stabilises
  B_CRUISE,   // roll forward with a lazy drift
  B_SPIN,     // spin on the spot
  B_BACKUP,   // reverse for a beat
  B_WIGGLE,   // fast forward/back jitter
  B_LOOK,     // stand still and sweep left/right
  B_DANCE,    // alternating spins with colour changes
  B_AVOID,    // obstacle response (preempts everything)
};

static Behaviour behaviour = B_SETTLE;
static unsigned long behaviour_until = 0;   // millis deadline
static unsigned long beat_time = 0;         // sub-rhythm within a behaviour
static int beat = 0;
static int spin_dir = 1;
static int avoid_dir = 1;
static unsigned long last_distance_ms = 0;

// The factory palette has no white; build one from the 4-LED primitive.
static void rgbWhite()
{
  rgb.setColorNew(255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255);
  rgb.setColorOld(255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255);
}

// Positive argument means "toward the ultrasonic sensor". Single point where
// the robot's inverted speed sign is applied.
static inline void drive(int forward)
{
  setting_car_speed = FORWARD_SIGN * forward;
}

static void setBehaviour(Behaviour b, unsigned long duration_ms)
{
  behaviour = b;
  behaviour_until = millis() + duration_ms;
  beat_time = millis();
  beat = 0;
}

// Self-contained ultrasonic read. The factory getDistance() attaches a
// pin-change interrupt to ECHO at runtime; this avoids that path entirely.
//
// An HC-SR04 cannot resolve closer than ~2 cm; anything shorter is crosstalk
// or a ringing transducer, not an object.
#define ULTRA_MIN_VALID_CM 2.0

static void readDistance()
{
  double s[5];
  uint8_t n = 0;

  for (uint8_t i = 0; i < 5; i++) {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(3);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    // 20 ms cap ~= 3.4 m; beyond that we do not care.
    unsigned long us = pulseIn(ECHO_PIN, HIGH, 20000UL);
    if (us > 0) {
      double cm = us / 58.0;
      if (cm >= ULTRA_MIN_VALID_CM) s[n++] = cm;
    }
    delayMicroseconds(500);
  }

  if (n == 0) {
    // No echo at all means nothing in range, not an obstacle at 0 cm.
    distance_value = 999.0;
    return;
  }

  // Median, not minimum. The 5 ms balance ISR can only lengthen a pulse, and a
  // reflection or ringing transducer can only shorten one, so outliers appear
  // at BOTH ends. An earlier minimum-of-3 let a single spurious short echo win
  // and fired phantom avoids at ~0.9 cm; the median rejects either extreme.
  for (uint8_t i = 1; i < n; i++) {
    double v = s[i];
    int8_t j = i - 1;
    while (j >= 0 && s[j] > v) { s[j + 1] = s[j]; j--; }
    s[j + 1] = v;
  }
  distance_value = s[n / 2];
}

// Distance is only meaningful when the echo came back in range; treat 0 and
// absurd values as "clear" so a missing echo never fakes an obstacle.
static bool obstacleWithin(double cm)
{
  return distance_value > 0.5 && distance_value < cm;
}

// --------------------------------------------------------------------------
// Pick the next thing to do. Weighted so it mostly cruises but interrupts
// itself often enough to stay interesting to watch.
// --------------------------------------------------------------------------
static void chooseNextBehaviour()
{
  int roll = random(100);

  // Weighted toward cruising forward — the sensor-facing direction — so it
  // covers ground and explores rather than fidgeting in one spot.
  //
  // Deliberately little plain reversing: the ranger only faces forward, so
  // driving backwards is driving blind and is how it collides with things it
  // never saw. The entertaining tricks that stay in place (spin, wiggle, look,
  // dance) carry the personality instead, and they are all safe because they
  // barely leave the spot the robot already checked.
  if (roll < 52) {
    setBehaviour(B_CRUISE, random(2000, 4000));
  } else if (roll < 68) {
    spin_dir = random(2) ? 1 : -1;
    setBehaviour(B_SPIN, random(700, 1600));
  } else if (roll < 71) {
    setBehaviour(B_BACKUP, random(350, 600));
  } else if (roll < 83) {
    setBehaviour(B_WIGGLE, random(1200, 2000));
  } else if (roll < 90) {
    setBehaviour(B_LOOK, random(1000, 1800));
  } else {
    setBehaviour(B_DANCE, random(2200, 3400));
  }
}

// --------------------------------------------------------------------------
// Drive each behaviour. Every branch writes both setpoints so nothing is
// left over from the previous state.
// --------------------------------------------------------------------------
static void runBehaviour()
{
  unsigned long now = millis();

  switch (behaviour) {

  case B_SETTLE:
    drive(0);
    setting_turn_speed = 0;
    rgb.brightBlueColor();
    if (now > SETTLE_MS) chooseNextBehaviour();
    break;

  case B_CRUISE:
    drive(SPEED_CRUISE);
    // Lazy S-curve rather than a straight line: more lifelike, and it keeps
    // the robot off the walls a little longer.
    setting_turn_speed = (int)(TURN_GENTLE * sin(now / 900.0));
    rgb.brightGreenColor();
    break;

  case B_SPIN:
    drive(0);
    setting_turn_speed = TURN_SPIN * spin_dir;
    if (now - beat_time > 150) {
      beat_time = now;
      // Flicker between two colours so the spin reads as "excited".
      if (++beat & 1) rgb.brightBlueColor(); else rgb.brightYellowColor();
    }
    break;

  case B_BACKUP:
    drive(-SPEED_BACK);
    setting_turn_speed = 0;
    rgb.brightYellowColor();
    break;

  case B_WIGGLE:
    // Quick back-and-forth. Short beats so it reads as a jiggle, not driving.
    if (now - beat_time > 170) {
      beat_time = now;
      beat++;
    }
    drive((beat & 1) ? SPEED_WIGGLE : -SPEED_WIGGLE);
    setting_turn_speed = 0;
    if (beat & 1) rgb.brightRedColor(); else rgb.brightBlueColor();
    break;

  case B_LOOK:
    // Stand still and sweep, like it is looking around the room.
    drive(0);
    setting_turn_speed = (int)(TURN_LOOK * sin(now / 400.0));
    rgbWhite();
    break;

  case B_DANCE:
    if (now - beat_time > 320) {
      beat_time = now;
      beat++;
      spin_dir = -spin_dir;
      switch (beat & 3) {
        case 0: rgb.brightRedColor();    break;
        case 1: rgb.brightGreenColor();  break;
        case 2: rgb.brightBlueColor();   break;
        default: rgb.brightYellowColor(); break;
      }
    }
    drive((beat & 1) ? 14 : -14);
    setting_turn_speed = TURN_SPIN * spin_dir;
    break;

  case B_AVOID:
    // Reverse away first, then rotate, so it never grinds into the obstacle.
    if (now - beat_time < AVOID_REVERSE_MS) {
      drive(-SPEED_BACK);   // away from the obstacle the sensor sees
      setting_turn_speed = 0;
    } else {
      drive(0);
      setting_turn_speed = TURN_SPIN * avoid_dir;
    }
    rgb.flashRedColor();
    break;
  }

  if (behaviour != B_AVOID && behaviour != B_SETTLE && millis() > behaviour_until) {
    chooseNextBehaviour();
  }
}

// --------------------------------------------------------------------------
static void updateObstacle()
{
  if (obstacleWithin(AVOID_CM)) {
    if (behaviour != B_AVOID) {
      // Alternate which way it turns away so it cannot get stuck oscillating
      // between two walls in a corner.
      avoid_dir = random(2) ? 1 : -1;
      setBehaviour(B_AVOID, 0);
    } else if (millis() - beat_time > AVOID_CYCLE_MS) {
      // Still blocked after a full reverse-then-rotate cycle. Restart the
      // cycle (and pick a new direction) rather than rotating forever:
      // beat_time drives the reverse/rotate split, and without this it stays
      // frozen at the original entry, so the robot would spin against a wall
      // indefinitely instead of backing away from it.
      avoid_dir = random(2) ? 1 : -1;
      beat_time = millis();
    }
    // Keep extending while the obstacle is still close.
    behaviour_until = millis() + 1500;
    return;
  }

  // Leave AVOID only once comfortably clear, and only after the manoeuvre has
  // had time to finish.
  if (behaviour == B_AVOID && !obstacleWithin(CLEAR_CM) && millis() > behaviour_until) {
    chooseNextBehaviour();
  }
}

// --------------------------------------------------------------------------
void setup()
{
  Serial.begin(9600);
  // Each step is flushed before the next runs, so if the board hangs or
  // resets during init the last line printed is the true culprit. Without the
  // flush, Serial's interrupt-driven buffer is lost on reset and the trace
  // lies about how far it got.
  #define STEP(x) do { Serial.println(F(x)); Serial.flush(); } while (0)
  STEP("PLAYFUL: boot");

  // Deliberately NOT the factory ultrasonicInit(). That function also attaches
  // pin-change interrupts to the A0/A1 IR receiver inputs, and the board
  // reset-loops inside it on both USB and battery power. Only the ultrasonic
  // ranger (TRIG 11 / ECHO A3) is needed here, so set up just that. Traced
  // line by line so a single flash identifies any remaining culprit.
  pinMode(ECHO_PIN, INPUT);
  STEP("PLAYFUL: us-echo");
  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  STEP("PLAYFUL: us-trig");
  // Not keyInit(): it attaches a pin-change interrupt on KEY_MODE and the
  // board restarts there, the same way it did on the IR receiver pins. The
  // mode button is not used by this behaviour, so just idle the pin.
  pinMode(KEY_MODE, INPUT_PULLUP);
  STEP("PLAYFUL: key");
  rgb.initialize();
  STEP("PLAYFUL: rgb");
  voltageInit();
  STEP("PLAYFUL: voltage");
  start_prev_time = millis();
  carInitialize();          // starts the 5 ms balance ISR
  STEP("PLAYFUL: carInit");

  // Seed from a floating analog pin so the wander pattern differs per power-up.
  randomSeed(analogRead(A0) ^ micros());

  motion_mode = STANDBY;    // keeps ISR fall-detect live, setpoints ours
  function_mode = IDLE;

  Serial.println(F("PLAYFUL: ready — hold upright"));
  Serial.flush();
}

void loop()
{
  getKeyValue();       // power/mode button still works
  voltageMeasure();    // factory low-battery cutout stays in charge

  // Ultrasonic is interrupt-driven; poll it on a fixed cadence.
  if (millis() - last_distance_ms > 60) {
    last_distance_ms = millis();
    readDistance();
  }

  // If the ISR tripped fall-detect, sit out until it is upright again.
  if (motion_mode == STOP) {
    drive(0);
    setting_turn_speed = 0;
    rgb.brightRedColor();
    if (balance_angle_min <= kalmanfilter_angle && kalmanfilter_angle <= balance_angle_max) {
      motion_mode = STANDBY;
      setBehaviour(B_SETTLE, 0);
      start_prev_time = millis();
    }
    return;
  }

  updateObstacle();
  runBehaviour();

  static unsigned long print_time;
  if (millis() - print_time > 500) {
    print_time = millis();
    Serial.print(F("b="));
    Serial.print((int)behaviour);
    Serial.print(F(" d="));
    Serial.print(distance_value, 1);
    Serial.print(F(" a="));
    Serial.print(kalmanfilter_angle, 1);
    Serial.print(F(" v="));
    // Reported sensor-forward, matching drive(): positive = toward the sensor.
    Serial.println(FORWARD_SIGN * setting_car_speed);
  }
}

// --------------------------------------------------------------------------
// Right wheel encoder, pin 4 (PD4 / PCINT20).
//
// Port D has exactly one pin-change vector and PCMSK2 enables only PCINT20,
// so any entry here is that encoder edge. This replaces the PinChangeInt
// attach, which restarts the board (reproduced on the IR pins, KEY_MODE and
// the encoder alike). Defined at the end of the file because Arduino inserts
// its generated prototypes ahead of the first function definition, and an ISR
// placed earlier pushes them above the enum they depend on.
// --------------------------------------------------------------------------
ISR(PCINT2_vect)
{
  encoderCountRightA();
}
