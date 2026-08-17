# Tumbller bring-up — known-good hardware baseline

This branch is rooted at the repository's **first commit** (`eb0a35e`) and
deliberately carries none of the ROS2 stack. It contains exactly one thing:
the unmodified factory ELEGOO sketch that balanced the robot out of the box.

Its purpose is to answer one question that no amount of code reading can:

> **Is the robot's hardware still good?**

Everything downstream — balance tuning, SLAM, Nav2 — is blocked on that answer.

---

## Run it

```bash
scripts/build_and_flash.sh /dev/ttyUSB0
```

Then watch the angle stream. **The stock sketch uses 9600 baud**, not the
115200 the ROS2 firmware uses:

```bash
arduino-cli monitor -p /dev/ttyUSB0 -c baudrate=9600
```

It prints the Kalman tilt angle. At rest on a flat surface, held upright, it
should read near `0`.

Verified to build: **22044 B flash (71%)**, **1354 B RAM (66%)** via
`arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328old`.

---

## How to read the result

| Stock firmware behaviour | Conclusion |
|---|---|
| Robot stands and balances | Hardware is fine. The fault is in the ROS2 firmware — see the `angle_zero` note below. |
| Robot does **not** balance | Hardware fault. Check battery voltage under load, motor driver, and MPU6050 I2C. No firmware change will fix this. |

Check the battery first regardless. A sagging pack produces exactly the
symptom of "used to balance, now doesn't" — the motors cannot deliver the
torque the controller asks for, and it falls over while the code looks fine.

---

## What actually went wrong (2026-08-15)

**The pack was flat and the robot was running on USB power alone.**
`tools/PowerCheck` measured **4.08 V**, far below the factory 7.0 V cutoff.

The failure mode is worth remembering because it mimics a dead board:

- minimal sketches (`tools/PortCheck`, `tools/I2CScan`, `tools/PowerCheck`)
  ran perfectly, and the MPU6050 answered on I2C at `0x68`
- the factory sketch printed **nothing at all**

USB alone cannot supply the LEDs and motors, so the instant `setup()` reached
the peripheral init the 5V rail sagged and the board brown-out reset. It was
reset-looping at ~1 Hz, restarting before it ever reached `loop()` — where the
factory sketch's only `Serial.println` lives.

Two debugging lessons from that session:

1. **`Serial.println` is interrupt-buffered.** A sketch that hangs or resets
   mid-print emits only the couple of characters already in the shift
   register. Instrumenting `setup()` is useless without a `Serial.flush()`
   after each trace — with the flush, the last line printed is the true hang
   point, and the repeating first line is what exposed the reset loop.
2. **A silent board is not necessarily a dead board.** Always run a probe that
   prints *before* any peripheral init (`tools/PortCheck`) to separate "MCU not
   running" from "MCU browning out during init".

After switching the pack on the same probe read **7.30 V** — above the 7.0 V
cutoff but still under the factory's 7.8 V healthy threshold, so charge it
before judging balance quality.

### Uploading on battery power

Once running on battery, the DTR auto-reset stops reliably dropping the board
into the bootloader and avrdude reports `programmer is not responding`. Tap the
**RESET** button on the Nano while retrying:

```bash
scripts/retry_flash.sh playbuild /dev/ttyUSB0
```

### Bootloader speed

This board answers on `arduino:avr:nano` (**115200** bootloader), **not**
`arduino:avr:nano:cpu=atmega328old` (57600) — despite the ROS2 firmware's
PlatformIO environment being named `nano328old`. Using the wrong FQBN gives
`not in sync` with garbage response bytes.

### Reading the serial port

Two traps cost real time here:

- `arduino-cli monitor` emits nothing in a non-interactive shell. Capture with
  `dd if=/dev/ttyUSB0 of=out.bin bs=1 count=300` after `stty -F /dev/ttyUSB0
  9600 cs8 -cstopb -parenb raw -echo hupcl`.
- `cat` is aliased to `lolcat` in this user's shell and swallows binary data
  while printing its own banner. Use `od -c` on a captured file instead.

---

## Known divergence: `angle_zero`

The two firmwares choose the balance target differently, and this is the
leading suspect if stock balances but the ROS2 firmware does not.

**Stock** (`BalanceCar.h:25`) hardcodes the target at true vertical:

```c
double angle_zero = 0;
```

**ROS2 firmware** (`firmware/src/balance.cpp`, branch `fix/tumbller-revive`)
replaces this with a boot-time measurement — `carCalibrate()` averages 60
Kalman samples during `setup()` and makes *that* the balance target.

The problem is that the two angle references then disagree:

- `balance.cpp:167` — controller drives `kalmanfilter.angle - angle_zero`
  (relative to the captured zero)
- `balance.cpp:209` — fall-detect compares **raw** `kalmanfilter.angle`
  against `±22°` (absolute)

So if the robot is lying down or on a stand when it resets, `carCalibrate()`
captures something like `-70°`. The controller now believes lying flat *is*
balanced, while the fall detector sees a raw `-70°`, declares a fall, and cuts
the motors. The target sits permanently inside the cut-out zone and the robot
can never stand up.

Even a mild case hurts: boot the robot held at a 10° lean and it will
faithfully hold a 10° lean forever, with the speed loop fighting it.

Two ways out, in order of preference:

1. Make fall-detect relative too — compare `angle - angle_zero` against the
   ±22° window so both references agree.
2. Sanity-check the calibration — reject a captured `angle_zero` outside a few
   degrees of vertical and fall back to `0`, so a bad boot pose cannot poison
   the target.

Until one is applied, **the ROS2 firmware must be reset while held upright.**

---

## Playful mode — `tools/Playful`

The toddler-facing behaviour, built on the factory balance loop.

```bash
arduino-cli compile --fqbn arduino:avr:nano --output-dir playbuild tools/Playful
scripts/retry_flash.sh playbuild /dev/ttyUSB0     # tap RESET while this runs
```

**Hold the robot upright at power-on** and let it settle for ~3.5 s (steady
blue) before it starts moving.

### Obstacle response

Anything closer than **10 cm** preempts whatever it was doing: it reverses for
0.7 s, then rotates away, flashing red. It resumes wandering only once past
**18 cm** — the hysteresis gap stops it flickering in and out of avoidance at
exactly 10 cm. The turn direction is re-randomised on each trigger so it cannot
sit in a corner ping-ponging between two walls.

Echo readings of 0 (no return) are treated as *clear*, not as an obstacle at
0 cm — otherwise a missed echo would slam it into permanent reverse.

### Wander repertoire

Picked at random with the weights below whenever the current behaviour expires:

| Behaviour | Odds | What it looks like | Colour |
|---|---|---|---|
| Cruise | 30% | rolls forward on a lazy S-curve | green |
| Spin | 20% | spins on the spot, flickering colours | blue/yellow |
| Backup | 12% | reverses for a beat | yellow |
| Wiggle | 16% | fast forward/back jitter every 170 ms | red/blue |
| Look around | 12% | stands still, sweeps left and right | white |
| Dance | 10% | alternating spins, colour changes every 320 ms | cycles |

The S-curve on cruise and the sweep on look-around are sine-driven rather than
fixed turns, which reads as curiosity rather than a machine following a path.

### Safety

Fall-detect is untouched: the factory ISR forces `STOP` and cuts the motors
whenever tilt leaves ±22°. `Playful` parks `motion_mode` in `STANDBY` — not
`STOP`/`START` — precisely so that check stays armed while the behaviour code
owns the setpoints. When a fall is detected it holds still with red lights and
re-settles automatically once you stand it back up. The factory
`voltageMeasure()` low-battery cutout also still runs every loop.

### Live telemetry

At 9600 baud it prints `b=<behaviour> d=<distance cm> a=<angle> v=<speed>`
twice a second, which is enough to tell "not balancing" from "balancing but not
seeing obstacles". `v` is sensor-forward: positive drives the way the ranger
looks.

### Watching it over Bluetooth (no cable)

The robot's module is an **ELEGOO BT16** at `48:87:2D:76:E5:1F` — serial over
**BLE**, not classic SPP, so `rfcomm` does not apply. It advertises the HM-10
style service `ffe0` with notify characteristic `ffe1`, and it is wired to the
Nano's hardware UART, the same port as USB. Everything `Serial.println` emits
therefore already goes out over the air; no firmware change was needed.

```bash
python3 -m venv .venv && .venv/bin/pip install bleak     # once
.venv/bin/python scripts/bt_monitor.py --seconds 120
```

Verified streaming live while the robot drove untethered.

---

## Two power rules that are easy to trip over

**1. Flash with the battery OFF; run with it ON.**

With the battery on, the bootloader stops answering and avrdude reports
`programmer is not responding` — RESET presses, auto-reset and an explicit DTR
pulse all fail. The reliable recovery is a **USB replug**, which gives a true
power-on reset and a clean bootloader window:

```bash
scripts/replug_flash.sh playbuild /dev/ttyUSB0   # then unplug and replug USB
```

So the working cycle is: battery off → replug → flash → battery on → run.

**2. `carInitialize()` hangs with the battery off.**

It calls `Wire.begin()` and `mpu.initialize()`, and Arduino's `Wire` has no
timeout, so an unresponsive IMU blocks forever. The symptom is a boot trace
that stops at `PLAYFUL: voltage`, prints `carInit` never, and simply does not
move — **exactly one** boot line, not a repeating loop. A repeating trace means
a reset; a truncated one means a hang. Telling those apart quickly is what the
per-step `STEP()` traces are for.

---

## Branch layout

This branch shares no history with `main` beyond the root commit, so it cannot
be merged normally — it is a reference baseline, not a feature branch.

The ROS2 firmware fixes live separately on **`fix/tumbller-revive`** (branched
off `main`), which repairs two defects that stopped `main` compiling at all:

- `sensors.cpp` included `PinChangeInt.h` without `LIBCALL_PINCHANGEINT`,
  duplicating `PCintPort` and `__vector_3/4/5` against `balance.cpp` (~15
  "multiple definition" link errors)
- `I2Cdev.h` unconditionally redefined `I2CDEV_IMPLEMENTATION`, silently
  overriding the `-DI2CDEV_IMPLEMENTATION=I2CDEV_BUILTIN_FASTWIRE` build flag
