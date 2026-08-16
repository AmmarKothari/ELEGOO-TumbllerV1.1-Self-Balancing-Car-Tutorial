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
