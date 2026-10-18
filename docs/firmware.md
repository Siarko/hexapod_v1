# Firmware

ESP32 (custom control board, ESP32-WROOM-32D module with a 16 MB flash chip), Arduino framework,
PlatformIO. Written as a reusable "driver" layer.

## Build, upload, test

```sh
cd firmware
pio run                          # default env: hexapod
pio run -t upload                # serial port detected automatically
pio device monitor               # 115200
pio test -e native               # host unit tests, no board
pio run -e servo-test -t upload  # servo test firmware
pio run -O "build_type = debug"  # unoptimised build for esp-prog
```

Arch packages: `platformio-core`, `platformio-core-udev`; user in group `uucp` for `/dev/ttyUSB*`.
First build downloads the toolchain (~1.5 GB into `~/.platformio`, ~10 min).

### Environments (`platformio.ini`)
| Env | Board | Partitions |
|---|---|---|
| `hexapod` (default) | `esp32dev` | `partitions_4mb_no_OTA.csv` - 3 MB app |
| `hexapod-16mb` | `esp32dev`, `flash_size = 16MB` | `partitions_16mb.csv` - 14 MB app |
| `servo-test` | as `hexapod` + `-D SERVO_TEST_MODE` | |
| `native` | host gcc + Unity | builds only `src/math/`; tests include headers directly |

Default partition tables keep two ~1.25 MB OTA app slots - that was the "flash locked at ~1 MB" the
user remembered; the custom tables drop OTA. Firmware is ~0.95 MB.

Platform pinned to `espressif32@6.13.0` (Arduino core 2.x): `servo.cpp` uses `ledcSetup/ledcAttachPin`,
removed in core 3.x. ArduinoJson pinned to 6.19.4 (the version the code was written for).
AsyncTCP/ESPAsyncWebServer are the maintained ESP32Async versions; the old vendored me-no-dev 1.x
copies did not link (SHA1/MD5 symbols). `beginResponse(SD, url, String())` - explicit empty content type
because the new library has ambiguous overloads (still derived from the file extension).

## Structure (`src/`)

| Path | Role |
|---|---|
| `Hexapod.ino` | setup (LEDs = init progress, SD config, IMU, web task on core 0, servo calibration), loop |
| `hardware/hardware.h` | pins, leg lengths, servo channels, calibration offsets, `INVERT_*` flags |
| `hardware/servo.*` | 16 servos on PCA9685 (I2C 0x40) + 2 on ESP32 LEDC (servo 16 -> GPIO 25, 17 -> GPIO 26), 50 Hz |
| `hardware/servoMath.h` | angle -> pulse -> 12-bit ticks; range check (host tested) |
| `leg/leg.*`, `leg/legMath.h` | IK -> servo angles with per-servo offsets; rejects the whole move if invalid |
| `math/` | vectors, IK (same formulas as the simulator) |
| `hardware/imu/` | MPU6050 with DMP (yaw/pitch/roll) |
| `hardware/joystick.*` | on-board 5-way switch (interrupts) |
| `web/` | AsyncWebServer: WebSocket `/ws` with JSON packets, files from the SD card |
| `util/Config.h` | Wi-Fi/hotspot config on SD (`/config.cf`), defaults: hotspot `H2S_HEX` |
| `diagnostics/` | servo test mode |

### Protocol (WebSocket, JSON `{type, data}`)
- `controlUpdate`: `{joyLeft:{x,y}, joyRight:{x,y}, time}` (-100..100) - matches the Java app.
- `tokenInfo`: only one client controls the robot; the first one sending gets the token, `tokenFree` releases.
- `setSelfAdmin`: client receives retransmissions of other clients' packets (`adminRetransmission`).
  Anyone can send it - fine on the robot's own network.

### Servo conventions
Servo command 0..145 deg -> 750..2250 us. `LegMath::toServoAngles`: `servo = offset + direction * angle`
with direction +1 for coxa and tibia, -1 for femur in the standard mounting; `INVERT_*` flips a joint
(all false - checked with the servo test, every leg behaves the same). Offsets in `hardware.h` are the
servo command at geometric angle 0 (~73 coxa = straight out, ~83 femur = level, ~20 tibia = straight).
Out of reach (NaN) or out of travel -> the leg does not move at all.

**Coxa direction.** All six coxa servos are mounted the same way (user, servo test). The kinematics do
*not* negate one side: leg frames on -X are *rotated* 180 deg, not mirrored, and a rotation keeps the
sense of rotation - a growing IK coxa angle is counter-clockwise seen from above for every leg. So one
formula fits all legs, provided a growing servo command turns the coxa counter-clockwise seen from above.
On the robot it turns **clockwise** (servo test 2026-10-18), so `INVERT_COXA_1..6 = true` - all legs, not
one side. Offsets are unaffected (inversion does nothing at angle 0, which is all the old firmware used).

## Servo test mode (`servo-test` env)
Nothing is sent to any servo until started. On-board joystick: L/R leg 1-6, U/D joint (coxa, femur,
tibia, whole leg), PRESS start/stop a +-20 deg sweep around 72.5 deg (4 s cycle). Changing the selection
stops. Stopped servos keep their position. OLED: selection, servo channel, angle, pulse, raw button states.
Serial log on every button event. Logic in `diagnostics/servoTestLogic.h` (host tested).

The sweep uses raw servo commands (no calibration). The last U/D option, **CAL POSE**, poses all legs with
the calibration (offsets + `INVERT_*`, through `LegMath` like the kinematics): coxa 0, femur level, tibia
vertical - all six legs should look identical. Legs move one after another (0.4 s apart) to avoid the
current spike of 18 servos starting at once. A leg whose calibration would put a joint out of the servo
travel is skipped and shown as `ERR legs n`. Expected commands with the current offsets
(coxa/femur/tibia): leg 1 73/85/115, 2 73/88/112, 3 73/82/108, 4 73/80/105, 5 69/82/104, 6 79/86/108.

## Known issues / to do

- **Control loop**: `loop()` runs unthrottled and refreshes the whole OLED (~1 KB over I2C) every pass; the
  same bus carries PCA9685 and IMU. The gait needs a fixed-rate task (50 Hz) and a slower display.
- **Cross-core race**: WebSocket handler (core 0) writes `target` that `loop()` (core 1) reads - use a
  queue/mutex for gait commands.
- **Normal firmware drives all 18 servos continuously** to (1350, 0, -450) (+ joystick from the app).
- **Units**: `hardware.h` leg lengths are in 0.1 mm (270/425/890) - the simulator uses mm (27/42.5/89).
- **Leg frame**: firmware leg frame has the coxa servo centre at angle 0 for every leg; the simulator's
  front/back legs have `coxaCenter = +-45 deg`. Rotate targets by `coxaCenter` when porting.
- **`INVERT_*` flags are stored but never applied** (`INVERT_TIBIA_1 = true`). Probably a leftover -
  confirm with the servo test before removing.
- **On-board joystick inputs are high impedance.** Pins 36, 39, 35, 34 are input-only with no internal
  pull resistors (`INPUT_PULLDOWN` does nothing there), 32 is also touch pad T9. The board's pull-downs are
  weak or missing: touching the pins can register a press (known to the user, hardware issue). Buttons read
  1 only while pressed (verified with the servo test), so polarity is right. GPIO 36/39 also have an ESP32
  silicon erratum (spurious short pulses while Wi-Fi/ADC is active) that affects the interrupt-based
  `Joystick` class; the servo test polls with a 30 ms debounce instead. Hardware fix: ~10 k pull-downs.
- `RXD2/TXD2` (16/17) are Maestro leftovers and collide with LED pins 16/17 - unused.
- `util/GString.h` is GPL v3 and unused (only included in `websocket.cpp`).
- Packet ID constants defined in headers (`TokenInfoPacket.h`, `AdminRetransmissionPacket.h`) - fine
  while included in one translation unit only.
- `lib_deps` dropped `rene-mt/SH1106` and Adafruit MPU6050 (unused; display uses U8g2, IMU uses
  electroniccats/MPU6050).

## Porting the gait (plan)
Fixed-rate task -> `GaitPlanner::tick(dt, vx, vy, vz, yaw)` -> `Leg::move(foot in firmware leg frame)`.
Port `pl.siarko.robot` (geometry, frames, kinematics, `SupportPolygon`, `LegClearance`, `GaitPlanner`) to C++,
host-test it in the `native` env against values recorded from the Java implementation.
