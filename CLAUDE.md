# Hexapod - project notes

Six-legged robot. Recovered in 2026-10 after a few years; originally written on Windows.
The user talks in Polish; code, comments, commits and docs are in English.

## Layout

| Path | What |
|---|---|
| `sim/` | Simulator + future control app (Java 17+, Processing 4.5, Maven). Target: Steam Deck / any Linux with a gamepad |
| `sim/src/main/java/pl/siarko/robot/` | **Portable core** - geometry, kinematics, frames, `gait/GaitPlanner`. No Processing, no per-tick allocations; will be ported to C++ for the ESP32 |
| `sim/src/main/java/pl/siarko/sketch/` | Processing app: rendering, GUI (`uiLib`), input, old gaits |
| `firmware/` | Robot control board firmware: ESP32 (custom board, WROOM-32D), Arduino framework, PlatformIO |
| `hardware/` | PCB fabrication files (Gerber, NC drill), board photos. `boards/**` kept byte-for-byte (`-text`) |
| `docs/` | Detailed docs: `gait.md`, `firmware.md`, `simulator.md` |

## Commands

```sh
# simulator (JDK 21 used in IntelliJ; JDK 17+ works)
cd sim && mvn compile exec:java        # run
cd sim && mvn test                     # 73 tests incl. randomized gait stress test
# mvn is not on PATH here: /usr/share/idea/plugins/maven-plugin/lib/maven3/bin/mvn

# firmware
cd firmware && pio run                          # build default env (hexapod)
cd firmware && pio test -e native               # host unit tests (no board, 65 tests; sim 78)
cd firmware && pio run -e servo-test -t upload  # servo test firmware (first upload)
cd firmware && tools/sd.py push sdcard          # web app -> robot SD card over Wi-Fi (join H2S_HEX first)
```

## Rules and preferences

- Linux only, Windows will never be used again - drop Windows-specific things freely.
- `sim/.../sketch/uiLib` was work in progress: only targeted fixes there, don't delete or restructure.
- Gait/robot core code must stay portable: plain float math, no Processing, no allocations in `tick()`,
  deterministic `tick(dt)`. Units: **mm, radians, seconds** everywhere in `sim/`.
- Firmware: the user chose the Arduino framework on purpose (familiar tech, limited scope) - don't push
  ESP-IDF. It is meant as a reusable "driver" that could serve another hexapod.
- Hotspot password in `firmware/src/util/Config.h` may stay in git (user's decision).
- Safety before features on real hardware: never send unchecked servo commands; ask before changing
  behaviour that moves physical servos differently (e.g. the unused `INVERT_*` flags).
- **Never rely on the feet sliding on the floor** (user, 2026-10-18): big height changes go in stages with
  steps in between, loaded legs stay close to the body, far poses are reached only unloaded.
- Verify sim rendering changes with screenshots (grim + hyprctl, see `docs/simulator.md`).
- Commit each logical step separately.

## Status (2026-10-18)

Done:
- Cleanup: monorepo, Maven, Processing 4.5.7 from Maven Central, assets on classpath, error handling,
  DebugOverlay leak, single geometry definition in mm (`RobotGeometry`).
- Free gait in the simulator (default gait "Free"): walks in any direction, turns, changes height,
  avoids leg collisions. See `docs/gait.md`.
- Firmware builds on Linux; servo safety layer (NaN/range); servo test mode (`servo-test` env).
- Start menu on the OLED (no servo signal until a mode is picked): Walk, Servo calibration (+ Servo test
  in the servo-test build); hold PRESS 1.5 s = back to the menu.
- Servo calibration on the robot (menu): walk through 18 joints, adjust
  with U/D, PRESS saves to NVS + prints `hardware.h` lines to serial. See `docs/firmware.md`.
  2026-10-18: legs broke in an accident, parts reprinted, horns re-seated, recalibrated (values in hardware.h + NVS).
- Firmware `loop()` at a fixed 50 Hz, WebSocket commands through a 1-slot queue with a 500 ms timeout,
  OLED sent one row per tick. Not yet verified on the robot (tick timing on the status screen).

Next (agreed order):
1. ~~User flashes `servo-test` and checks the servos~~ - flashed 2026-10-18 (board on /dev/ttyUSB0, CP2102),
   boots fine (SD, IMU OK), user: "everything looks good so far" with raw (uncalibrated) sweeps.
   All legs behave the same; every coxa turns clockwise for a growing command -> `INVERT_COXA_1..6 = true`.
   Buttons read 1 only while pressed, but the joystick pins are high impedance (touching them can trigger -
   hardware, known). Recalibrated after the accident (2026-10-18).
2. ~~Firmware: fixed-rate 50 Hz control loop, commands from WebSocket via a queue~~ - check the tick
   timing on the robot.
3. ~~Port `GaitPlanner` to C++~~ - `firmware/src/gait`, bit-identical to Java traces, 2.1/11.4 ms per tick
   on the ESP32. **Keep Java and C++ in sync**, regenerate `test/test_gait/trace.csv` after planner changes.
   Hooked into the loop (`control/gaitDriver.h`), leg positions set (1-6 clockwise from the right front).
   First walk: robot on the stand.
4. Planner stalls (livelock) when walking >= 60 mm/s while turning - see `docs/gait.md`, "Known limit".
   Max speed raised to 160 mm/s at the user's request (2026-10-18). On the robot (user): stalls seen, none
   permanent, usually freed by lowering the body. Some legs sometimes "lose strength" for a moment and
   recover - suspected supply voltage sag under load (not verified; measure the +6V servo rail while
   walking; servos run from a 6 V UBEC, Pololu D24V150F6 - on 2S it drops out with the battery; plan: 3S).
   Battery sense on IO33 wired (battery + -> H1 pin 6), calibrated (+-0.03 V, 7.0-8.4 V), on the OLED
   (walk: voltage + minimum of the last second) - use it to check the "legs losing strength" sags.
   Walking on the robot works: web joysticks, START/STOP, speed slider 20..160 mm/s.
   NVS: calibration save said SAVED but the entry was erased later - NVS nearly full of Wi-Fi entries;
   fixed with WiFi.persistent(false) + read-back check (docs/firmware.md). Values are in hardware.h.
5. ~~Return to the neutral pose when idle~~ - `settleLegs` (Java + C++, trace regenerated).
   ~~Smooth acceleration, rest pose / stand up / lie down~~ (web STAND UP / LIE DOWN). Walk mode starts
   lying down. `BODY_REST_HEIGHT` (20 mm) still to be measured on the robot.
6. Later: IMU (tilt/COM correction), Steam Deck app shows robot state + sends control only,
   gait tuning ("movements look unusual but sensible" - user).

Wi-Fi: the robot always starts its own access point `H2S_HEX` (user's decision 2026-10-18, `ALWAYS_HOTSPOT`
in `Hexapod.ino`); the client mode config on the SD card (`GALAKTYKA_KURVIX`) is ignored. Client mode, if
re-enabled, falls back to the hotspot after 20 s.
