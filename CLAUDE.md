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
cd sim && mvn test                     # 81 tests incl. randomized gait stress test
# mvn is not on PATH here: /usr/share/idea/plugins/maven-plugin/lib/maven3/bin/mvn

# firmware
cd firmware && pio run                          # build default env (hexapod)
cd firmware && pio test -e native               # host unit tests (no board, 66 tests; sim 81)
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

Done (details in `docs/`):
- Cleanup: monorepo, Maven, Processing 4.5.7 from Maven Central, assets on classpath, error handling,
  DebugOverlay leak, single geometry definition in mm (`RobotGeometry`).
- Free gait (Java, simulator default "Free") ported 1:1 to C++ (`firmware/src/gait`, bit-identical to Java
  traces, 2.1/11.4 ms per tick on the ESP32). **Keep Java and C++ in sync**, regenerate
  `test/test_gait/trace.csv` after planner changes. Smooth acceleration, feet return to neutral when idle,
  rest pose + standing up / lying down in stages (the feet never slide; user: "looks just right").
- Firmware: Linux build, servo safety layer, fixed 50 Hz loop, WebSocket commands via a 1-slot queue with
  a 500 ms timeout, OLED start menu (no servo signal until a mode is picked: Walk, Servo calibration,
  Servo test in the servo-test build; hold PRESS = menu), on-board servo calibration saved in NVS
  (recalibrated 2026-10-18 after an accident; NVS lost-save bug fixed: WiFi.persistent(false)),
  battery voltage on IO33 (calibrated +-0.03 V, OLED shows the minimum of the last second).
- Walking on the robot works (legs 1-6 clockwise from the right front): web app on the SD card with two
  joysticks, STAND UP / LIE DOWN, speed slider 20..160 mm/s; SD card managed over Wi-Fi (`tools/sd.py`).
- Board schematic in `hardware/Schematic.pdf`; power path, UBEC (Pololu D24V150F6) documented.

Open (2026-10-18):
1. Planner stalls: fixed 2026-10-19 except fast turning (14 of 6400 sweep cases, all 0.6 rad/s at
   >= 80 mm/s) - `docs/gait.md` "Stalls"; sweep: `firmware/tools/gait_sweep.cpp`. Body height capped at
   110 mm (`maxBodyHeight`), feet >= 47 mm from the coxa axis (`minFootRadius`). To test on the robot.
2. Legs sometimes "lose strength" for a moment under load - suspected 2S battery sag + UBEC dropout;
   check with the battery minimum on the OLED; plan: 3S battery (user).
3. `BODY_REST_HEIGHT` (20 mm) - user: rest height looks right; measure only if needed.
4. Check the loop timing (`loop ... over ...`) on the OLED while walking fast.
5. Gait tuning ("movements look unusual but sensible" - user): step height, swing time, ...
6. IMU (MPU6050 initialised, unused): tilt / centre of mass correction.
7. Steam Deck / desktop app: robot state + gamepad control (the Java app does not send controlUpdate yet).
8. Hardware (user): ~10 k pull-downs on the joystick pins; the board is behind a USB hub on the PC
   (GenesysLogic 05e3:0610, EPROTO errors -> first upload often fails, the second works).
9. Cleanup: fewer `JSON:` serial logs while driving (20 lines/s); dead code: old `Leg` class + `math/kinematics/IK`,
   `util/GString.h` (GPL, unused), interrupt `Joystick` class, Maestro `RXD2/TXD2`.

Wi-Fi: the robot always starts its own access point `H2S_HEX` (user's decision 2026-10-18, `ALWAYS_HOTSPOT`
in `Hexapod.ino`); the client mode config on the SD card (`GALAKTYKA_KURVIX`) is ignored. Client mode, if
re-enabled, falls back to the hotspot after 20 s.
