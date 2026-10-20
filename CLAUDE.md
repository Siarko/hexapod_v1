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
cd sim && mvn test                     # 103 tests incl. randomized gait stress tests
# mvn is not on PATH here: /usr/share/idea/plugins/maven-plugin/lib/maven3/bin/mvn

# firmware
cd firmware && pio run                          # build default env (hexapod)
cd firmware && pio test -e native               # host unit tests (no board, 92 tests; sim 103)
cd firmware && pio run -e servo-test -t upload  # servo test firmware (first upload)
cd firmware && tools/sd.py push sdcard          # web app -> robot SD card over Wi-Fi (join H2S_HEX first)
cd firmware && tools/blackbox.py pull [--serial] # black box recordings -> firmware/blackbox (Wi-Fi or USB serial)
# serial: 921600 Bd since 2026-10-20 - the remote protocol works over it too (docs/firmware.md Serial link)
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
  traces, 2.3/10.8 ms mean/max per tick on the ESP32, 2026-10-20). **Keep Java and C++ in sync**, regenerate
  `test/test_gait/trace.csv` after planner changes. Smooth acceleration, feet return to neutral when idle,
  rest pose + standing up / lying down in stages (the feet never slide; user: "looks just right").
- Firmware: Linux build, servo safety layer, fixed 50 Hz loop, WebSocket commands via a 1-slot queue with
  a 500 ms timeout, OLED start menu (no servo signal until a mode is picked: Walk, Servo calibration,
  Servo test in the servo-test build; hold PRESS = menu), on-board servo calibration saved in NVS
  (recalibrated 2026-10-18 after an accident; NVS lost-save bug fixed: WiFi.persistent(false)),
  battery voltage on IO33 (calibrated +-0.03 V, OLED shows the minimum of the last second).
- Walking on the robot works (legs 1-6 clockwise from the right front): web app on the SD card with two
  joysticks, STAND UP / LIE DOWN, speed slider 20..160 mm/s, step height slider 10..40 mm (2026-10-19);
  SD card managed over Wi-Fi (`tools/sd.py`).
- Board schematic in `hardware/Schematic.pdf`; power path, UBEC (Pololu D24V150F6) documented.

Open (2026-10-19, in the proposed order):
1. Robot state for the clients + web app lock: done 2026-10-19 (`robotState` every 200 ms, see
   `docs/firmware.md` Protocol) - tested on the robot (2026-10-19).
2. Simulator <-> robot over Wi-Fi (user, 2026-10-19 - the PC is on the robot's hotspot by Wi-Fi, internet by
   cable): plan agreed - (1) servo model in the simulator: done 2026-10-19 (`docs/simulator.md` Servo model);
   (2) firmware: `telemetry` packet over the WebSocket - done 2026-10-19 (`docs/firmware.md` Protocol); (3) simulator: gait Robot + Control robot
   checkbox - done and tested on the robot 2026-10-19 (`docs/simulator.md` The robot over Wi-Fi; gamepad Y
   direction unverified); (4) record to a file + slow motion replay to calibrate
   the model against a slow motion video. Manual mode (2026-10-19): menu item + the simulator's Manual gait set
   every leg by hand (puppet) - tested on the robot 2026-10-19; then the calibration check (user: set the legs, see if
   the robot matches). The old Java plumbing: serial + WebSocket client, sends only token messages.
3. Black box on the SD card: done 2026-10-19 (`docs/firmware.md` Black box; `tools/blackbox.py`; simulator gait
   mode Blackbox) - tested on the robot 2026-10-19: recording (it found the one-tick stale command bug, gone
   after the fix), the RTC tail after `{type:"testReset"}` (RESET event appended; the records themselves only
   by the host tests - in the menu the file was up to date).
   The plan (user, 2026-10-19): a flight recorder of walking sessions for diagnosis (not
   text logs). Must not load the control loop: fixed-size binary records copied into a RAM ring buffer in
   `loop()` (a memcpy, never blocks), written to the SD by a low-priority task in 512 B-aligned blocks (SD
   writes can stall for 100+ ms); one file per session, oldest deleted when the card fills; when full the
   buffer drops records and counts them, never waits. Candidates: per tick (or every 2nd) command, pose,
   speed scale, stability margin, phases, foot targets / servo angles, tick time; events: mode / posture
   changes, stalls (speed scale ~0 > 1 s), loop overruns, battery minimum, command timeouts. Plus a host
   decoder (`tools/`, CSV / plots); maybe replay through the planner like the native trace test.
4. Fast walking on the robot after the stall fixes - tested by the user 2026-10-19: fast turning, raising the body to
   the cap (120 mm since 2026-10-19, standing up to 80 mm). Loop timing done 2026-10-19: 13 ms max, 0 overruns (`docs/firmware.md` Control loop).
5. Planner stalls: the sweep metric missed the stall the user saw at ~80 mm / full speed; with real
   displacement as the metric and the stance offset cap + no neighbour prediction while the body waits:
   2 of 6400 sweep cases (2026-10-19) - `docs/gait.md` "Stalls"; sweep: `firmware/tools/gait_sweep.cpp`.
   Fast walking (user, simulator 2026-10-19: rear legs almost straight): stance strokes centred on the
   neutral points + stance knee >= 8 deg (two commits, each with a switch to 0 = bit-identical to before).
   Speed governor (2026-10-19, `docs/gait.md`): stuck 30 -> 0 (20-120 mm), braking 19 % -> 4 % at 160 mm/s,
   mean speed at 160 mm/s 0.82 -> 0.60; shown in the web app, simulator, black box - to try on the robot.
   Tested on the robot 2026-10-19 ("walks very nicely"); the governor's limit is found one leg per tick
   (all at once overran the 20 ms tick). Joint speed limit (servos 460 deg/s): implemented, **stays off**
   (user 2026-10-19: no point, the robot works very well as it is; with the governor 400 deg/s would cap it
   at ~70 mm/s). Body height capped at 120 mm (turning stalls up there), feet >= 47 mm from the
   coxa axis, knee bent >= 1 deg. Tested on the robot 2026-10-19 (user).
6. Legs sometimes "lose strength" for a moment under load - suspected 2S battery sag + UBEC dropout;
   check with the battery minimum on the OLED (the black box will show it too); plan: 3S battery (user).
7. Gait tuning ("movements look unusual but sensible" - user): step height, swing time, longer steps for
   speed (160 mm/s straight reaches 81 %: the stroke is ~95 mm).
8. IMU (MPU6050 initialised, unused): tilt / centre of mass correction.
9. Hardware (user): ~10 k pull-downs on the joystick pins; the board is behind a USB hub on the PC
   (GenesysLogic 05e3:0610, EPROTO errors -> first upload often fails, the second works).
10. Cleanup: fewer `JSON:` serial logs while driving (20 lines/s); dead code: old `Leg` class + `math/kinematics/IK`,
   `util/GString.h` (GPL, unused), interrupt `Joystick` class, Maestro `RXD2/TXD2`.
11. `BODY_REST_HEIGHT` (20 mm) - user: rest height looks right; measure only if needed.
12. Servo limit calibration (user, 2026-10-19 - to discuss first): today only the zero of each joint is
   calibrated; the planner's only limit is the servo's travel. Calibrating each joint's safe mechanical
   min/max (stored in NVS, intersected with the travel in `limitsFromCalibration`) would keep the planner
   out of poses where parts hit each other. Problem (user): neighbouring legs, especially the middle ones,
   can hit each other by design - even while calibrating, so how to move a joint to its limits safely needs
   thought (e.g. other legs parked away first, per-leg limits that depend on the neighbours?). Gain (two
   reference angles with a template) only if the kinematics turn out inaccurate.
13. Servo feedback layer (user, 2026-10-19 - the next hexapod gets servos with encoders): an interface
   between the planner and the servos - command(angles) / state(angle, optionally load, current,
   temperature; measured or estimated). Now: PCA9685 + a model (rate limited by the datasheet speed, PWM
   latency) -> command vs estimated angle in robotState / the black box. Later: real feedback (contact
   detection, stall / overheat protection, automatic limit calibration by gently finding the end stops).
   The model exists in Java (`ServoModel`, simulator) - port to C++ with the telemetry.
14. Body roll / pitch: stage 1 done 2026-10-19 - standing still (`docs/gait.md` Body tilt; stick mode TILT
   in the web app above the right stick, in the simulator under it) - tested on the robot. Stage 2 walking
   tilted done 2026-10-20 (the planner plans in the level body frame; the tilt has priority - user; sweep: fine
   up to 90 mm, high up no reach left) - to try on the robot. IMU levelling on slopes still open. The plan (user, 2026-10-19): BodyPose gets roll + pitch, Frames become full 3D; the planner assumes
   the floor at z = -height in the body frame (neutral points, footholds, swing paths, reach) - all to review,
   Java + C++ + traces; stability: the centre of mass projection moves by height x sin(tilt). Control: a
   modifier (held button) turns the right stick into roll / pitch (web app + simulator). Base for the IMU
   levelling (8). Proposed after the black box, before the IMU; a standing-only version first is simpler.

## Next steps (agreed with the user 2026-10-20, in this order)

Robot state: the left middle leg's tibia servo died (2026-10-20: drives only towards smaller angles - one
half of its H-bridge, the pot and motor work; on a flat floor, no load - probably a faulty unit). Static
torques (computed per kg of robot at the walking neutral points, 3 feet down): femur 2.1-3.5 kg cm, tibia 0.7-2.4 kg cm
at 80-30 mm height vs 3.9 kg cm stall at 6 V - femur has little margin, tibia plenty. Spare servos ordered
(the same HD-1810MG, or Savox SV-1232MG - same size, same torque at 6 V; more torque only with HV supply ->
next robot). After the swap: recalibrate that joint's zero, move every tibia slowly through its whole range
in Manual mode (anything hitting something = a mechanical limit, item 12), then test walking tilted (stage 2,
not tried on the robot yet; TILT mode left stick walks since f24158e). New SD card since 2026-10-20 (16 GB
FAT32, the old one died); its recordings start at 00001 again - the old card's are in `firmware/blackbox/card1/`.

1. `tools/blackbox.py pull` must never overwrite a different recording: today a new card's 00001.hbb
   replaced the old card's 00001 (only name + size are compared). Identify recordings by the header (session,
   start time); on a name clash keep both.
2. Black box after a write error: on the robot (2026-10-20) the file stopped growing after 7 s (just as the
   robot stood up - servo load; power?) while the writer still counted 107 KB written, then `failed` for the
   rest of the session. Find out why `flush()` every second did not update the file size; recover after an
   error (remount, go on in a new file) instead of stopping until a reset.
3. Joint load in telemetry / robotState / the black box: the static torque per joint (planner IK + the
   robot's mass - ask the user for it), shown in the simulator (colour) - groundwork for item 13.
4. Mechanical limit calibration (item 12) - a plan to discuss first (neighbouring legs can hit each other).
5. Cleanup (item 10): dead code, fewer `JSON:` serial logs while driving.

Wi-Fi: the robot always starts its own access point `H2S_HEX` (user's decision 2026-10-18, `ALWAYS_HOTSPOT`
in `Hexapod.ino`); the client mode config on the SD card (`/config.cf`) is ignored - and gone since the card
died on 2026-10-20 (new 16 GB card, FAT32: the web app from `firmware/sdcard`, `gait/trace.csv`). Client mode, if
re-enabled, falls back to the hotspot after 20 s.
