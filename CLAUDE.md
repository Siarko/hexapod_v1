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
| `docs/` | Detailed docs: `gait.md`, `firmware.md`, `simulator.md`; `cleanup.md` = the cleanup working list; `quadruped-plan.md` = the four legs plan; `levelling-plan.md` = body levelling with the IMU; `uilib.md` = the GUI library's known limitations (fix them in the library, no app workarounds) |

## Commands

```sh
# simulator (JDK 21 used in IntelliJ; JDK 17+ works)
cd sim && mvn compile exec:java        # run
cd sim && mvn test                     # 165 tests incl. randomized gait stress tests
cd sim && tools/simctl.py launch       # simulator with the control port: drive / inspect it (docs/simulator.md)
# simctl.py: legs (JSON dump), pause / step N / reset (repeatable), camera yaw= pitch=, render PATH WxH --schematic
cd sim && tools/robot.py state         # the robot from the CLI (serial; --wifi): mode walk|manual|menu, take/free, watch...
cd sim && tools/robot.py ls / -h       # its SD card over either link: get/put/rm/mkdir/push/pull, blackbox list|pull
cd sim && tools/robot.py press down press --screen out.png   # the on-board joystick + the OLED's picture (screen)
cd sim && tools/robot.py memtest run all --keep-going      # memory tests on the board (USB, servo battery off; ~30 min)
cd sim && tools/gaitrun.py --quad vy=110,yaw=0.4,t=20   # the planner without a window: scenario -> summary / --csv
cd sim && tools/quadsweep.py --list               # four legs: grid / random / black box replays -> jams, unsettled feet
# mvn is not on PATH here: /usr/share/idea/plugins/maven-plugin/lib/maven3/bin/mvn

# firmware
cd firmware && pio run                          # build default env (hexapod)
cd firmware && pio test -e native               # host unit tests (no board, 255 tests; the OLED screens drawn with U8g2)
cd firmware && pio run -e servo-test -t upload  # servo test firmware (first upload)
cd firmware && tools/sd.py push sdcard          # web app -> robot SD card over Wi-Fi (join H2S_HEX first)
cd firmware && node tools/webapp_test.js        # the web app's checks without a browser (+ OLD_main.js: compare)
cd firmware && tools/trace_gate.py --sweep      # planner changes: the six legs traces + sweep must not change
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
  behaviour that moves physical servos differently (e.g. the `inverted` flags in `Board::LEGS`).
- **Never rely on the feet sliding on the floor** (user, 2026-10-18): big height changes go in stages with
  steps in between, loaded legs stay close to the body, far poses are reached only unloaded.
- Test firmware changes yourself (user, 2026-10-24): flash (no need to ask), then drive the board from the simulator
  in Control robot mode (`simctl.py`: connect, Control robot, mode, sticks; `robot.py` state / black box) - with the
  servo power unplugged nothing moves, the Robot view shows the commanded legs from the telemetry. The user does the
  final tests on the powered robot only.
- Verify sim rendering / UI changes with screenshots and the control port (`sim/tools/simctl.py`; never
  system-level input injection - it can hit the user's other windows).
- Commit each logical step separately.
- After bigger firmware changes run the memory tests on the board (`robot.py memtest run all`, docs/simulator.md Memory
  tests; user, 2026-10-31): one Wi-Fi client must always work in a Wi-Fi mode - the critical path.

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
6. Legs sometimes "lose strength" for a moment under load - done 2026-10-22: with another 2S battery the
   problem is gone (user) - it was the old battery's voltage; plan: 3S battery anyway (user).
7. Gait tuning ("movements look unusual but sensible" - user): step height, swing time, longer steps for
   speed (160 mm/s straight reaches 81 %: the stroke is ~95 mm).
8. IMU (MPU6050): tilt / centre of mass correction. Exploring since 2026-10-25 (user; dance on six legs postponed):
   read every tick, the mounting measured, the up vector (any orientation: tilt, upright / tipped / upside down),
   level calibration (Calibrate IMU in the simulator, NVS), in robotState / telemetry / the black box and the simulator
   (white commanded vs cyan measured outline) - `docs/firmware.md` IMU. Two fixed bugs halved the angles (the DMP's
   rate, the library's accelerometer calibration). Body levelling done 2026-10-25 (`docs/levelling-plan.md`: LEVEL
   toggle, the integrator in `control/bodyLevel.h`; stage 2: the floor's slope into the planner's stability checks,
   `setFloorSlope`) - tested on the robot on a hand-tilted board: "tilts nicely on a sloped surface" (user). The tip
   cut (servos off when tipped) exists but is off (`TIP_CUT_ENABLED`): the servos hold without a signal - needs the
   UBEC's EN pin. The IMU is read on core 0 (`imuTask`). Open: the gyro's boot calibration has no stillness check
   (00066: the robot moved at power on? 46 deg wrong for 107 s); linear acceleration in the black box (no free bytes).
9. Hardware (user): ~10 k pull-downs on the joystick pins; the board is behind a USB hub on the PC
   (GenesysLogic 05e3:0610, EPROTO errors -> first upload often fails, the second works).
10. Cleanup: done 2026-10-20 - dead code removed (old `Leg` class + IK, vectors, `GString.h`, interrupt
   `Joystick` class, `RXD2/TXD2`), the `JSON:` echo of received packets on the serial port removed.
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
   up to 90 mm, high up no reach left) - tested on the robot 2026-10-22: "walks tilted very nicely" (user).
   IMU levelling on slopes still open. The plan (user, 2026-10-19): BodyPose gets roll + pitch, Frames become full 3D; the planner assumes
   the floor at z = -height in the body frame (neutral points, footholds, swing paths, reach) - all to review,
   Java + C++ + traces; stability: the centre of mass projection moves by height x sin(tilt). Control: a
   modifier (held button) turns the right stick into roll / pitch (web app + simulator). Base for the IMU
   levelling (8). Proposed after the black box, before the IMU; a standing-only version first is simpler.
15. Quadruped mode (user, 2026-10-22): front legs up and forward, crawl on four (`docs/gait.md` Quadruped mode).
   Java done and liked in the simulator ("works nicely") - walks every way at 40-100 mm. Ported 2026-10-22: C++
   planner (traces bit-identical incl. quadruped scenarios), `controlUpdate.quadruped`, robotState posture /
   `quadruped`, web app button 4 LEGS / 6 LEGS, simulator checkbox sends it - tried on the robot 2026-10-22: "works
   exactly as I wanted" (sways a bit, servos work harder, the centre of mass not ideal). Dance on four legs done
   2026-10-22 (claws + body to a tempo, the tilt leans it; web app DANCE + tempo) - tested on the robot 2026-10-22
   ("dances great"). 2026-10-24: the reactive crawl jammed (B28) -> a periodic crawl (`docs/quadruped-plan.md`; harness
   `sim/tools/quadsweep.py`: no jam in its envelope 40-75 mm, walking tilt <= 5 deg; 18 mm/s, turning 0.13 rad/s) - to try
   on the robot. Later: use the raised legs (waving,
   reaching onto an obstacle), the real centre of mass with the legs up (two scales), 2-leg gaits (IMU?).
16. Faster standing up and lying down (user, 2026-10-22): done 2026-10-22 - 20 -> 50 mm 6.3 -> 3.7 s, -> 80 mm
   8.8 -> 4.9 s (`docs/gait.md` Postures) - tested on the robot 2026-10-24 (user: everything looks right).
17. Code cleanup (user, 2026-10-22): `GaitPlanner` is >3000 lines - "not good code"; split it into readable,
   logically sensible pieces (Java and C++ alike, traces stay bit-identical). Whole-code review done 2026-10-22:
   **`docs/cleanup.md`** is the working list (findings with ids, rules, plan, progress log) - read it first and update
   it with every cleanup commit. Order: bugs, dead code, parity harness, planner split, simulator app, firmware.
18. Dance mode on six legs too (user, 2026-10-22) - after the four legs one (body moving to the beat, tilt).
19. Black box recordings in the simulator's GUI (user, 2026-10-24): list the recordings on the connected robot (Wi-Fi or
   serial, whichever link is up) and download them, then open one in Blackbox mode - no `robot.py` / `blackbox.py`
   needed. Building blocks exist in the CLI: `pl.siarko.cli.files` (`RobotFiles` over `HttpFiles` / `SerialFiles`,
   `Recordings` - the pull rules: known by the header id, never overwrites, `00001-1.hbb`), `/api/blackbox` and the
   serial `blackboxList` give start time, length, size and which one is being recorded. Decided (user, 2026-10-24): in
   the Blackbox mode's file picker (a "on the robot" section); while downloading the link only downloads - no
   telemetry / robotState streaming meanwhile (a progress bar), then streaming again; only complete recordings (the
   one being recorded is not offered). Done 2026-10-24 (`docs/simulator.md` Replay, From robot).
20. A label at the top edge of the simulator's window: what the 3D view shows - the local simulation (Free / Manual), the
   robot's stream (Robot, with the link: Wi-Fi / serial) or a recording (Blackbox, its file) - today it has to be
   guessed (user, 2026-10-24). Done 2026-10-24 (`docs/simulator.md` Mode list).
21. Firmware rewrite in Rust (user, 2026-10-25, after B31 - the web server's memory problems on the ESP32): on the list,
   to discuss first - the Arduino framework was the user's deliberate choice (2026-10-18); what Rust would and would not
   change (the ESP32's ~45 KB of heap, the Wi-Fi stack, the web server library) is part of that discussion.
22. Settings on the robot (user, 2026-10-27): done 2026-10-27 - the OLED UI toolkit (`firmware/src/ui/`: screen stack,
   list with a scrollbar, inline edit, checkbox, dialog, toast, busy, keyboard with all printable ASCII; host tested with
   U8g2's own rendering), settings in NVS (`firmware/src/settings/`): Wi-Fi (hotspot / network, scan, QR code), battery
   (2S / 3S, low threshold), display (brightness, sleep), Info, reset - `docs/firmware.md` OLED UI + Settings. Tested on
   the board (servos unpowered); the user's network joined (192.168.1.47, `hexapod.local` via mDNS), Wi-Fi > Status with
   the link's details, a screen saver (a turning hexagon). Remote editing done 2026-10-27: the simulator's Robot settings
   panel (`docs/simulator.md`), `robot.py settings [--show] | set KEY=VALUE | scan`, protocol `settings*` / `wifiScan`
   (passwords only to the token holder). Later: the web app, more settings (controller lost timing, LEVEL default, black
   box, self-repair). Status LEDs done 2026-10-27 (`docs/firmware.md` Status LEDs): the boot's stages (red setup, green 1
   I2C, green 2 storage, yellow the rest; a fault blinks 4 Hz) for 2 s, then live (yellow pulse / servos driven, green 1
   Wi-Fi, green 2 the controller, red problems). Bluetooth gamepad done 2026-10-27 (`docs/firmware.md` Gamepad): Settings >
   Connection (was Wi-Fi) mode hotspot / wifi / bluetooth / disabled - Wi-Fi or Bluetooth, never both, a change to or from
   bluetooth restarts the board (the memory is chosen at boot); NimBLE, pairing on the OLED, the Xbox (BLE firmware 5.17)
   and the Steam Controller 2026 reports, the buttons like the web app. The user's Xbox pad paired (2026-10-27); Gamepad > Input
   (what the pad sends), Gamepad > Buttons (every action rebound from the pad, per pad name in NVS) - the user drives
   with it (servos unpowered first). Memory work (2026-10-31, `docs/firmware.md` Memory; the memory tests `robot.py
   memtest`): hotspot page loads never sent a file (a file waits for 20 KB free; 12-15 KB were left since NimBLE) and a
   few requests starved the Wi-Fi - now ~86 KB free in the menu, ~56 walking, every critical scenario passes (task stacks
   cut, the black box's queue only while recording and 3 s, FatFs 3 files, no mDNS in hotspot mode, seldom used buffers on
   demand); `robot.py memreport` (each start step's cost); configuration exports on the SD card (`robot.py settings
   export|import|exports`: settings, servo offsets, pads' buttons); the flash at 80 MHz QIO (the planner's tick 12 -> 5.4 ms).

## Next steps (agreed with the user 2026-10-20, in this order)

Robot state: the left middle leg's tibia servo died (2026-10-20: drives only towards smaller angles - one
half of its H-bridge). Cause found by the user: a second horn screw, too long, screwed into the servo case
and loaded every move (one direction drew 0.5 A vs 0.2 A, burned the P-MOSFETs). Replaced 2026-10-22 and
recalibrated; the user then re-seated horns on other legs too (end positions differed between legs) - much
better. **Horn screws must not reach the servo case.** Static
torques (computed per kg of robot at the walking neutral points, 3 feet down): femur 2.1-3.5 kg cm, tibia 0.7-2.4 kg cm
at 80-30 mm height vs 3.9 kg cm stall at 6 V - femur has little margin, tibia plenty. Spare servos ordered
(the same HD-1810MG, or Savox SV-1232MG - same size, same torque at 6 V; more torque only with HV supply ->
next robot). After the swap: recalibrate that joint's zero, move every tibia slowly through its whole range
in Manual mode (anything hitting something = a mechanical limit, item 12), then test walking tilted (stage 2,
not tried on the robot yet; TILT mode left stick walks since f24158e). SD card: the old card is back in the
robot and fine (it did not die - 2026-10-20, 4 min on today's firmware without an error); the new 16 GB card
is healthy in the PC but fails in the robot every 5-90 s (garbled SPI status answers) - don't use it there.
The old card's recordings are in `firmware/blackbox/card1/`, the new card's (00001-00014) in `firmware/blackbox/`.

1. Done 2026-10-20: `pull` never overwrites a different recording (random id in the header, 00001-1.hbb).
2. Done 2026-10-20: black box write errors detected (the size on the card after each flush), the card
   remounted, the recording goes on in a new file; the cause was the new card (docs/firmware.md Black box).
3. Done 2026-10-20: joint load (static torque, % of stall) in the simulator only - computed from the
   telemetry / black box data (user: no point loading the ESP32); `docs/simulator.md` Joint load.
4. Mechanical limit calibration (item 12) - postponed (user 2026-10-22: re-seating the horns fixed what
   prompted it). The plan for later, discussed 2026-10-22:
   - Servo model today: `servo = offset + direction * angle`, one scale for all 18 servos (145 deg over
     750-2250 us); the zero calibration fixes one point only. A servo whose real scale differs is right at
     the reference pose and wrong towards the ends. The PCA9685's internal oscillator (25 MHz nominal,
     23-27 real, never measured / corrected with `setOscillatorFrequency`) scales all its pulses the same;
     coxa + tibia of firmware leg 6 run on the ESP32 LEDC (exact clock). Test: `ref` / femur +-30 / tibia
     +-30 poses in manual mode, phone inclinometer, scale = difference / 60 deg.
   - If the scale differs: two-point calibration per joint (offset + scale; known angles with a template /
     inclinometer), a third point shows non-linearity.
   - Then limits: min / max per joint in geometric angles (survive a re-zero), stored as the contact
     point, a margin in code; intersected with the servo travel; used by the planner and manual mode;
     in NVS, the black box header, the simulator. Coxa: own limit with the neighbours swung away;
     neighbour-neighbour collisions = a pair constraint in the planner, later.
   - UI: OLED mode "Servo limits" (L/R joint, U/D jog slowly, PRESS marks the limit on that side) and a
     simulator calibration mode (click a joint in 3D; zero, scale, limits; arcs of the allowed range;
     robot-side checks of every command), logic shared in `calibrationLogic.h`.
5. Done 2026-10-20: cleanup (item 10).

Wi-Fi (since 2026-10-27): from the robot's settings (NVS, the OLED's Settings > Connection, `docs/firmware.md` Settings) -
the hotspot `H2S_HEX` by default, or a network (the hotspot again when it can't be joined in 20 s). PRESS held at power on
restores the default hotspot. The `/config.cf` on the SD card is gone.
