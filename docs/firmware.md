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
| `gait-bench` | as `hexapod` + `-D GAIT_BENCH` | gait planner timing on the ESP32, no servos |
| `native` | host gcc + Unity | builds `src/gait/` (double math); tests include headers directly |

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
| `Hexapod.ino` | setup (LEDs = init progress, SD config, IMU, web task on core 0, servo calibration), 50 Hz `loop()`: the inputs (`Control::Channels`), `RobotController`, servos, telemetry, robotState, black box, OLED |
| `control/` | `command.h` (remote input, clamping, timeout - host tested), `channels.h` (loop <-> web side: command / mode / manual pose / robotState mailboxes, the telemetry FIFO), `commandMailbox.h`, `manualPose.h`, `controlLoop.h` (fixed rate + timing stats), `stateSnapshot.h` (robotState from the gait / battery), `robotController.h` (walk / manual / back from manual / controller lost - one tick in, servo commands, mode request and log events out; host tested), `controllerWatchdog.h` |
| `hardware/displayPager.h` | sends the OLED buffer half an 8 px row per tick, only the changed pieces, drawing in a tick of its own; walking a frame per 17 ticks, the menu / settings a frame per 2 ticks and up to 4 pieces a tick |
| `hardware/boardConfig.h` | this robot (namespace `Board`, was `hardware.h` until 2026-10-24): pins, LEDs, servo pulses / PCA address, per leg (`LEGS`) channels + default offsets + `inverted`, leg positions `LEG_AT`, battery sense, body heights |
| `hardware/servo.*` | 16 servos on PCA9685 (I2C 0x40) + 2 on ESP32 LEDC (servo 16 -> GPIO 25, 17 -> GPIO 26), 50 Hz |
| `hardware/servoMath.h` | angle -> pulse -> 12-bit ticks; range check (host tested) |
| `leg/legMath.h` | geometric joint angles -> servo angles with per-servo offsets; rejects the whole move if invalid |
| `math/` | `Vector3F` (the IMU's angles) |
| `hardware/imu/` | MPU6050 with DMP (yaw/pitch/roll) |
| `hardware/joystick.*` | on-board 5-way switch (interrupts) |
| `web/` | `remoteCommands.h` / `remoteMessages.h` (the protocol's JSON in / out, host tested), `network.cpp` (the web task: Wi-Fi, the HTTP server, packet handlers -> `control/channels.h`, robotState / telemetry / servo limits out), WebSocket `/ws` with JSON packets, files from the SD card, SD file API (`fileApi.*`) |
| `sdcard/` | contents of the robot's SD card (web app: `index.html`, `style.css`, `assets/js/main.js`, joy.js MIT) |
| `tools/webapp_test.js` | the web app without a browser (stub DOM / WebSocket / joysticks): a scenario's checks; with another `main.js` as the argument, every sent command and shown text compared (`node tools/webapp_test.js`) |
| `tools/sd.py` | SD card over Wi-Fi from the computer |
| `settings/` | the robot's settings in NVS (`settings.h` values + validation, `settingsStore.*`) and their OLED screens (`settingsScreens.*`) - see Settings below; `util/Config.h` / `/config.cf` on the SD card are gone (2026-10-27) |
| `ui/` | the OLED UI toolkit (2026-10-27): `Canvas` over U8g2's C API, a screen stack, list / dialog / busy / text screens, the keyboard, `FramePieces` (the display's changed pieces) - see OLED UI below |
| `web/link.h` | the Wi-Fi link from the settings: hotspot or a network (the hotspot when it can't be joined), the scan, the state for the Info screen |
| `gamepad/` | the Bluetooth gamepad (bluetooth mode): `padReports.h` (the Xbox / Steam reports, host tested), `padMapping.h` (the buttons -> the commands, host tested), `padLink.h` (its state), `bluetoothPad.*` (NimBLE: pairing, reconnecting, the reports) |
| `hardware/legConfig.*` | servo channels per leg, current calibration (`Board::LEGS` defaults overridden by NVS) |
| `diagnostics/` | on-board joystick + OLED: the menu (`boardUi`), servo calibration (every build), servo test (`servo-test` build), the walk / manual screens (`walkScreens`) |

### Protocol (WebSocket, JSON `{type, data}`)
- `screen` (any client, 2026-10-27): the answer `{type:"screen", data:{w:128, h:64, bits}}` - bits: base64 of the
  OLED's buffer (8 rows of 128 bytes, bit 0 = the top pixel), copied after the next frame is drawn (`web/screenShot.*`).
- `ui` (any client, 2026-10-31, `robot.py ui`): the OLED's top screen as text - `{type:"ui", data:{mode, kind:
  list|text|dialog|busy|keyboard|screen|mode, title, selected, editing, toast, total, asleep, rows:[{label, value,
  greyed}], truncated}}` (`Screen::describe`, `ui/description.h`): a Ui::Description allocated for the request only,
  filled by the loop after a frame, sent by the web task from the screenshot's buffer (rows that don't fit left out:
  truncated); asleep = the screen saver is on (its first button only wakes the display). Scripts (the memory tests)
  navigate the settings by the rows' labels.
- `button` `{button: up|down|left|right|press|longPress}` (controlling client): as the on-board joystick, one a tick.
- Settings (2026-10-27, `web/remoteSettings.*`; the keys are the NVS keys of `Settings::spec`):
  `settingsGet {}` (any client) -> `settings {values:{wifiMode: hotspot|wifi|bluetooth|disabled, apName, apChannel, netName, hostname,
  cells, lowCellMv, brightness, sleepMin, apPass?, netPass?}, secrets, editable, reason, link:{state, name, ip, host,
  rssi}}` - the passwords only to the control token holder; `settingsSet {values:{any subset}}` (the token holder or a
  client taking a free token) - all or nothing, a bad one answered at once `settingsResult {ok:false, key, error: the
  rule}`; accepted in the menu or lying down in walk mode (`editable` / `reason` say), saved like on the OLED, a Wi-Fi
  field restarts the Wi-Fi; `settingsResult {ok, key, error, wifiRestart, boardRestart}` then a fresh `settings`
  (`boardRestart`: the mode changed to or from `bluetooth` - the board restarts ~1.5 s later). `wifiScan {}` (token)
  -> `wifiScan {state: done|failed, networks:[{name, rssi, secured}]}` after the scan (~8 s).
- Configuration exports (2026-10-31, `robot.py settings export|import|exports`): `settingsExport {name}` (token) writes
  `/config/<name>.json` on the SD card (`web/configFile.h`; .part + rename) -> `settingsExportResult {ok, name, error}`:

  ```
  {"format": "hexapod-config", "version": 2,
   "settings": {every setting, the passwords too},
   "servoOffsetsDeg": [[coxa, femur, tibia] x 6, firmware legs 1-6],
   "pads": [{"name": "<pad name>", "buttons": {"walkForward": "LY+", "stand": "A", "dance": "-", ...}}]}
  ```

  The pads: every stored profile (Gamepad > Buttons), keys `Pad::slotKey`, values `Pad::sourceName` (`-` = not bound).
  The IMU's level is not exported (it is calibrated again at every start). `settingsImport {name}` (token) reads it
  back, all or nothing (`Remote::configFromJson`): every section optional (a version 1 file = settings only), the
  settings any subset over the current ones (the settingsSet path: restarts as needed), a pad's missing buttons = its
  defaults, pads not in the file keep their profiles, a pad with only default buttons = its profile removed. The servo
  offsets and pads are taken over by the control loop (`RemoteSettings::applyImport`) and only in the menu (no servo
  driven) - elsewhere the whole import is refused -> `settingsResult` + `settings`; `settingsExports {}` (anyone) ->
  `settingsExports {names}`. Names 1-24 of `A-Z a-z 0-9 _ -`. Edit an export on the PC with `robot.py get / put`. The
  memory tests back the configuration up this way.
- `memReport {}` (anyone, `robot.py memreport`) -> `{staticB:{data, bss}, steps:[{name, freeB, costB}]}` - Memory below.
- `controlUpdate`: `{joyLeft:{x,y}, joyRight:{x,y}, maxSpeed, active, time, tilt}` (axes -100..100, clamped on arrival;
  `active` = stand up / lie down, missing = lie down;
  `maxSpeed` = walking speed at full stick in mm/s, clamped to 20..160 by `GaitDriver`, missing = 160;
  `stepHeight` = foot lift in mm, clamped to 10..40, missing = the planner keeps its value; `tilt` = stick
  mode TILT (2026-10-19): the right stick's deflection is the body's roll (x: right = the right side down) and
  pitch (y: forward = the front down), full = 20 deg, released = level; the left stick does nothing then; the
  body tilts only standing still with every foot down, any motion levels it first - `docs/gait.md`).
  `robotState` (walk mode) has `roll` / `pitch` in degrees. `quadruped` (2026-10-22, missing = no): the front
  legs up, walking on the other four (`docs/gait.md` Quadruped mode) - applied once standing, LIE DOWN leaves it
  (the legs go down first); like `active` a state, sent with every command (web app button 4 LEGS / 6 LEGS,
  simulator checkbox Four legs while controlling; both take the robot's state over when they start). `dance` +
  `tempo` (bpm, 60-160, missing = 120): on four legs the claws and the body move to the beat on the spot, the
  right stick tilts (`docs/gait.md` Quadruped mode, Dance); `robotState.dancing`; black box flag 128.
  The remote must keep sending (>= 5 Hz) while it controls: a command older than 500 ms counts as a
  centred joystick. The web app on the SD card (`sdcard/`) sends it every 50 ms, the simulator too.
  **Controller lost** (2026-10-24, cleanup B26, `control/controllerWatchdog.h`): in walk / manual mode, once
  something came from the controller in this session, nothing fresh (a command; in manual a pose) for 10 s -> the
  robot lies down (from manual the legs step back to the gait first; four legs mode left), then goes to the menu
  (standing, the servos would keep working). Latched: a controller back while it lies down does not stand it up -
  pick Walk again. Lying down not done in 20 s -> the menu anyway (servos hold). The lost controller's token is freed
  too (2026-10-24 - a serial client never disconnects, its token locked the phone out). OLED "controller lost: down",
  black box event `controllerLost`. A robot nobody took over in this session stays as it is. The phone's screen off =
  lost too (the web app stops sending).
- `robotState` (robot -> every client, `control/robotState.h`, `web/remoteMessages.h`): every 200 ms to the controller,
  the simulators and the serial link, once a second to the other WebSocket clients (observers - 2026-10-26, B32: less
  for the Wi-Fi to carry). At most 3 WebSocket clients (`Websocket::MAX_WS_CLIENTS`): the web task closes the extra
  ones - the oldest observer first (close code 1008 "too many clients", black box link event 6), never the controller:
  `{mode, accepts, startsInMs?, gaitStarted?, posture?, height?, speedScale?, control?, battery,
  batteryMin?, batteryLow?, loopMs, overruns}`. mode: `menu` / `walkStarting` / `walk` / `calibration` /
  `servoTest`; `accepts` = the remote's sticks and STAND UP / LIE DOWN do something (walk mode, gait
  started); posture: `resting` / `standingUp` / `standing` / `lyingDown` / `raisingLegs` / `loweringLegs` (walk mode
  only), `quadruped` - the front legs are up (walk mode); `stepHeight` /
  `maxStepHeight`: foot lift now and the highest the servos allow at this body height (walk mode, updated
  every 10 ticks while standing); `governor` - the speed governor's share of the command (walk mode,
  1 = not limited; the web app says "limited to ~N mm/s - the legs can't keep up" under the speed slider);
  `controller` (2026-10-23) - who holds the control token: `serial` / `simulator` / `app` / `gamepad` (Bluetooth) / `none` (the web app
  locks its controls with the reason while the serial link, the simulator or another page drives); battery `null`
  if unknown. The control loop posts a plain struct every tick (1-slot queue, `control/mailbox.h`); the web
  task formats and sends it - no JSON or allocation in the control loop.
- Web app: two joysticks, STAND UP / LIE DOWN (`active`), max speed slider 20..160 mm/s (default 80,
  remembered), step height slider 10..40 mm (default 15, remembered; sends at most `maxStepHeight` and says
  so - the slider keeps the wish for a lower or higher body), compact layout for phones in landscape, status line (posture, height, battery; LOW in red). **Locked** (overlay with the reason,
  sticks and button blocked, nothing sent) while not connected, no `robotState` for 1 s (3 s while it only observes), or the robot is
  not in walk mode ("pick Walk in the robot's menu", calibration running, ...). While locked the button
  goes to off; on unlocking it shows the robot's real posture - so a page opened or reloaded while the
  robot walks does not make it lie down.
  Until 2026-10-18 the page sent `{type:"webapp", joyLeft, joyRight}` (no `data` wrapper, joy.js values as
  strings, only on change) which the firmware never understood ("No parser found for request type: webapp").
- `telemetry` (2026-10-19, for the simulator): a client sends `{type:"telemetry", data:{on:true}}` (false =
  stop; anyone may, it does not take the control token) and gets every 100 ms
  `{dropped, samples:[[ms, swinging, driven, x, y, z, yaw, j0..j17, roll, pitch], ...]}` - every control tick:
  the robot's millis(), bit masks of the planner legs in the air (stepping, or raised in the four legs mode) / commanded this tick, the body pose in the
  world (x, y, z in 0.1 mm, yaw / roll / pitch in 0.001 rad; roll and pitch at the end since 2026-10-19) and
  the planned geometric joint angles (planner legs LF, LM, LB,
  RB, RM, RF; coxa, femur, tibia; 0.1 deg) - before the calibration, so the client needs none. The control
  loop only copies a struct into a queue (`control/fifo.h`, 32 ticks, a full queue drops and counts:
  `dropped` since boot); the web task formats (`control/telemetry.h`, host tested) and sends to each
  subscribed client whose link keeps up. At most 4 clients. Live data (telemetry, robotState; 2026-10-24, cleanup
  B25) goes to a WebSocket client only with nothing in its library queue and <= 2 KB not yet acknowledged in its TCP
  send buffer (`Websocket::keepsUp`), else that message is skipped - before, a Wi-Fi slowdown filled the library's
  32-message queue and the client stayed seconds behind for good. Skipped telemetry shows as a gap in `ms`.
- **Protocol version** (2026-10-25): `limits.protocol` = `Remote::PROTOCOL_VERSION` (missing = 1). Raise it with
  every change of the messages a remote could misread; the simulator (`RobotProtocol.PROTOCOL_VERSION`, a test reads the
  firmware's) shows a mismatch in the robot's status line and the label at the top of the window ("rebuild the
  simulator" / "flash the robot's firmware"). 2: the IMU's up vector - a simulator built before it drew a 10 deg tilt as
  90 with the roll reversed (it read the up vector x 10000 as roll / pitch in 0.001 rad).
- `limits` (2026-10-24, robot -> each remote on connecting, and in answer to `hello` - the serial link has no connect):
  the ranges the robot applies, so the remotes don't hard-code them (cleanup X-CONST): `{axis:100, deadzone:5,
  speed:[20,160], stepHeight:[10,40], tempo:[60,160,120], yawRate:0.6, heightRate:20, tilt:20, height:[20,120],
  quadHeight:[40,75], quadTilt:5}` - speed: the `maxSpeed` range (mm/s at full stick), stepHeight: the foot lift range (mm), tempo:
  DANCE bpm range + default, yawRate rad/s at full left x, heightRate mm/s at full right y, tilt degrees at full stick
  (TILT), height: standing rest..max, quadHeight: on four legs (mm), quadTilt: the tilt on four legs while walking
  (degrees; a bigger one is scaled down to it). The web app sets its sliders from it; the
  simulator compares it with its own copies (same portable code) and warns if they differ (another firmware).
- `servoLimits` (2026-10-24, robot -> the telemetry clients): `{legs:[[c0,c1,c2,h0,h1,h2], x6]}` - the servo travel
  of the planner legs (LF, LM, LB, RB, RM, RF; coxa, femur, tibia: centre and half width, geometric angles as in the
  telemetry, 0.1 deg) from the calibration, i.e. what the gait plans with (`limitsFromCalibration`). Sent to a client
  when it asks for the telemetry, and to all of them when the calibration changes (the web task compares once a
  second). The simulator plans and poses within them (`JointLimits`; cleanup P-LIMITS).
- `setMode` (2026-10-19, controlling client only): `{mode:"walk"|"manual"|"menu"}` - from the menu with the 1 s start
  delay, between walk and manual at once; `menu` (2026-10-23) like holding PRESS: the servo commands stop, the
  servos keep their position (a standing robot stays standing), the black box file is closed; refused
  in the calibration / servo test (`BoardMode::requestMode`).
- `manualPose` (controlling client only, manual mode): `{joints:[j0..j17]}` - geometric joint angles of the
  planner legs in 0.1 deg, like the telemetry. See "Manual mode" below. `robotState` in manual mode:
  `holding` (the legs are posed, poses are taken - false while the gait still poses them from the menu),
  `control` (a fresh pose arrived).
- `tokenInfo`: only one client controls the robot (its commands - `controlUpdate`, `setMode`, `manualPose` - count,
  the others' are ignored). A command takes the token while nobody holds it; `tokenFree` from the holder or the
  holder's disconnect frees it. `tokenInfo` `{token}` per client: 1 = you, 0 = another client, -1 = nobody.
  **Priorities** (user 2026-10-23): the serial link (3 - the connection decides: the simulator over USB, the tools),
  the simulator over Wi-Fi (2 - it says `{type:"hello", data:{client:"simulator"}}` first; no password, the robot's
  own network), the other remotes (1 - the web app). `{type:"takeControl"}` (the simulator's "Control robot") takes
  the token from a holder of the same or a lower level, refused otherwise (the sender gets its `tokenInfo` 0 and the
  simulator says "<controller> controls"); a command never takes a held token. Remotes of level 1 pass it on by
  `tokenFree` / disconnecting. Anyone, controlling or not, gets `robotState` and may ask for the telemetry - the
  simulator always watches the robot, over either link. Since 2026-10-23 (cleanup B2) connecting takes no token
  (the first WebSocket client got it before - even from the serial client, and a simulator merely watching kept
  the phone's commands out), and junk / unknown types no longer take it. The token is `web/controlToken.h`
  (lock-free, host tested).
  The web app locks its controls with the reason (robotState `controller`, its own `tokenInfo`) while another
  remote drives.
- (`setSelfAdmin` / `adminRetransmission` removed 2026-10-23: nothing used them, and every disconnected client
  became an "admin" - cleanup B1.)

### Servo conventions
Servo command 0..145 deg -> 750..2250 us. `LegMath::toServoAngles`: `servo = offset + direction * angle`
with direction +1 for coxa and tibia, -1 for femur in the standard mounting; `Board::LEGS[].inverted` flips a joint
(all false - checked with the servo test, every leg behaves the same). Offsets in `Board::LEGS` are the
servo command at geometric angle 0 (~73 coxa = straight out, ~83 femur = level, ~8-19 tibia = straight).
Out of reach (NaN) or out of travel -> the leg does not move at all.

**Coxa direction.** All six coxa servos are mounted the same way (user, servo test). The kinematics do
*not* negate one side: leg frames on -X are *rotated* 180 deg, not mirrored, and a rotation keeps the
sense of rotation - a growing IK coxa angle is counter-clockwise seen from above for every leg. So one
formula fits all legs, provided a growing servo command turns the coxa counter-clockwise seen from above.
On the robot it turns **clockwise** (servo test 2026-10-18), so every coxa is `inverted` - all legs, not
one side. Offsets are unaffected (inversion does nothing at angle 0, which is all the old firmware used).

## Serial link (2026-10-20, `web/serialLink.*`)
The remote protocol over the USB serial port too - steadier than Wi-Fi on the desk (user). **921600 Bd**
(robotState + telemetry are ~12 KB/s, more than 115200 carries; `monitor_speed` too). A line starting with
`{` is a message, handled exactly like a WebSocket text frame (`Websocket::handleMessage`, one mutex for both
tasks): the serial port is one more client (`SERIAL_CLIENT`) - control token, takeControl, controlUpdate,
setMode, manualPose, telemetry, mark, testReset. The robot answers with lines `JSON:{...}` (tokenInfo,
robotState, telemetry), but only after the first message came over the serial port - a plain monitor gets
no flood; its own logs stay plain lines in between. Writes never wait: a line that does not fit into the
4 KB TX buffer is dropped (and counted). Each line is one `Serial.write` (never mixed with another), but bytes can still get lost on the USB
link (CP2102 at 921600 Bd, the hub; 2026-10-24: a telemetry line lost its end) - the simulator skips such a line with a
one-line warning (`Serial.getDamagedLines`), the playback bridges the missing samples. Before the change the firmware never read the serial port and the
simulator sent no newline - serial control could not work (user). Opening the port (termios, jSerialComm)
does not reset the board (checked 2026-10-20).
Whole lines, one write each (2026-10-23, cleanup B3): every frame and every log line in any task is a single
`Serial.write` / `printf` ending in `\n` (the core locks each write) - before, `JSON:` + payload + newline were three
writes and logs used print + println, so a log from another task could cut a message. Not covered: the core / ESP-IDF
driver logs (`log_e`, e.g. the SD driver) - the hosts skip a broken line (JSON parse, FILE CRC).
Serial only: `{type:"blackboxList"}` -> `JSON:{type:"blackboxList", data:[...]}` (like `/api/blackbox`);
`{type:"fileGet", data:{path}}` -> `FILE:BEGIN <size>`, `FILE:<base64 of 192 bytes>` lines, `FILE:END <size>
<crc32>` (or `FILE:ERROR <reason>`), nothing else in between. ~65 KB/s (7.3 MB in 114 s, byte-identical to
the Wi-Fi download). `tools/serial_link.py` (standard library, termios), `tools/blackbox.py list|pull --serial
[port]` ($HEXAPOD_SERIAL or /dev/ttyUSB0).
**The SD card over serial** (2026-10-23, the simulator's CLI uses it): the same operations and answers as the HTTP
file API (`web/sdFiles.*` serves both). `fileList {path}` -> `fileList {path, ok, entries:[{name,size,dir}] | error}`;
`fileRemove` / `fileMkdir {path}` -> `fileResult {op, path, ok, error}`. Upload: `filePut {path, size}` -> fileResult;
then `fileData {offset, data: base64 of <= 512 B, crc: hex CRC32 of the part}`, each answered by `fileAck {offset}` =
the bytes the robot has - the host sends the part at that offset next: a damaged part (a lost byte: bad base64 or
CRC) or a repeated one is not written and the same offset comes back; a line lost whole gets no answer and the host
resends after 1 s; `filePutEnd {crc}` -> size + whole-file CRC checked, `<path>.part` renamed -> fileResult. No
fileData for 5 s: aborted, the `.part` removed. `fileCancel` (the host gave up - an error, Ctrl+C): a file going out
stops (`FILE:ERROR cancelled`; before, the rest of a 20 MB recording kept streaming for minutes and no robotState
went out meanwhile), one coming in is dropped. A file goes out 12 lines per poll of the web task (until 2026-10-23
"as many as `availableForWrite` allows" - it never drops, the core's write waits for room, so a whole file went out
in one call: the web task read no message during a transfer - a cancel arrived after the end - and sent no
robotState); the speed is the same (~66 KB/s), a cancel stops it within ~30 ms. One transfer (get or put) at a time; the file being recorded can't
be written or removed. ~14 KB/s (1 MB in 75 s, byte-identical back, 0 resends). The UART interrupt fires at 64 bytes
in its 128 B FIFO (the driver's 120 lost 16 characters now and then at 921600 Bd), RX buffer 2 KB.

## IMU (2026-10-25, `hardware/imu/`, item 8)
MPU6050 on the shared I2C bus (400 kHz, with the PCA9685 and the OLED), its DMP fuses the orientation. Read every
control tick (`Imu::read`, `PART_IMU`, ~2.1 ms): the sensor samples at 1 kHz / (1 + `DMP_RATE_DIVISOR`), the DMP sends
every 2nd sample - its image integrates the gyro for 200 Hz sampling, so the divisor must be **4** (100 packets a
second, two a tick, read at once, the newer one used). **Lesson (2026-10-25)**: 9 (to get 50 Hz, one packet a tick)
halved every angle - the user's commanded tilt read 0.50-0.54 of itself (perfectly linear; the feet's plane from the
commanded joints matched the command, so not the planner), a ~90 deg turn by hand read 46 deg while the raw gyro
integrated to 89. Fixed: a turn read 90.6 deg, the gyro 90.0. `imu-probe` prints both ("turned: DMP .., gyro ..") as a
check. A FIFO read that never waits (the library's `GetCurrentFIFOPacket` polls while a packet is being written -
3-5 ms), the conversion in float from the whole 32 bit quaternion (the library's is double - software on the ESP32).
- **Measured at rest**: roll / pitch noise ~0.01-0.02 deg, rotation ~0.2 deg/s, settled ~2 s after boot. Yaw drifts
  ~4 deg/min (6 axes, no compass): only rates and short changes are usable. The DMP packet's acceleration is clipped
  (the int16 limit at rest) - not used; the raw registers if ever needed.
- **Mounting** (hand test 2026-10-25: front up, right side up, a left turn): the board is turned 90 deg about Z - its x
  backwards, its y to the right. `Board::IMU_TO_BODY` (body = M * sensor).
- **The up vector, not Euler angles** (`imuFrame.h`, host tested `test_imu_frame`): where up is, seen from the body -
  defined in every orientation. From it: the tilt from vertical (0..180 deg), the state (upright / tipped > 45 deg /
  upsideDown > 90), roll / pitch as `BodyPose` (> 0 = the right side down / the front up) only up to 60 deg of tilt -
  past 90 deg of pitch Euler angles flip the roll by 180 (the user lifted the front past vertical and the view turned
  about the vertical). Rates rad/s, yaw > 0 = to the left.
- **Accelerometer calibration**: not the library's `CalibrateAccel` - it aims z at 32768 (`32768 >> range`: 2 g at
  +-2 g) and left the accelerometer saturated at 32767: the DMP's levelling saw atan(0.5 sin(tilt)) - a held 45 deg
  drifted to ~20, putting the robot down overshot below level (user, 2026-10-25). The stored offsets
  (`START_ACCEL_OFFSET`) stay; the gyro's bias is calibrated at boot (still, not level).
- **Level reference** (`imuLevel.h` host tested, `imuLevelStore` NVS "heximu"): the remote's `imuLevel` (the
  controlling client; the simulator's Calibrate IMU button): the robot must lie (the menu, or walk mode lying), still
  (< 3 deg/s) for 1 s, within 15 deg of vertical; the averaged up vector becomes the reference - the shortest rotation
  taking it to vertical turns every reading. On the robot 2026-10-25: 2.3 deg before, 0.0 after, kept over a reboot.
  **Automatic** (user, 2026-10-25): the first time after power on the robot lies still in walk mode (before it stands
  up it can be taken to lie on a level floor), at least 5 s after boot (the DMP settles), only within 5 deg of vertical
  (`AUTO_MAX_TILT` - on a slope the stored one stays), retried every 5 s if spoilt (STAND UP during the second); used
  for this power on only, not written to NVS (no flash write each start). A manual one makes it unnecessary.
  `robotState.imu.levelAuto`, `imuCalibration.auto`; the simulator's IMU line "levelled (auto)". **STAND UP waits
  for it** (user, 2026-10-25 - standing up would spoil the measurement): lying in walk mode the remote's STAND UP is
  held (the gait gets "lie", which changes nothing lying) until it is done; a spoilt one is tried again after 0.2 s
  while STAND UP waits (the legs' first pose shakes the body); at most 4 s, then the robot stands with the reference it
  has. `ImuLevel::AutoLevel` (host tested); black box `EV_TEXT` "STAND UP waits...". The web app's status line says
  "levelling the IMU, keep still" meanwhile (and "TIPPED OVER" / "UPSIDE DOWN" from `imu.state`) - the robot does not
  seem to ignore STAND UP; checked by `tools/webapp_test.js`.
  `robotState.imuCalibration` {state measuring / done / failed, reason notLying / moving / notFlat / noImu /
  notSaved}; black box `EV_IMU_LEVEL`. The NVS write is one long tick (lying, rare).
- **Where it goes**: `robotState.imu` {up, tilt, state, roll / pitch (only while usable), yawRate, level} (null without
  a reading); the telemetry sample's fields 27-29 (the up vector x 10000; that morning's firmware: roll, pitch); the
  black box tick's former reserved bytes: up x, y x 30000 + `FLAG2_IMU_DOWN` for z < 0, yaw rate mrad/s
  (`FLAG2_IMU_UP`; `FLAG2_IMU` = that morning's roll / pitch - the decoders read both); `EV_IMU_STATE` when the state
  changes. A reading older than 200 ms counts as none. The robotState document grew past its 48 entries - ArduinoJson
  dropped the last fields silently; now 80 and `write` refuses an overflowed document. Nothing in the gait uses the
  IMU yet; what the robot does when tipped / picked up is to be decided with the user.
- **Servos off when tipped over** - **switched off** (`Board::TIP_CUT_ENABLED` false, user 2026-10-25): the user measured
  the servos' signal at 0 V after a cut and the servos stiff - they hold without a signal; on again with a servo power
  switch. The code stays (user: "disable, don't delete"). As it was (user, 2026-10-25: "so the motors don't try to burn themselves";
  `control/tipGuard.h`, host tested `test_tip_guard`): driving (walk / manual), the IMU's tilt over 45 deg, or walking
  more than 30 deg from the commanded tilt, for 0.3 s (a bump is shorter) -> `Servo::release()` (no pulse to any
  servo: the PCA9685's ALL_LED_OFF full-off bit, the ESP32's PWMs at 0 - loose, as after power on; the next
  `setAngles` drives a channel again), the menu, black box `EV_SERVOS_OFF`, `robotState.servosOff` {reason tipped /
  tiltNotHeld, angle} until walk / manual is picked again (the simulator's status line, the web app's "SERVOS OFF").
  A remote's walk / manual request is refused while the IMU says tipped / upside down (a remote reconnecting after a
  cut would switch the servos on again). Lying in walk mode counts too (picked up and turned over: the servos go
  loose). Being lifted: nothing yet (user: not needed now).
  **On the robot 2026-10-25** (00051 at 54.7 deg, 00052 at 45.3 deg): the guard and the menu work, but only the replaced
  servo went loose - `pcaRead` (below) showed every PCA9685 channel full off, so no pulse anywhere: the HD-1810MG hold
  their last position when the signal stops (a digital servo's failsafe; loose after power on only because they never
  had a pulse); the ESP32's two PWM servos the same. Software can't make them loose - only cutting their power: the
  UBEC's EN pin from a free GPIO through a transistor (proposed to the user; check the D24V150F6's EN in its docs), then
  `Servo::release()` switches it off.
- `event` message (2026-10-25, the simulator's log panel): every black box event as it happens - recorded or not (the
  menu too), to every remote (WebSocket and serial): `{"type":"event","data":{"ms","code","a","b","text"}}`, the
  fields of `Blackbox::Event` (`record.h` EventCode). `Blackbox::setEventListener` queues it (`channels.events`, 16;
  safe from any task), the web task sends it. Additive: older remotes ignore it.
- `imu` message (2026-10-25): while the servos are not driven (no telemetry - the menu, after a cut) and a client wants
  the telemetry: `{"type":"imu","data":{"samples":[[ms,x,y,z],...]}}`, the up vector x 10000, one sample a control
  tick, batched every 100 ms like the telemetry (measured: 5 a message) - the simulator's tilt outline in the menu.
  Remotes that don't know it ignore it (no protocol change).
- Serial diagnostics: `{"type":"pcaRead"}` -> the PCA9685's MODE1 and every channel's LEDn_OFF_H (16 = full off, no
  pulse) - read only, from the web task.
- Putting the robot down after a hand lift read -4.5 deg for a moment, back to 0 in ~3 s: the DMP takes linear
  acceleration (the bump) for tilt for a while - mind it for fast corrections.
- `env imu-probe`: the reading on the serial port, 5 lines a second.

## Planner profile (2026-10-25, B29)
`gait/gaitProfile.h`: `GAIT_PROFILE_SCOPE(SECTION)` at the start of the planner's main functions - nothing without
`-D GAIT_PROFILE`. Per section: calls, inclusive and self time per tick, over all ticks / the slow ones (> 10 ms) / the
worst. Env `gait-profile`: the normal firmware + a report every 10 s of walking on the serial port (one line per tick).
The gait bench replays a black box recording if `/gait/replay.hbb` is on the card (`robot.py --wifi put
firmware/blackbox/00039.hbb /gait/replay.hbb`; `pio run -e gait-bench[-profile] -t upload`, results on the serial
port): every walk tick through `GaitDriver` with the recording's commands and calibration, tick time percentiles,
the replay compared with the recording; without the file the Java trace as before. The profiler changes the timing
itself (code layout in flash): compare times between builds of the same env only.

## Memory (2026-10-31, `diagnostics/memReport.*`, `robot.py memreport` / `memtest`)
The ESP32 has ~320 KB of RAM: ~93 KB static (data + bss, `pio run` prints it), the rest the heap the start eats into.
`robot.py memreport` shows each start step's cost (`MemReport::mark`; also a `MEM -> boot` serial line 4 s after the
start). Hotspot mode, 2026-10-31, after the changes below: start 157 KB free (Bluetooth's controller memory +40 when
released), the SD card 25 (FatFs: a 4 KB sector buffer per file allowed open, at the mount), the web task 15 (its 8 KB
stack...), the Wi-Fi 36, the server 9 (AsyncTCP's 8 KB stack), the IMU / statistics tasks 3.4 each -> **~86 KB free in
the menu** (was 25), ~56 KB while walking (the black box's queue), the least in the memory tests 36 KB (files-hotspot).
What was done (the memory tests found page loads in hotspot mode never sending a file - a file waits for 20 KB free -
and the Wi-Fi starving under a few requests):
- task stacks cut to what they use (robotState `stackFreeB` = the least free of the loop, web, black box, AsyncTCP, IMU
  tasks, measured every second; the memory tests fail under 1 KB): AsyncTCP 16 -> 8 KB (`CONFIG_ASYNC_TCP_STACK_SIZE`),
  web 10000 -> 8192, black box writer 8192 -> 6144 (opening a file takes ~3.9 KB)
- the black box's queue only while recording, 3 s (Black box above)
- FatFs files at once 5 -> 3 (`SdCard::MAX_FILES`), one web file sent at a time (`SENDING_MAX` 1)
- no mDNS in hotspot mode (`MDNS_IN_HOTSPOT`)
- seldom used buffers allocated only while used: the telemetry's (6.5 KB, while a client subscribes), the screenshot's
  and the ui text (2.4 KB), the settings answers' (1 KB), testHeapHog's list (1 KB), the black box's directory listing
  (4 KB, while a file is opened)
Still there: Bluetooth's static data (~13 KB: NimBLE + the controller, linked in every mode), the serial link's 4 KB
frame (whole lines never mix with other tasks' logs), the planner (7 KB).

## Black box (2026-10-19, `blackbox/`)
A flight recorder of the walking sessions on the SD card, for diagnosis (stalls, "the legs lose strength").
- **When**: one file per session, `/blackbox/NNNNN.hbb`: created when walk or manual mode begins (just powering on
  writes nothing), every control tick (50 Hz) in walk / manual (switching between them stays in the file), closed when
  the robot leaves them (the menu: PRESS held or `setMode menu`) - the tick of the mode it went to is the last record,
  the records queued before are written first (`Blackbox::stop` puts a marker into the queue). The next walk / manual
  = a new file. Until 2026-10-24 one file per boot, also recording the menu once a second (the user: an idle robot in
  the menu kept "recording" for hours).
- **Format** (`record.h`; a tick record is built by `tickBuilder.h`, host tested; version 4 since 2026-10-24 - 96 B
  records; v1-3: 80 B, v1 dropped records 2 bytes, no governor, v2 no tilt but a battery minimum - the decoders read
  1-4): a 512 B header (build time, the calibration of every joint, leg map, the record size), then fixed size
  records. Tick: time, mode, posture, the remote's command (sticks, speed, step height, up/down, fresh; v4 the stick
  mode TILT in `flags2`), body pose, speed scale, stability margin, legs in the air / driven, 18 joint angles
  (0.1 deg, like the telemetry), battery (v1-2 also its minimum over the last second - the decoder works it out from
  the ticks since v3), body roll / pitch (0.5 deg, v3), the tick's work time, lost records (at most 255), the speed
  governor's share (x 200); v4: the planner's own commanded velocity (after the governor and the acceleration
  limit: x, y 0.1 mm/s, yaw mrad/s - the decoders no longer copy the stick mapping) and height rate, the crawl's
  next leg on four legs, 6 B reserved. Event: code, two numbers, 80 chars (v1-3: 64) - session start (reset reason:
  BROWNOUT = the power dipped), mode requests, gait start, back from manual, legs the servos can't drive, the
  controller lost (lying down / the menu), the remote's clock (Unix time from `controlUpdate.time`, once - the
  decoder shows wall clock times), marks. ~4.8 KB/s, ~17 MB per hour of walking.
- **System record** (v4, `diagnostics/systemStats.h`, once a second while recording, a priority 1 task on core 0):
  the heap malloc uses (8-bit capable: free now, the least since boot, the largest block - `robotState.heapKb` counts
  the IRAM heap too, ~40 KB more; robotState also has `heap8Kb`, `heapMinKb` (the IDF watermark since boot),
  `heapFails` / `heapFailMax` (every failed allocation since the start of setup: `SystemStats::watchAllocations`,
  `heap_caps_register_failed_alloc_callback`; a `HEAP -> N failed allocations...` serial line at most once a second),
  `uptimeS`, `serialDropped` - since 2026-10-31, for the memory tests), each core's idle share (idle hooks count the cycles between their calls - the idle
  task then never sleeps, a few mA), the least free stack of the control loop, web, black box writer and AsyncTCP
  tasks, who controls the robot, the hotspot's clients, the slowest control tick of that second, overruns, the
  black box's queue high-water mark, its slowest SD block write / flush, lost records. First on the robot
  (2026-10-24, walk resting, servos unpowered): heap 47 KB free (42 least), idle 93 / 83 %, stacks 4.9 / 6.9 / 4.3
  / 15.9 KB free, the slowest tick 10 ms, the queue at most 14 records. `tools/blackbox.py summary` sums them up,
  `csv` writes `-system.csv`; the simulator reads them (`BlackboxFile.getSystem`).
- **Never in the way of the control loop**: the loop copies a record into a 160-record queue (15 KB, ~3 s; 336 / 32 KB
  / 6.7 s and always allocated until 2026-10-31 - now created by `start()` and freed by the writer after the session's
  end marker, `log()` counting its users so the queue is deleted with none inside: the menu has the memory) and never
  waits - a full queue drops and counts. A priority 2 task on core 0 writes 4 KB blocks and
  flushes every second (a power loss costs at most ~1 s). FatFs locks the card, so the web
  file API can work at the same time. No card or a write error: nothing is recorded, the robot works on.
- **Retention** (`retention.h`): before a new file the oldest go while the logs take more than 1 GB minus
  64 MB for the new one, or the card has under 10 % free (8 GB card). Other files are never touched.
- **Mark in log**: `{type:"mark", data:{text}}` from any client (web app button, simulator button) - an
  event to find the moment later; `robotState.blackbox.marks` counts them (the buttons confirm with it).
- **Write errors** (2026-10-20): on the new 16 GB card the file's size on the card stops after 5-90 s (lying
  still, on the battery or USB alone - not the servos' load) while the writes still "succeeded" (Arduino's
  `File::flush()` ignores `fsync`'s result) until a later write failed. Not today's firmware: yesterday's
  build (623b7ed, fine on the old card this morning) fails the same with this card. Not the card's flash:
  1 GB written and verified in the PC without an error. Not a slow card: the slowest block write 15-40 ms,
  flush 30-90 ms (the SPI driver gives up at 500). The driver (`CORE_DEBUG_LEVEL=2`) reports `token error
  [13] 0x11 / 0x23` - garbled SEND_STATUS answers after a multi-block write; 1 MHz instead of 4 MHz is no
  better. **The old card** (which did not die after all) on today's firmware: 4 min, 0 errors -> that card
  model does not work over this board's SPI; use the old card (or a known brand). If another card fails
  too: the 3.3 V rail, the IDF SDSPI driver instead of Arduino's (in use since 2026-10-23 - that card not
  retried with it). After every flush the writer compares the size on the card with what it wrote; on a mismatch or a write error it
  closes the file, remounts the card after 3 s (`SdCard::remount`, again every 3 s until it works)
  and goes on in the next file, which starts with a text event "continues 00001.hbb after a write error".
  The records in between are lost; `robotState.blackbox.errors` counts the errors; the error line gives
  the file's slowest block write and flush. `Blackbox::SD_SPI_HZ`: the card's SPI clock (20 MHz since the SDSPI
  driver, 2026-10-23; 4 MHz before). (These 2026-10-20 measurements were with the Arduino SD driver.)
- `robotState.blackbox`: `{state: noCard / idle / recording / failed, file, kb, dropped, marks, errors}`, `heapKb`;
  OLED: REC.
- **Start time**: the robot has no clock; the remote's Unix time (`controlUpdate.time`) is remembered and the
  header gets `startUnixMs` - also afterwards if the remote connects later (the writer patches the header at
  its next flush). `/api/blackbox`: the recordings with start time and length from their headers and last
  records (nothing downloaded) - `tools/blackbox.py list [-h]` (older files: the time from a pulled copy).
- **Recording id** (2026-10-20): a random `recordingId` in the header (`/api/blackbox` `id`; older files 0) -
  a new card numbers its files from 00001 again. `pull` finds recordings already downloaded by it (also in
  subdirectories, e.g. an old card's in `card1/`): complete ones are skipped, grown ones updated in place, a
  different recording with a taken name goes to `00001-1.hbb` - never overwritten (older files: the header
  without `startUnixMs` + the session event, compared after the download).
- **Decoder** `tools/blackbox.py` (standard library): `list [-h]`, `pull [dir]` (default `firmware/blackbox`,
  where the simulator looks; Wi-Fi or `--serial`),
  `summary <file>` (timeline of modes / postures / events, stalls - < 10 % of the commanded distance in 1 s,
  like the sweep - ticks over 20 ms, the remote going quiet, lost records, the lowest battery and when),
  `csv <file>`. `test_blackbox` checks the record layout the decoder reads and writes a sample
  (`.pio/blackbox_sample.hbb`).
- **The last ~1.1 s before a reset** (`tail.h`, 2026-10-19; 56 records since format 4, magic "HBT2" - an older tail is not taken): every record also goes into a 56-record ring in RTC
  slow memory (5 KB; kept over a reset - brownout, watchdog, panic - not over a power loss: then its check
  fails). After the next boot the writer appends what the previous session's file misses (after its last
  record; a record cut by the reset is padded with a type 0 record) and an `EV_RESET` event with the new
  boot's reset reason. `{type:"testReset"}` restarts the board to test it - only in the menu (no servo driven).
- Playback in the simulator: gait Replay (`docs/simulator.md`). Later maybe: replay through the planner.

## Manual mode (2026-10-19, `control/manualDriver.h`)
Menu item **Manual (simulator)** right below Walk, or `setMode` from the simulator (its gait list: Free =
walk, Manual = manual). The robot is a puppet: the legs go where the simulator puts them (`manualPose`),
no gait, no balance, no collision checks (user: "I steer the legs myself, the robot is a doll"). It starts
holding the pose it is in - from walk the gait's last angles (its planner stays frozen), from the menu the
gait first poses the legs (rest pose, all at once - one tick). Protections only: a joint turns at most 120 deg/s (a
slider jump must not snap a servo; the joints of a leg move together and arrive at once - each at its own
limit, the femur finished first and then the tibia), a leg whose angles the servos can't reach keeps its last target, a pose
older than 500 ms holds the legs where they are. Telemetry goes on (the body pose is the frozen gait's).
**Back to walk**: the legs step back to where the frozen gait had them - one at a time, the foot lifted
15 mm, 0.6 s each (a standing robot does not drop, no foot slides) - then the gait goes on. OLED: MANUAL,
whether a pose arrives. The web app is locked meanwhile.

## Start menu and on-board joystick (`diagnostics/boardUi.*`, `boardMode.h`)
**After power-on nothing is sent to the servos** - the OLED shows a menu (selected item inverted):
U/D select, PRESS picks. **Walk**: 1 s countdown, then the gait poses the legs and follows the remote.
**Servo calibration**. **Settings** (mode `settings`, 7 - no servo signal; PRESS or RIGHT opens it, LEFT on its first
screen = the menu; the remote can't enter or leave it). **Servo test** (`servo-test` build only). **Holding PRESS 1.5 s returns to the
menu** from every mode; leaving a mode stops the servo commands (servos keep their last position).
Mode logic in `boardMode.h` (host tested); only in WALK does `loop()` send leg poses, and it restarts
the gait (start pose, current calibration) every time WALK is entered.

Joystick polled every tick (`buttonEvents.h`, host tested): 30 ms debounce, directions fire on press,
PRESS fires on release, holding PRESS 1.5 s = long press (no short press on release). U/D repeat while
held in the calibration (after 0.5 s, every 0.1 s).

## OLED UI (2026-10-27, `ui/`)
User: "dla oleda przydało by się zaimplementowanie kilku funkcjonalności, żeby architektura była solidna" - a keyboard,
a scrolled list with a scrollbar, checkboxes. Arduino-free, host tested (`test_ui`, `test_settings_screens`): the native
env builds U8g2's C core (`tools/u8g2_host.py`, a pre-script; the Arduino `U8g2lib.cpp` is `lib_ignore`d) and
`test/ui_test_canvas.h` sets up the SH1106's full buffer with dummy callbacks - the tests draw with the robot's fonts
and compare pixels (`HEXAPOD_UI_PRINT=1 pio test -e native -f test_ui -v` prints the screens as ASCII art).
- **Controls everywhere**: UP / DOWN move, PRESS picks / toggles / edits, RIGHT opens a submenu, LEFT goes back, holding
  PRESS = the menu (an edited field: its cancel). RIGHT opens the problems list only where it means nothing else.
- **Screens** (`screen.h`, `screenStack.h`): static objects on a stack of 8 (push / back / replace / root), overlays
  (dialogs) drawn over the screen below, a **toast** (1.5 s) over everything; `Result::toast` from any screen.
- **ListScreen**: the title, 4 rows of 12 px, the selected one inverted, the value right-aligned, a long label / value cut with
  "..." - in the selected row it scrolls instead (a 1 s pause, 30 px/s to its end, a pause, again; `scrollText`; the
  label gets at least half the row), a
  scrollbar when it doesn't fit, wrapping UP / DOWN. Rows: submenu `>` (optionally a value before it), checkbox, choice /
  number (PRESS edits inline: the value with `< >` drawn the other way round, RIGHT / UP +1, LEFT / DOWN -1, PRESS
  keeps, holding PRESS restores - while a field is edited holding PRESS doesn't go to the menu; user 2026-10-27:
  "<value>" looks like left / right; while PRESS is held a box with an X fills up left of the value, from 10 % of the
  1.5 s, `drawHold`), text (opens the keyboard), secret (`********`, never its length), action, info.
- **Dialog** (up to 3 answers, the first selected - put the safe one first; LEFT cancels), **BusyScreen** (a spinner
  polling its task, LEFT cancels), **TextScreen** (read-only lines, scrolled; a line too long scrolls
  sideways like the selected row).
- **Keyboard** (`keyboard.*`): the text's end with a blinking cursor (`<` when cut, the title while empty) and its
  length; 3 x 10 keys; a function row `Aa` (shift) `#1` (the next layer) `spc` `Del` `Esc` `OK`. Four layers hold all
  95 printable ASCII characters. The cursor wraps, repeats while held, comes back to the grid column it left. Max / min
  length and the owner's `check()` (a toast, the keyboard stays open).
- **Display pace**: only the changed 64 x 8 px pieces are sent (`FramePieces`) - a cursor move shows in ~40 ms.
- **From a computer**: `robot.py screen [PNG]` (the OLED's buffer: the `screen` message) and `robot.py press up down
  press ... [--screen [PNG]]` (the `button` command) - the screens checked without seeing the board.

## Settings (2026-10-27, `settings/`, `web/link.h`)
User: "warstwa ustawień które możemy zmieniać w samym robocie za pomocą joysticka i oled" - Wi-Fi first. In NVS
(namespace `hexset`, a key per setting, every write read back), not on the SD card: the Wi-Fi works without the card. A
setting missing / invalid in NVS = its default (adding one never breaks the others); `SettingsStore` keeps the current
values for every task (a copy under a lock + a version number). Changes go to the serial log and the black box
(`EV_TEXT` "setting key = value", a password only "changed").

| Screen | Settings | Applied |
|---|---|---|
| Connection | Mode: hotspot / wifi / bluetooth / disabled (no Wi-Fi at all: USB and the screen only, not a problem) - the rows follow the mode picked: Hotspot >, Network > (hotspot, wifi), Gamepad > (bluetooth); Apply (to or from bluetooth: "Restart the robot?" first); Status > (the state; inside: hotspot / joining with the seconds left / connected for how long, the network, IP, gateway, signal dBm + %, channel, devices, clients, MAC; not joined: which network and why - wrong password? / network not found / no answer in 20 s) | together with Apply (or the Discard / Apply dialog on leaving): the Wi-Fi restarts |
| Connection > Gamepad | the pad's state (+ battery), its name, Input (connected only: the sticks as dots in squares, the triggers as bars, the buttons held, the last 6 button events newest first, a press named by its action - the pad drives nothing there, settings mode), Buttons (the actions and their inputs, rebinding - Gamepad below), Pair new (the list at once, the pads in pairing mode added live while the scan runs, pairing), Forget (a dialog) - Gamepad below | at once |
| Connection > Hotspot | Name (1-32), Password (8-63), Channel (1-13), QR code | |
| Connection > Network | Scan networks, Name, Password (none = open), Robot name (DHCP host name: letters, digits, `-`) | |
| Battery | Cells 2S / 3S (3S "uncal.": the divider was calibrated at 2S), Low per cell 3.30-3.80 V | at once |
| Display | Brightness low / medium / high, Saver after never / 1 / 5 / 10 min (the screen saver, below) | at once |
| LED guide | what the status LEDs say at power on and live (scrolled text) | - |
| Info | Wi-Fi state (bluetooth mode: the pad's), name, IP, MAC, devices / clients, firmware (`git describe`, `tools/version.py`), build date, uptime, heap, battery, SD | - |
| Reset settings | a dialog, then every setting's default + the Wi-Fi restarted | |

- **The link** (`web/network.cpp`, the web task): the hotspot (defaults `H2S_HEX` / `36496481`, channel 1 - as before),
  or joining the network without blocking; not joined in 20 s -> the hotspot (`fallback hotspot`), a lost network is
  joined again. The health monitor's Wi-Fi repair restarts it the same way.
- **Scan**: async, the station side on for it (one radio: the hotspot's clients notice a hiccup); ~7.5 s with the
  hotspot running, so 600 ms per channel (the library gives up after 20x that - 300 ms failed). Up to 12 names, the
  strongest first, signal as % (`*` = secured); picking one asks for its password.
- **QR code** (`ricmoo/QRCode`): `WIFI:T:WPA;S:<name>;P:<password>;;` (`\ ; , : "` escaped) in the smallest version
  that holds it (the library doesn't check the capacity), 2 px a module up to version 3. The default hotspot's code,
  taken with `robot.py screen`, decodes with `zbarimg`.
- **Screen saver** (2026-10-27, user: "żeby wiedzieć że ekran ogólnie działa tylko jest wygaszony ... logo DVD"; `ui/screenSaver.h`):
  after Saver after without a button, in every mode except the calibration / servo test. The robot standing still: a
  turning hexagon (radius 12 px, a turn per 4 s - user: "obracający się sześciokąt (bo HEXapod...)") drifting a pixel a
  frame (25 fps, the menu's display pace), bouncing off the edges, outlined / filled toggled at every bounce. The robot moving (walking, a leg in the air, standing up / lying down, starting,
  manual poses from the simulator - and 2 s after; `robotMoving` in `Hexapod.ino`): the display off. A button only wakes
  it, a new problem too. On the board: the logo moved, loop at most 11.7 ms, no overruns.
- **Disabled** (2026-10-27, user): the radio off (`WiFi.mode(WIFI_OFF)`, link state `disabled`, green 1 off, no
  WIFI_DOWN problem); the robot over USB and its screen. The HTTP server begins only once the Wi-Fi is first up (with the
  Wi-Fi off from the boot the network stack isn't started). A scan still works (the radio on just for it). Tested: off,
  a reboot with it off, back to the network -> the web app answered at once.
- **Recovery**: PRESS held while powering on -> the Wi-Fi settings back to the defaults (toast "Wi-Fi: hotspot again").
- **mDNS** (2026-10-27, user: a name to type into the browser instead of the IP): `<Robot name>.local` (default
  `http://hexapod.local`) announced on the network (on the hotspot only with `MDNS_IN_HOTSPOT 1` in `network.cpp` - off
  since 2026-10-31, user: ~6 KB of heap, the hotspot's address is always 192.168.4.1) (`ESPmDNS`, an `_http._tcp` service), shown under
  the IP on Wi-Fi > Status. Phones / browsers resolve `.local` themselves; Linux needs Avahi + nss-mdns (this PC has no
  Avahi daemon - a raw query got `192.168.1.47` back). Free heap with it on the network: 65 KB, largest block 21 KB.
- In wifi mode the robot's address is on Connection > Status and Info: `robot.py --wifi IP`, the simulator's address field.
- **Names** (2026-10-27, user): the screen Wi-Fi became Connection, the mode `network` became `wifi` (the stored numbers
  unchanged: hotspot 0, wifi 1, disabled 2, bluetooth 3 - the OLED steps hotspot, wifi, bluetooth, disabled).

## Gamepad (2026-10-27, `gamepad/`, Settings > Connection > bluetooth)
User: pair a Bluetooth gamepad with the robot itself - Wi-Fi or Bluetooth, never both ("Albo jedno, albo drugie"). Both
of the user's pads speak BLE HID-over-GATT: the Xbox Wireless Controller (Series X|S, firmware 5.17 - seen on the PC's
`bluetoothctl info`: HID service 0x1812, appearance gamepad; older firmware 3.x / 4.x is Bluetooth Classic and won't
pair) and the Steam Controller (2026, "Triton"; Valve's own reports over HID-over-GATT, layout from SDL's
`SDL_hidapi_steam_triton.c`). NimBLE-Arduino 2.5.1 in the normal build (no other Arduino core).

- **Memory, the boot choice**: measured with the board in the menu - the Wi-Fi on a network leaves 63 KB (`heapKb`,
  with ~34 KB IRAM), off since the boot 135 KB (largest block 75 KB). Bluetooth needs the controller's reserved memory,
  which the Arduino core gives to the heap before `setup()` unless Bluetooth is linked - so it is set up at boot only: a
  change to or from bluetooth restarts the board (the OLED asks first; `settingsResult.boardRestart` for the remotes;
  the link task restarts 1.5 s after the save). In the other modes `setup()` frees it (`BluetoothPad::releaseMemory`,
  `esp_bt_mem_release`). Linking NimBLE costs the Wi-Fi modes ~5 KB of 8-bit heap (its static data) and ~32 KB of the
  IRAM heap (its code; plain `malloc` doesn't use IRAM) - `heapKb` in wifi mode 63 -> 26. Bluetooth mode: `heapKb` 36
  (8-bit ~34 KB), the largest block 27 KB, overruns 0.
- **The link** (`bluetoothPad.cpp`, a task on core 0, NimBLE's host on core 0): with a pad paired it keeps trying to
  connect to its address (3 s tries - the pad connects whenever it is switched on); connected: encryption (bonding,
  Just Works - the bond in NimBLE's NVS), the kind from the Device Information PnP ID (0x045E Microsoft, 0x28DE Valve)
  or the name, the input report found by its Report Reference (Xbox id 1, Steam 0x45) and subscribed, the battery
  service read; Steam: "lizard mode off" (feature report 1: 0x87, 3, setting 9 = 0) every 3 s like SDL. The paired pad
  (address, type, name) in NVS `hexpad`. Pairing: a scan for HID service / gamepad appearance adverts (active for the
  names) running while the OLED's list is shown (stopped on leaving it, on a pick, or 3 s after the list last read the
  results), the pads in the order found, three connection tries; pairing another pad deletes the old bond.
- **Safety**: the connection's supervision timeout 500 ms (interval 7.5-15 ms), a pad asking for one over 1 s refused - a
  silent pad is disconnected quickly. While connected the control loop sends the pad's command every tick; disconnected
  = nothing sent -> the commands time out (`Control::TIMEOUT_MS`) -> the controller-lost handling, the token freed.
- **Bindings** (`padMapping.h`): a source = a button, one side of a stick's axis (LY+ / LY-...) or a trigger, each read
  0..100. An analog / stepping action has two slots, plus and minus (`value = plus - minus`: a stick axis, two buttons =
  full speed while held, RT / LT...); a press action one slot, down over 50, up again under 30. One source drives one
  slot (bound elsewhere = taken away). Gamepad > Buttons: the 12 actions (Walk, Turn, Side / roll, Height / pitch,
  Speed, Step / tempo, Stand / lie, Tilt mode, Level, 4 / 6 legs, Dance, Walk / menu) with their inputs ("LY", "LY inv",
  "Up/Down", "A", "-" = not on the pad); PRESS waits for the pad: the first source pushed over half way (one held when it
  opened counts after a release); a stick's half binds the whole axis, a button / trigger then asks for the minus; the
  board's PRESS unbinds, LEFT leaves; "Was: <action>" when taken from another; Reset to defaults. Saved per pad name:
  NVS `padmap`, key "p" + FNV-1a of the name (the name checked on load), the defaults while none
  (`gamepad/padProfiles.*`); the control loop's mapper takes the paired pad's profile over when it changes.
- **The default buttons** (like the web app; the sticks: dead zone 10 %): left stick = walk + turn, right stick =
  sideways + body height (TILT: roll / pitch); A = STAND UP / LIE DOWN, Y = TILT, X = LEVEL, B = 4 LEGS / 6 LEGS, View
  = DANCE (on four legs only), d-pad up / down = speed 20-160 mm/s (step 20, start 80), left / right = step height 10-40
  mm (step 5, start 15; dancing: the tempo 60-160, step 4); Menu held 1 s: in the menu walk mode (the usual 1 s start),
  walking / manual the menu. Commands only in walk mode; walk mode starting takes the robot's posture over (a standing
  robot stays up), buttons held while connecting count only after a release. The sticks send 0 while lying.
- **Control**: the pad is a token client (`Websocket::GAMEPAD_CLIENT`, an app's level - the serial link and the
  simulator take over from it); its command goes through the `controlUpdate` mailbox, Menu held through the remote's
  mode requests (the tipped check, the black box start). `controller: gamepad`, black box controller code 4.
- **Status**: Connection > Status in bluetooth mode - the pad, state and how long, kind, battery, signal, reports, address,
  the last error; Info's first line; green LED 1 = the pad (on = connected, 2 Hz = waiting / connecting, off = none).
- Tested on the board (servos unpowered): to bluetooth from the OLED (the dialog, the restart), the Gamepad screens, a scan
  (nothing in pairing mode around: "No gamepads found"), back to wifi with `robot.py settings set wifiMode=wifi` (the
  restart, the network joined again). The Xbox pad paired (2026-10-27, user; the first try restarted the board: `getRssi`
  waited for the controller inside a critical section -> the interrupt watchdog). Driving with the pads: the user.

## Status LEDs (2026-10-27, `diagnostics/statusLeds.h`)
User: the boot LEDs stay ("w razie czego będę wiedział co się wysypało przy starcie"), with telling stages, then the live
status. Red IO2, green 1 IO4, green 2 IO16, yellow IO17. On the robot itself: Settings > LED guide (the same in 20
character lines - `LedGuideScreen` in `settings/settingsScreens.cpp`, keep it in step with `statusLeds.h`).

**Boot** - each lit when its stage is done, so a hang leaves the last one as the clue; a stage done with a fault blinks
4x a second (from `loop()`: `setup()` has no loop). Shown 2 s after `setup()`, then all off for 0.3 s, then live.

| LED | Lit after | Hung before it | Blinks |
|---|---|---|---|
| red | the first lines of `setup()` (before the display) | no power / the firmware didn't start | - |
| green 1 | the I2C bus: the OLED, the IMU, the PCA9685 started and probed (OLED 0x3C, PCA9685 0x40, MPU6050 0x68; the log: `I2C -> OLED ok PCA9685 ok IMU ok`) | the I2C bus (cables, a device holding the line) | a device didn't answer |
| green 2 | storage: the settings, the IMU level, the servo calibration (NVS), the SD card, the black box | NVS / the SD card | no SD card |
| yellow | the rest: the web task, the battery, the servos, the menu, the health monitor | the network / the tasks | - |

**Live**

| LED | Meaning |
|---|---|
| yellow | the pulse: a 100 ms flash every second; servos driven (walk, manual, the calibration, the servo test): on with a 100 ms dip every second. Not changing = the control loop is stuck |
| green 1 | Wi-Fi: on = hotspot / connected, 2 Hz = joining a network, a double flash every second = the fallback hotspot, off = off. Bluetooth mode: the gamepad - on = connected, 2 Hz = waiting for it / connecting, off = none paired |
| green 2 | the controller: on = a remote holds the control token and its commands are fresh, 1 Hz = it holds it but nothing fresh comes, off = nobody |
| red | the OLED's problems: on = any, 4 Hz = a critical one (battery low, servos off, controller lost, Wi-Fi starved of memory) |

## Problems on the OLED (2026-10-26, `diagnostics/health.h`, `problemScreen.*`)
The robot says what is wrong itself (user: "potrzebujemy na samym robocie jakiejś informacji w przypadku kiedy
występują problemy"; B32 - the Wi-Fi died of memory and nothing showed it). `Health::Monitor` (Arduino-free, host
tested `test_health`) is fed once a second by the control loop; a problem counts after its condition held for its onset
time and clears 3 s after it is gone:

| code (robotState `problems`) | OLED line | when |
|---|---|---|
| lowMemory | MEMORY 9K blk 4K | heap (MALLOC_CAP_8BIT) < 12 KB or its largest block < 6 KB, 2 s |
| wifiStarved | WIFI STUCK: NO MEMORY | largest block < 4 KB, 5 s - the Wi-Fi can't take in frames (B32) |
| wifiDown | WIFI AP NOT RUNNING | the access point is not up, 10 s |
| sdMissing / sdErrors / blackboxDropping | NO SD CARD / SD ERRORS n / BB DROPPED n | no card; the count grew in the last 10 s |
| imu | IMU NOT FOUND / NOT LEVELLED | no sensor, or a failed calibration with no level reference, 10 s |
| batteryLow | BATTERY LOW 6.61V | measured low, 2 s (no battery at all - USB only - is no problem) |
| overruns | SLOW TICKS n/10s | >= 3 overruns within 10 s |
| controllerLost / servosOff | CONTROLLER LOST / SERVOS OFF: TIPPED | at once |
| restarted | RESTARTED: LOW POWER / CRASH / WATCHDOG / NO MEMORY | the first 60 s after such a boot |

- **Popup**: a new problem replaces the screen with the list (up to 4 lines, "+k more"); a short PRESS closes it (and
  does nothing else - no menu pick), it closes by itself after 8 s. While a problem is active every screen has a
  **blinking `!n`** in its bottom right corner; **joystick RIGHT** (towards it) opens the list again - not in the
  calibration / servo test, where RIGHT picks a joint / leg.
- **The remotes**: robotState `problems` (codes, only when any) - the simulator's stats warnings ("ROBOT: ..."); the
  black box event `EV_HEALTH` (15: a = problem, b = 1 appeared / 0 cleared, text = the OLED line) - `blackbox.py
  summary` lists them, the simulator's log panel too.
- **Self-repair, the menu only** (no servo is driven; walk / manual: only the popup): wifiStarved for 10 s -> the web
  task restarts the access point (clients closed, `softAPdisconnect`, Wi-Fi off, `startHotspot`); still starved 20 s
  later -> `esp_restart()` with a note in RTC memory (`restartNote.*`) -> after the boot "RESTARTED: NO MEMORY".
- **Test hook** (menu only, like `testReset`): `{"type":"testHeapHog","data":{"leaveKb":N}}` fills the heap with 512 B
  blocks until N KB are left (fragmented, as B32), 0 frees them. Tested 2026-10-26 over serial: leaveKb 10 -> lowMemory
  in 2.6 s, freed -> cleared; leaveKb 2 -> lowMemory, wifiStarved, the Wi-Fi restarted at 10 s of starvation, the board
  at 20 s more, "restarted: no memory" after the boot.

## Servo calibration (menu item, any build)
For re-seated servo horns. All legs go to the reference pose computed with the calibration being edited
(one leg every 0.4 s): **coxa straight out along its mount direction, femur level, tibia vertical**.
L/R walk through the 18 joints (leg 1 coxa, femur, tibia, leg 2 coxa, ...); the selected joint twitches
once (6 deg) so it can be found. U/D move it by 0.5 deg in its geometric direction (femur up/down, tibia
foot towards/away from the body, coxa counter-clockwise/clockwise from above) by changing its offset.
Do the femur before the tibia - "tibia vertical" assumes a level femur. A step that would leave the servo
travel is refused (`LIMIT: re-seat horn` - the horn is a spline tooth off). PRESS saves to NVS and prints
all offsets to serial as `Board::LEGS` rows (paste into `boardConfig.h` to make them the defaults); every change is
logged too. Leaving with unsaved changes keeps them until reboot.

Storage: `LegConfig` (`hardware/legConfig.*`) - NVS namespace `hexcal`, key `offsets` = 18 floats in
degrees, [leg][coxa, femur, tibia]. Loaded at boot over the `Board::LEGS` defaults (logged as
`Servo calibration -> saved (NVS)` / `defaults (boardConfig.h)`); corrupt data (non-finite, |x| > 360) is
ignored. `inverted` always comes from `Board::LEGS`.
**Lost save (2026-10-18)**: the OLED said SAVED, after a reboot `offsets NOT_FOUND`. Dump of the NVS
partition (`esptool read_flash 0x9000 0x6000`): all four versions of `hexcal/offsets` were marked erased,
the partition was nearly full of Wi-Fi stack entries (`sta.apinfo` 700 B, `ap.mac`... rewritten at every
boot - Arduino's `WiFi.persistent(true)` default, plus the old client mode). Since then
`WiFi.persistent(false)` and the save reads the value back (SAVE FAILED if it differs). The partition was
erased on 2026-10-18 (`esptool.py --chip esp32 erase_region 0x9000 0x6000`); after a boot it holds only
the PHY calibration and one Wi-Fi entry (1 of 6 pages used). The NVS partition survives normal uploads; `pio run -t
erase` wipes it. Logic in `diagnostics/calibrationLogic.h` (host tested), UI in `calibrationMode.*`.

## Servo test mode (`servo-test` env)
Nothing is sent to any servo until started. On-board joystick: L/R leg 1-6, U/D joint (coxa, femur,
tibia, whole leg), PRESS start/stop a +-20 deg sweep around 72.5 deg (4 s cycle). Changing the selection
stops. Stopped servos keep their position. OLED: selection, servo channel, angle, pulse, raw button states.
Serial log on every button event. Logic in `diagnostics/servoTestLogic.h` (host tested).

The sweep uses raw servo commands (no calibration). The last U/D option, **CAL POSE**, poses all legs with
the current calibration (offsets from NVS or `Board::LEGS` + `inverted`, through `LegMath` like the kinematics): coxa 0, femur level, tibia
vertical - all six legs should look identical. Legs move one after another (0.4 s apart) to avoid the
current spike of 18 servos starting at once. A leg whose calibration would put a joint out of the servo
travel is skipped and shown as `ERR legs n`. Expected commands with the `Board::LEGS` offsets
(coxa/femur/tibia): leg 1 73/85/104, 2 73/88/109, 3 78/82/101.5, 4 73/80/109, 5 69/82/98, 6 79/86/99.

## SD card over Wi-Fi
No card swapping during development: connect to `H2S_HEX`, then from `firmware/`:
```sh
tools/sd.py tree                 # list everything
tools/sd.py push sdcard          # upload the web app from the repo
tools/sd.py put sdcard/assets/js/main.js /assets/js/main.js
tools/sd.py pull / sdcard        # download the card
tools/sd.py get|rm|mkdir <path>
```
API (`web/fileApi.*`, registered before the catch-all static handler): `GET /api/ls?path=`,
`GET|PUT|DELETE /api/file?path=`, `POST /api/mkdir?path=`. PUT body is the raw file
(`application/octet-stream`), written to `<path>.part` and renamed when complete; parent directories are
created. Paths are checked by `web/sdPath.h` (absolute, no `.`/`..`, host tested). No authentication beyond
the access point password. The ESP32 (no native USB) cannot appear as a USB drive.

**Shared by the tasks** (2026-10-23, cleanup B4, `hardware/sdCard.*`): the black box writer, AsyncTCP (this API, the
web app's files, `/api/blackbox`) and the web task (serial `fileGet`, `blackboxList`). FatFs is thread safe, but
the black box's remount after a write error (unmount + mount) is not safe under another task's operation or
an open file (the old fds become invalid, new files may reuse their numbers). Short operations run under
`SdCard::Guard`; a download, an upload or a serial transfer counts as an open stream (HTTP: until the request's
connection closes); the remount waits while one is open (or closed < 1 s ago) and is retried later. DELETE or PUT
of the file being recorded answers 409 "being recorded" (FatFs here does not lock open files - `FF_FS_LOCK` 0).
The remount itself is tested at boot by the `cpu-profile` env (below); the black box's path after a real write
error can't be provoked on the good card.

**The driver** (2026-10-23, cleanup F-SDSPI): the ESP-IDF SDSPI driver (`esp_vfs_fat_sdspi_mount`, in the Arduino
core's prebuilt IDF 4.4) instead of the Arduino `SD` library - `SdCard::begin` / `fs()` give the same `fs::FS` /
`File` API (`VFSImpl` over the `/sd` mount). Data blocks go by DMA (the task sleeps; commands and the card's busy
time are still polled), CRC on, multi-block reads / writes, the card's busy timeout 5 s instead of 500 ms (B16).
Mounted from a task on core 0 (the SPI interrupt goes to the core that sets the bus up - not the control loop's).
IDF 4.4 leaves the clock at 400 kHz unless it is >= 20 MHz (`sdmmc_init_host_frequency`) - `SdCard` sets a slower
one itself. SD_MMC (native, 4-bit) is not possible: fixed pins, the board wires the card to VSPI. Measured
(`cpu-profile` env, the robot's card, Arduino 4 MHz -> SDSPI 20 MHz): raw reads 435 -> 1370 KB/s, writes like the
black box's 381 -> 889 KB/s (flush 35 -> 14 ms), downloads over Wi-Fi 176 -> 230 KB/s with core 0 idle 12 -> 29 %,
uploads 142 -> 170 KB/s (5 of 5 without "write failed"), walk mode while downloading: loop max 8.6 ms, 0 overruns,
the black box 0 dropped, 0 errors. A card the Arduino driver had left unusable after a watchdog reset mounted again.

**Files go out through `SdCard::fileResponse`** (2026-10-23), never `request->send(fs(), path)`: the file is read in
the async_tcp task on core 0, one read per ACK event, and AsyncTCP's event queue has no limit. When that task falls
behind, the queue grows (100-450 events) and eats the heap; at ~2 KB free the Wi-Fi stack stops for good (no ARP
answers, the station still associated; the board itself fine) - cleanup B17, found with the `cpu-profile` env. With
the Arduino driver (busy-wait reads, half of core 0) also IDLE0 starved and the task watchdog reset the board (B15).
Now `fileResponse` sends nothing while the free heap is under 16 KB (`RESPONSE_TRY_AGAIN`: the queue drains, the
library asks again on the next ACK or poll) and sleeps 2 ms after every read (a shorter queue, core 0 left for the
rest; 230 KB/s). Tested: 26 downloads of 5 MB in a row fine; three at once - without the brake the Wi-Fi died in 4 s,
with it 4 of 6 finished and the Wi-Fi stayed up (parallel big downloads can still time out - one at a time is the
supported case). Uploads: the TCP window keeps the queue short; `fileApi` sleeps 2 ms after each written part (the
driver polls the busy card). The CLI still retries a failed upload (cleanup B16).

**Diagnostics** (`pio run -e cpu-profile -t upload`, `diagnostics/cpuProfile.h`): at boot the SD read speed, a
remount and a 1 MB write like the black box's; then a `PROFILE` line a second on the serial port - core idle loops,
heap, AsyncTCP's queue (needs a one-line probe in that env's library copy, see `cpuProfile.cpp`), the downloads'
reads, the black box's slowest write / flush.

## Control loop
**Flash speed (2026-10-31)**: 80 MHz QIO (`board_build.f_flash` / `flash_mode` in `[esp32]`; was esp32dev's 40 MHz
DIO). The code runs from the flash through a 32 KB cache: on the slow bus the planner's tick took 4.8 / 8.5 / 12.1 ms on
three builds that never changed it (where the code landed in the cache); at 80 MHz QIO 5.4 ms, the IMU read 3.8 -> 2.2,
the overruns while walking 10 -> 0 a minute (`walkbench`: 60 s over serial, the memory tests' drive sticks).

`loop()` (core 1) runs at a fixed 50 Hz (`ControlLoop`, `xTaskDelayUntil`; an overrun is counted and the
schedule restarts from now). Each tick:
1. latest command from `CommandMailbox` (FreeRTOS queue of length 1: the WebSocket handler in the AsyncTCP
   task overwrites, the loop peeks - only the newest command matters, no torn reads);
2. `BoardUi.update` - joystick polling, servo test / calibration (they drive the servos instead);
3. otherwise `controlTick`: `GaitDriver` (`control/gaitDriver.h`, host tested) - command -> gait planner ->
   IK -> `LegMath::toServoAngles` -> servos; a stale command = centred joysticks = the robot stops;
4. the OLED (`DisplayPager`): a frame is 17 ticks (340 ms) - one tick draws it into the buffer (~2 ms),
   then each tick sends half of an 8 px row (64 x 8 px, ~2.5 ms). A full `sendBuffer()` would hold the
   shared I2C bus (PCA9685, IMU; 400 kHz) for most of a tick; a whole row per tick was ~4.5 ms.

The status screen shows the network, the command in effect, `h<body height> <legs> v<speed %>` (legs in
the planner's order, `^` = in the air) and `loop <max work ms> over <overruns>` (max over the last frame).

Time per part of the tick (longest over the last display frame) goes out in `robotState.partsUs`
(battery, board UI, gait, servo writes, display drawing, display send). Measured 2026-10-19 in the menu:
loop 7.2 -> 3.0 ms after reading the battery once with the ADC characterised once (`analogReadMilliVolts`
characterises it on every call: 0.7-2.2 ms -> ~0.5 ms) and the display changes above. Walk mode (gait,
16 PCA9685 writes) measured over Wi-Fi the same day, walking with the phone:
- servo writes 6.8 ms: one I2C transaction per servo -> `Servo::setAngles` writes runs of consecutive
  PCA9685 channels in one transaction each (register auto-increment): 2.1 ms;
- the AsyncTCP task (priority 10, any core) preempted the control loop (priority 1, core 1) for every
  packet: drawing and the battery read took 2-4x longer than in the menu -> AsyncTCP pinned to core 0
  (`CONFIG_ASYNC_TCP_RUNNING_CORE=0` in `platformio.ini`), `loop()` at priority 12
  (`CONTROL_LOOP_PRIORITY`); the `JSON:` echo of received packets on the serial port at most every 500 ms
  (removed 2026-10-20: the serial link replaced it, the black box records the commands) and a 2 KB serial TX buffer (a log line no longer waits ~9 ms for the UART);
- the gait planner while walking, 16 ms median / 26 ms max of the frame maxima, up to 46 ms in single
  ticks of the posture transitions: the neutral points (recomputed every 0.5 mm of height, at every
  posture stage) scanned each leg's reach on a 0.5 mm grid -> edge search, same results
  (`docs/gait.md`): planner 4.5 ms median / 6.9 ms max walking, 4.8 ms max standing up / lying down.

Result (walk mode, phone, fast walking + turning + raising the body to 95 mm + posture changes, 90 s):
loop 9 ms median, **13 ms max, 0 overruns** (before: 47 ms max, 103 overruns). Per part, median / max:
battery 1.0 / 1.8, gait 2.7 / 6.9, servos 2.2 / 2.5, drawing 4.0 / 5.3 (own tick), display send
2.3 / 2.7 ms.

2026-10-25, the user's black box 00065 (walking fast with LEVEL on, the body tilted against a held board): 327
overruns in 143 s, ticks up to 31 ms. The fixed part of the tick had grown to ~6 ms (the IMU read 2.2 ms since the IMU
work) + the OLED after the planner (drawing up to ~6 ms on its tick, a piece 2.5 ms every other tick); walking tilted
the planner takes up to ~15-18 ms. Two changes (the motion changes only in that LEVEL acts on an IMU reading one tick
older - the test model's lag, measured on this firmware in 00066, includes it):
- **The IMU is read on core 0** (`hardware/imu/imuTask.*`, priority 11 - above AsyncTCP's 10 since the review: file
  serving must not delay it; if the task can't be created the loop reads the IMU as before, its stack in the black
  box's system record): the loop asks for a read at the start of the
  tick and takes the one finished in the previous tick (20 ms older); the I2C bus is free meanwhile (the planner only
  computes), the servo writes after it find the read done (`Wire` holds a mutex per transaction - at worst they wait).
  `partsUs` IMU = the task's read. The `imu-probe` build still reads in the loop (it also reads raw registers there).
- **The OLED only with time left**: drawing a frame only while the tick's work is below 12 ms, sending a piece below
  16 ms - else the next tick (the display refreshes slower while walking hard); after 1 s of waiting it goes anyway
  (the screen never freezes). `partsUs` and the loop max are per 17 ticks whether it drew or not.

On the board (servos unpowered, the simulator controlling over Wi-Fi, 158 mm/s, step 30, LEVEL on + the TILT stick,
195 s): slowest tick 21.0 ms, 5 overruns (00065: 31 ms, 327). In the menu the display send now sometimes waits for the
IMU's read (2.5 -> 4.5 ms) - nothing else runs then.

The dropped link in 00063 (two Wi-Fi stations): at 8 s the free heap fell 31 -> 13 KB within a second (the minimum
3 KB, the largest block 1.5 KB), the app's WebSocket ended at the same moment and the heap never came back; the ticks
were fine then (5 overruns). The recording could not say why - since 2026-10-25 the black box logs `EV_LINK` (14):
a WebSocket connected / disconnected / error (client id, IP) and a Wi-Fi station joined / left (MAC), each with the
free heap - the next one shows who connected or went away and what it cost. Outside a session (the menu: the phone
usually joins and connects there) the last 8 link events are held and written at the start of the next session (negative
times in `summary`); a disconnect carries the IP kept from its connect (the library has dropped it by then). A WebSocket
"error" is rare: the library raises it only for a close frame with a code over 1001 - TCP errors / timeouts end as a
plain disconnect.

### Walking (`GaitDriver`)
- Joysticks (user, 2026-10-19 - before: left = walk x/y, right x = turn): left y = forward / back, left
  x = turn (right = clockwise, 0.6 rad/s); right x = sideways (crab), right y = body height (20 mm/s).
  Walking up to 160 mm/s - the speed vector (left y, right x) is limited as a whole. Deadzone +-5. Fast walking while turning can stall the planner (`docs/gait.md`).
- Planner body frame on the robot: +Y forward, +X right, Z up (right handed, matches the calibrated coxa
  direction). Planner legs: left front, left middle, left back, right back, right middle, right front -
  mapped to firmware legs 1-6 by `Board::LEG_AT` in `boardConfig.h`. **Unset (0) = the legs are not driven at all.**
- Servo travel for the planner from the calibration (`gait/servoLimits.h`); coxa: planner angle =
  firmware angle + `coxaCenter`.
- Start (every time Walk is picked in the menu): legs go one after another (0.3 s apart) to the **rest
  pose** (lying on the belly) - the only unsmoothed move (servo positions unknown before). Then the planner
  runs: the web app's STAND UP (`active: true`) stands the robot up smoothly to `BODY_STAND_HEIGHT` (80 mm since 2026-10-19, user; was 50),
  LIE DOWN lays it down (`docs/gait.md`, "Postures"). A stale command (lost connection) stops the robot
  but keeps the posture. OLED: `REST`/`UP..`/`WALK`/`DOWN`, body height, legs, speed scale.
- `BODY_REST_HEIGHT` (20 mm, coxa plane above the floor lying on the belly) is a guess - measure it.

## Board hardware (from `hardware/Schematic.pdf`, CircuitMaker export)
- **Battery voltage sense on IO33 (ADC1_CH5)**: `VBAT -> D1 zener MMSZ4692T1G (6.8 V, low current type,
  specified at 50 uA) -> R61 30.9k -> IO33 -> R62 9.53k -> GND`.
  `V_adc = (VBAT - Vz) * 9.53 / (30.9 + 9.53) = (VBAT - Vz) * 0.236`. An offset ("expanded scale")
  voltmeter: the zener removes ~6.8 V, the divider scales the rest - 2S 8.4 V -> ~0.38 V, 7.4 V -> ~0.14 V,
  below ~7 V it reads ~0 (zener knee; ~40 uA at 8.4 V, softer knee at lower currents).
  Safe if the zener fails short: the divider alone gives 8.4 * 0.236 = 2.0 V < 3.3 V. Only an open R62
  would put the battery on the pin, and then through 30.9k (~0.15 mA into the clamp diode).
  Firmware notes: 0 dB attenuation (range up to ~1 V), the ESP32 ADC is inaccurate below ~100 mV, Vz has
  +-5 % tolerance -> calibrate against a multimeter (at least two battery voltages). Not used yet.
- **On-board joystick (JS1, ALPS SKQUCAA010)**: COM to +3V3, A/B/C/D/Center straight to IO39, IO34, IO36,
  IO35, IO32 - **no pull-down resistors** (confirmed): UP 36, LEFT 39, RIGHT 35, PRESS 34 float when not
  pressed (GPIO 34-39 have no internal pulls); DOWN 32 has a working internal pull-down.
- **Power**: battery 2S -> UBEC 6 V -> PDB (traces only) -> servos, and -> H1 pin 1 -> D5 (SS14) -> board
  +6V. USB VBUS -> D2 (SS14) -> board +6V. The two diodes OR the supplies: USB powers the board only,
  **never the servos** (D5 blocks) - on USB alone the servos get nothing (seen by the user). +6V feeds the
  3.3 V regulator (NCP1117). CP2102N with auto-reset/boot via two BC817 (DTR/RTS).
- **H1** (Molex 22-28-4063, to the PDB): 1 +6V in, 2 ESP_PWM_0, 3 ESP_PWM_1, 4 PCA_0, 5 GND, 6 VBAT.
  The PDB has no VBAT trace - the battery sense needs a wire from the battery + (before the UBEC) to H1
  pin 6, with ~1 k in series at the battery end (pin 6 is next to GND; a chafed thin wire must not short
  the 2S pack). It draws ~40 uA at 8.4 V, nothing below ~6.8 V.
- The battery sense measures the battery, not the 6 V servo rail after the UBEC - a current-limited UBEC
  would sag the servos while the battery looks fine.
- **UBEC = Pololu D24V150F6** (6 V, 15 A typ., ~32 A instantaneous limit, board "reg18b 0J9727"; photos
  `hardware/0J7409.1200.jpg`, `0J7424.1200.jpg`). Step-down: on 2S a sagging battery puts it in dropout
  and the servo rail drops with the battery - the likely cause of legs "losing strength" for a moment.
  Its PG pin (open drain, low below ~85 % = ~5.1 V) could go to a free GPIO to log servo rail sags.
- **Battery sense limits** (pin <= 3.3 V): safe even with a shorted zener up to ~14 V (3S, 12.6 V -> 3.0 V);
  zener intact up to ~20.8 V; measurable up to ~10.8 V at 0 dB attenuation, ~17 V at 11 dB. 2S: use 0 dB
  (~0.38 V at 8.4 V). 3S: 6/11 dB. 4S would need a smaller R62.
- **Battery in firmware** (`hardware/battery.*`, math in `batteryMath.h` host tested): read every tick;
  OLED shows the averaged voltage (menu and walk title line) and in WALK also `m<min>` = lowest value of a
  ~60 ms filtered signal in the last full second (sags under load). `LOW` under 3.5 V per cell, `BAT<7V`
  when the ADC reads raw 0 (at 0 dB the ESP32 ADC reads 0 below ~75 mV and `analogReadMilliVolts` then
  returns a constant ~75 mV - the raw value decides). Serial log every 5 s with pin mV and raw.
  `Board::BATTERY_CELLS`, `BATTERY_OFFSET_V`, `BATTERY_SCALE` in `boardConfig.h`; `Battery::calibrate` = two point
  calibration. **Calibrated 2026-10-18** (lab supply, pin mV from the serial log, least squares):

  | VBAT | 7.00 | 7.40 | 7.80 | 8.20 | 8.40 | (6.47) |
  |---|---|---|---|---|---|---|
  | pin mV | 147 | 219 | 299 | 386 | 429 | ~78, raw ~11 |

  `VBAT = 6.301 + 4.929 * V_pin`, error +-0.03 V. The nominal values (6.8 / 4.24) read 0.3-0.4 V high: at
  tens of uA the zener conducts from ~6.3 V. Measurable from ~6.7 V; LOW (2S) under 7.0 V.
  **Plan (user): move to 3S later** - the regulator then has headroom above 6 V + dropout.

## Known issues / to do

- **On-board joystick inputs are high impedance.** Pins 36, 39, 35, 34 are input-only with no internal
  pull resistors (`INPUT_PULLDOWN` does nothing there), 32 is also touch pad T9. The board's pull-downs are
  weak or missing: touching the pins can register a press (known to the user, hardware issue). Buttons read
  1 only while pressed (verified with the servo test), so polarity is right. GPIO 36/39 also have an ESP32
  silicon erratum (spurious short pulses while Wi-Fi/ADC is active) - interrupts would see them (the old
  interrupt `Joystick` class, removed 2026-10-20); `BoardUi` polls with a 30 ms debounce instead. A touch would have to last 1.5 s to
  leave the walk mode. Hardware fix: ~10 k pull-downs.
- `lib_deps` dropped `rene-mt/SH1106` and Adafruit MPU6050 (unused; display uses U8g2, IMU uses
  electroniccats/MPU6050).

## Gait planner port (`src/gait/`)
1:1 port of `sim/src/main/java/pl/siarko/robot` (`RobotGeometry`, `Frames`, `LegKinematics`, `SupportPolygon`,
`LegClearance`, `GaitPlanner`) - **keep both in sync**. Units mm/rad/s like the simulator. Differences:
- Servo travel is a parameter per leg (`JointLimits`: centre +- half of each joint in geometric angles).
  `simulatorLimits()` = the simulator's symmetric model (tests); on the robot it must come from the
  calibration - the real ranges differ (tibia about -14..131 deg instead of 0..145).
- `reset()` returns false instead of throwing; an unreachable neutral point at some height keeps the old
  points (`hasNeutralError()`).
- Pure caches (cos/sin of mount angles and of the last yaw, one IK shared by the reach and clearance
  checks in `isLegFeasibleAt`) - same results.

**Verification**: `GaitTraceExport` (sim test, run on request) records commands + full output per tick to
`test/test_gait/trace.csv`; `test_gait` replays it. The native env uses double math functions like Java
(`GAIT_DOUBLE_MATH`, `-ffp-contract=off`) -> **bit-identical, checked bit for bit** (since 2026-10-23, cleanup
T-PARITY; before: a 1e-3 mm tolerance, the stability margin parsed but not checked): 12790 ticks, every tick the pose
incl. roll / pitch, speed scale, stability margin, governor scale, phases, the feet and the neutral points; a failure
names the line, tick, column and leg with both values in hex float. Scenarios beyond the walking ones: the tuning
switches (`maxJointSpeed`, `governorK` 0, `minStanceKnee` / `maxCenteredStepOffset` 0, the step height slider with
`maxStepHeight()`) and one planner reused across `resetResting` / `reset` like `GaitDriver` (rows `C`, `H`, `r`,
`z`). Regenerate the trace whenever the planner changes:
```sh
cd sim && mvn test -Dtest=GaitTraceExport -Dgait.trace=../firmware/test/test_gait/trace.csv
```
On the robot the float functions are used (`sinf`...; `::sin(float)` would silently use double).

**ESP32 timing** (`gait-bench` env: replays the trace from the SD card - the same format since 2026-10-23, it had
stopped at the first tick after the 2026-10-22 format change - never drives servos; prints the
worst tick of each run, tilted or not):
mean 2.3 ms, worst 10.8 ms per tick walking tilted, 7.9 ms level (budget 20 ms; 2026-10-20, the trace with
walking tilted); 2026-10-23 (the T-PARITY trace, 12790 ticks, 21 runs incl. four legs, dance, tuning variants):
mean 1.7 ms, worst 7.3 ms, no tick over 10 ms. Walking tilted first took 22.5 ms (level runs 18.6): `timeToLimit` bisected 12 steps (now 5),
`isFeasible` computed every leg's clearance segment twice with an IK each (now once, from the reach check's
IK), a blocked tilt step bisected 12 steps (now 6). Float vs Java: the ESP32 computes in float with FMA, the
trace in double - the phases part after ~1000 ticks and each build's timing follows its own path a little.
```sh
tools/sd.py put test/test_gait/trace.csv /gait/trace.csv
pio run -e gait-bench -t upload && pio device monitor
```

Hooked into the control loop by `GaitDriver`, see "Walking".
