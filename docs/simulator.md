# Simulator (`sim/`)

Java 17+, Processing 4.5.7 (JOGL 2.6 with natives from Maven Central), Maven. Run: `mvn compile exec:java`,
or open `sim/pom.xml` in IntelliJ and use the shared `Main` run configuration (`sim/.run/`).

## Packages

| Package | Role |
|---|---|
| `pl.siarko.robot` | **portable core**: `RobotGeometry`, `LegMount`, `LegKinematics`, `JointAngles`, `BodyPose`, `Frames`, `ServoModel` |
| `pl.siarko.robot.gait` | `GaitPlanner`, `SupportPolygon`, `LegClearance` - see `gait.md` |
| `pl.siarko.di` | own small DI container (`ObjectManager`, `@AutoDependency`); errors -> `DependencyInjectionException` |
| `pl.siarko.sketch` | Processing app: `Hex` (PApplet), `Config` (app settings + leg colours) |
| `sketch.kinematics` | `HexModel`, `ServoTravel` (the servo travel in force), `LegMovementAreaResolver` |
| `sketch.kinematics.gait` | `IGait` implementations: `FreeGait` (default), `ManualControlGait`, `RobotGait`, `ReplayGait` |
| `sketch.models` | rendering: `HexLeg`, `HexBody`, STL loading (assets on the classpath) |
| `sketch.uiLib` | own GUI library loaded from `assets/gui/gui.xml` via XStream - **work in progress, don't restructure** |
| `sketch.io` | gamepad (jinput), serial, WebSocket client |

## Geometry and units

Everything in **mm and radians**. STL models are in mm; the real robot matches them (front/back coxa axes
74 mm apart - measured).

- Legs: coxa 27, femur 42.5, tibia 89 mm, servo range 145 deg, tibia servo neutral at
  `TIBIA_ANGLE_OFFSET` = 72.5 deg of knee bend.
- `RobotGeometry.LEGS`: coxa axis positions (+-37/+-70 and +-50.5/0), `frameAngle` (0 or 180 deg - legs
  on -X have rotated frames), `coxaCenter` (+-45 deg for front/back legs, 0 middle).
- Legs are numbered around the body (0..5), so neighbours are i-1 and i+1.

### Frames (`Frames`)
- **world**: fixed to the ground, z = 0 floor, z up.
- **body**: origin at the body centre (coxa plane), rotated by `pose.yaw`; floor at z = -height.
- **leg**: origin at the coxa axis, rotated by `frameAngle`; IK input.

## Controls (temporary)
Like the robot (firmware `GaitDriver`, web app) since 2026-10-19: left stick = forward/back + turn, right
stick = sideways + body height. On-screen joysticks work without a gamepad (gamepad: `input` group,
`/dev/input/event*`; its Y direction unverified). Free gait panel: servo model on/off, speed at full stick
(20..160 mm/s, like the web app), step height (10..40 mm). STAND UP / LIE DOWN button (or R): the robot when
controlling it, the local free gait when not connected. Under the right joystick "Right: height / crab" /
"Right: TILT" (also gamepad button 3 - Y on an Xbox-style pad, unverified): in TILT the right stick's
deflection is the body tilt (right = the right side down, forward = the front down, full = 20 deg), nothing
walks - the local free gait and, controlling it, the robot (`controlUpdate.tilt`).

**Handedness** (fixed 2026-10-19): Processing's axes are left-handed (y down), the robot's right-handed;
`Hex.draw` flips y after the camera rotation. Before, the simulator was the robot's mirror image (user: the
real right front leg moved, the simulated left front) and the stick x was negated to look right.

## The robot over Wi-Fi or serial (2026-10-19 / -20)
Serial (connection list: Serial; the first CP2102 port, 921600 Bd) does exactly what Wi-Fi does - the same
messages, one per line (firmware `docs/firmware.md` Serial link); the robot's log lines appear on the
console as `ROBOT: ...`.

The PC joins the robot's hotspot `H2S_HEX` (internet by cable); WiFi + `192.168.4.1/ws` (defaults) ->
Connect. Control robot, Mark in log (an event in the robot's black box) and the status line (REC #marks
while the black box records) are shown only while connected; the STAND UP / LIE DOWN button
only when it does something (not connected: the local gait; connected: only when controlling). **While
connected the view always shows the robot** (the Robot gait is switched on by itself, the
previous one back on disconnect - never the local planner). `RobotLink` (`sketch.io`) asks for the `telemetry` (does not take the control token - the old
`setSelfAdmin` on connect did, any first message grabs a free token) and keeps the latest `robotState`
(status line under the checkbox: mode, posture, height, battery, loop time, lost samples, `late Nms` = the telemetry
arrives that much later than at its best - `LinkLag`, shown from 100 ms). `RobotGait`: the
robot's ticks (only in its walk mode - in the menu nothing moves) played back 150 ms late in its own time (Wi-Fi bursts; resync after a
stall or a robot restart) through the servo model - the same drawing and statistics as the free gait.
**Control robot** checkbox: takes the control token (`takeControl` - the phone's commands are ignored
from then on; unchecking frees it, the next remote to send takes it) and sends `controlUpdate` every 50 ms
like the web app, only while the robot accepts it (walk mode, gait started, fresh state): the on-screen / gamepad sticks in the robot's
mapping (left = forward/back + turn, right = sideways + height), the speed and step sliders, the STAND UP /
LIE DOWN button (starts from the robot's posture - taking over a standing robot does not make it lie down). The
status line ends with UP / DOWN (controlling), NO CONTROL (another remote holds the token) or not walking.
Until 2026-10-19 evening the simulator did not take the token: with the phone connected first its commands
were silently ignored (user: "the simulated robot moves, the real one doesn't").

## Manual (2026-10-19)
Mode **Manual**: every leg set by hand, no gait - the robot's manual mode is the same puppet. Pick a leg
(Leg 1-6 = planner legs LF, LM, LB, RB, RM, RF), then the **sliders** (coxa from the leg's mount direction,
femur from level, tibia bend; degrees) or the **sticks**: left = the foot in the body's horizontal plane
(forward / sideways), right Y = up / down, 50 mm/s at full stick. Starts from the legs as they are. The old
mouse plane selection (CTRL + drag: on the horizontal plane at the foot's height, ALT + drag: on the
vertical plane along the leg) sets the foot - through the drawn body pose (until 2026-10-19 evening it
assumed the body at the world origin, wrong after walking); connected it moves the robot's leg. Not connected:
the simulator only.

Connected and controlling, the mode list switches the robot: **Walk = walk, Manual = manual** (`setMode`,
also from the robot's menu; ticking Control robot - or reconnecting with it ticked - switches the robot
into the simulator's mode too, from its menu with the 1 s start delay; until 2026-10-19 evening it did not
from the menu and the robot stayed there - user). In manual the simulator first takes the robot's pose over
(when `robotState.holding` and a telemetry tick with all legs) and only then sends its angles every 50 ms
(`manualPose`) - never angles it made up while the robot was elsewhere. The view is the robot's telemetry as
always; white lines = where the simulator wants the legs (the robot follows at 120 deg/s). Back to Free: the
robot steps its legs back to the frozen gait's pose, one at a time, and walks on (`docs/firmware.md`).

**Servo travel** (2026-10-24, `sketch/kinematics/ServoTravel`): the joints stay within each servo's travel, 1 deg
inside (the sliders span it, the sticks / mouse stop at it). Connected, that is the robot's own travel from its
calibration (`servoLimits`, docs/firmware.md) - a pose the robot would refuse can't be made; not connected the
simulator's model (+-72.5 deg around the mount direction / level / the tibia's offset). The Free gait's planner
plans within the same travel. (The drawn leg limit arcs still show the model.)

## Mode list (2026-10-19)
**Mode**: Walk (the free gait; the old Tripod / Quad gaits and their Gait list were removed 2026-10-22), Manual
(every leg by hand), Blackbox (recordings). Connected and controlling, Walk / Manual also switch the robot;
Blackbox leaves the robot as it is (the sticks send zeros meanwhile) and shows the recording even while
connected.

The label at the top edge (2026-10-24, user: "today it has to be guessed") says what the 3D view shows:
`SIMULATION - free gait / manual`, `ROBOT over Wi-Fi 192.168.4.1` / `over serial ttyUSB0` `- controlled from here` /
`- watching`, `RECORDING 00039.hbb` (`ViewState.describeShown`, unit tested; `simctl.py ui viewSource`).

## Replay (2026-10-19)
Mode **Blackbox** (gait Replay): a black box recording of the robot (`docs/firmware.md` Black box) played back
through the servo model, in the recording's own time - slow motion shows what the legs did before a stall
or a voltage dip. The panel at the bottom of the window: the path (a `.hbb` file or a directory: its newest
recording - `00001-1.hbb` counts as a later card's 00001; default `firmware/blackbox`, where `tools/blackbox.py pull`
run from `firmware/` puts them),
Newest, Load, Play / Pause, speed (0.1x-2x), jumps to the previous / next event; a status line (time, wall
clock from the remote, mode, posture, height, body speed over 0.5 s, speed scale, battery, tick time, the
last event); the time line - mode changes (blue), marks (yellow, M#), resets (red), gait start / legs not
driven (orange); click or drag to seek (the servo model replays the second before the target). Reader:
`BlackboxFile` (`sketch.io`), test on the firmware's own sample (`src/test/resources/blackbox/sample.hbb`);
the time line is a new uiLib element (`Timeline`).

**From robot** (2026-10-24, item 19): connected to the robot (Wi-Fi or serial), the dropdown at the right of the
panel lists its complete recordings - the one being recorded is not offered - newest first (at most 30, older ones:
`tools/robot.py blackbox pull`), with start time, length, size and `here` when a copy is already in
`firmware/blackbox` (also below it, e.g. `card1/`). The list is asked for each time the dropdown opens. Picking
one downloads it unless it is here (progress in the status line, ~65 KB/s over serial) and loads it. The pull
rules of `robot.py blackbox pull` (`cli.files.Recordings`): known by the header id, a different recording of the
same name goes to `00001-1.hbb`. While a list / download runs the telemetry is off (a download or the telemetry,
not both - user); over serial the robot sends nothing else during a file anyway, over Wi-Fi only `robotState`
(5 a second) goes on. Refused while Control robot is ticked. Code: `RobotRecordings` (`sketch.io`, test),
`ConnectionControls.openFiles` / `closeFiles` (Wi-Fi: `HttpFiles`; serial: `SerialFiles` over `ConnectionChannel`,
which queues the robot's messages and `FILE:` lines only during a transfer - the CLI's `RobotSession` shares the
queue, `cli.files.RobotChannel`). uiLib fix for it: an open dropdown's list gets the mouse before the views'
bounds are checked (the list opens upwards out of the replay panel).


The free gait runs the planner in fixed 20 ms ticks like the robot and sends each tick's joint angles to
`ServoModel` (portable core, to be ported to the firmware): per joint a latency, a proportional drive up
to the datasheet speed (Power HD 1810MG at 6 V: 460 deg/s) and an acceleration limit - not the servo's PID,
a curve that reaches the same speeds. Acceleration (20000 deg/s^2), full speed error (8 deg) and latency
(15 ms) are guesses, to be calibrated against the robot (slow motion video, later the robot's own stream).
With the model on (default) the leg models show the modelled joints, thin lines the plan; foot trails of
the last 2 s: thin = plan, thick white = model. The panel (`ServoMonitor`): the largest joint lag over the
last 2 s, the step height planned -> reached by the model (mean of the legs' last steps, the lowest) and
how late the modelled feet land (20 ms resolution - measured per tick).

Measured with these guesses (straight walk, simulator limits, 10 s): the joints are momentarily 13-37 deg
behind the plan (the most right after lift-off), but the steps lose only 0-2 mm of height (40 mm steps:
2-3 mm) and the feet land 20-40 ms late - why the robot walks well although the plans ask for 450-1000
deg/s: the peaks are short and the servo catches up before landing.

## Measured tilt (2026-10-25, the IMU)
The robot's IMU (its up vector: telemetry fields 27-29, robotState `imu.up`, the black box) next to the commanded tilt:
in the Robot and Blackbox modes two outlines of the body through the coxa joints (1.6 x, the body model would hide
them), **white = commanded, cyan = measured**, a line to the front and one along the body's up (it points down when
the robot is upside down). The measured one is the shortest turn taking the measured up to vertical - no Euler angles,
right in any orientation (`HexModel.drawMeasuredTilt`, `IGait.getMeasuredUp`, `sketch.io.ImuUp`). Text: the IMU line
under Mark in log (`RobotLink.describeImu`: tilt, roll / pitch while usable, levelled or not, the calibration's
progress), the replay's `imu tilt .. (r .. p ..) (cmd ..)`, `simctl legs` `measured`. **Calibrate IMU** (Control robot
ticked): the robot's level calibration - it must lie still on a level floor (firmware docs IMU).
When the robot leaves walk / manual by itself (its tip guard cut the servos, PRESS held, the controller lost - user,
2026-10-25: the view froze on the last telemetry and only unticking / ticking Control robot brought it back): the label
at the top says "robot in the MENU - SERVOS OFF: tipped over (55 deg)" (`RobotLink.describeIdle`), the cyan outline
follows the robot's `imu` messages (no telemetry in the menu; robotState's 5 a second moved it in steps - user):
played back 150 ms late like the telemetry (`RobotLink.liveImuUp`), robotState's when they stop, and **Back to WALK / MANUAL** (controlling only) sends the
mode again - never automatically: the servos would come on unasked; the robot refuses it while it lies tipped over.

## What is shown (2026-10-25, the user's convention)

Like good web design: what belongs to another mode is hidden (it never applies here - Manual's per-leg controls in Walk,
STAND UP while a recording plays); what belongs to this mode but can't act now is shown disabled (greyed out), its
tooltip says why (uiLib `setDisabled(reason)`, `docs/uilib.md` U8 / U9). The left panel scrolls when taller than the
window (U5). "Watching" = connected, Control robot off.

| Element | Walk | Manual | Blackbox | Disabled when |
|---|---|---|---|---|
| Connect, link type, status line | yes | yes | yes | - |
| Address field | yes | yes | yes | serial picked; connected |
| Control robot | yes | yes | no | not connected |
| STAND UP / LIE DOWN | yes | no | no | watching |
| Back to WALK / MANUAL | yes | yes | no | not connected / controlling; the robot didn't leave the mode by itself |
| Mark in log | yes | yes | no | not connected |
| Calibrate IMU | yes | yes | no | not connected / controlling |
| Leg limits, Schematic, Mode | yes | yes | yes | - |
| Walk section (servo model, four legs, LEVEL, dance, speed, step) | yes | no | no | watching (four legs, dance, speed, step); LEVEL: not controlling the robot; dance: four legs off |
| Manual section (the leg, coxa / femur / tibia) | no | yes | no | watching |
| Joysticks, Reset | yes | yes | yes: the recording's sticks at the playhead, read only (U11) | watching |
| Right stick mode | yes | no | yes | watching |
| Replay panel | no | no | yes | From robot: not connected; play / speed / events / time line: no recording loaded |
| Log (under the replay panel) | yes | yes | yes: the recording's events | neither connected nor a recording (and nothing logged yet) |
| Stats: ROBOT, IMU, charts | the robot / a recording | the robot | yes | no data: "—" with the reason (no battery reading...) |
| Stats: MOTION | yes | the robot | yes | as above |
| Stats: SERVOS | yes | the robot (the puppet has no model) | yes | as above |

The local simulation (not connected) has no board and no IMU: their stats sections are hidden there, not disabled.

## Log (2026-10-25, `ui/configurators/LogControls`, uiLib `LogList`)

At the bottom of the window, under the replay panel (one view, its height from the content - the replay panel only
in Blackbox). Live: the robot's events as they happen - the firmware's `event` message (`docs/firmware.md` Protocol),
in the black box's own words (`BlackboxFile.Event.describe`) - and the simulator's own lines (connected, disconnected,
link errors, who has the control, a protocol mismatch; `RobotLink.note`), with the local time; kept (1000) while
another mode is shown. Blackbox: the loaded recording's events with its clock, the line of the playhead highlighted
(kept in sight while it plays), a click on a line seeks there. Colours: red errors (reset, controller lost, servos
off, tipped, no start pose), yellow warnings (a refused mode, a failed IMU calibration, a link gone), green good
(connected, gait started, IMU levelled), blue marks; the whole line as the tooltip.

## Stats panel (2026-10-25, `ui/configurators/StatsControls`, `ui/stats/`)

The bottom of the left panel (user: the status lines under "Mark in log" and under the sliders wrapped and could not
be read). What the 3D view shows - the robot live, a recording at the playhead, the local simulation - one
`StatsSnapshot` filled by `StatsSources` (tested in `StatsSourcesTest`), drawn as rows with icons (uiLib `Icon`, the
shapes in `StatsIcons`); a row without a value shows "—", disabled with the reason; a section the source never has is
hidden ("What is shown"):
- the warnings on top (red; grey "no warnings"): no state, NO CONTROL, the robot in another mode than asked, SERVOS
  OFF, tipped / upside down, the protocol mismatch;
- ROBOT: battery (now, the minimum; green / yellow under 3.7 V a cell / red under the firmware's low 3.5), the
  longest tick lately and the overruns (yellow over 16 ms, red over 20), who controls / the link late / samples lost,
  the black box recording;
- MOTION: mode, posture, height; the speed over the floor / commanded and the governor; the stability margin against
  the required (red below, yellow below twice) - live it is derived from the telemetry in `RobotGait` (the stance
  feet's polygon from the commanded joints; a level floor), a recording has the planner's own, the local planner too;
- IMU: tilt, roll / pitch, levelled (auto) / the calibration; LEVEL's correction, the floor's slope, "slope beyond
  range";
- SERVOS (the servo model): the largest load and its joint, the largest lag, the step height planned / reached, the
  landing delay;
- LAST 10 s (the board only - not in the local simulation): charts (uiLib `Chart`) of the tick (a line at 20 ms), CPU
  per core, the free heap and its largest block, the battery (a line at the low limit). Live: a point per robotState
  (5 Hz; robotState `cpu` / `heapLargestKb` since 2026-10-25); a recording: refilled from the ticks / system records
  of the 10 s up to the playhead (seeking works).

Fixed row heights (uiLib has no size from the content - `docs/uilib.md` U2): the IMU, LEVEL and servo rows have two
lines. The panel is 20 % of the window wide (~200 px); the replay line under the time line keeps only the time and the
last event.

## Robot settings (2026-10-27, `ui/configurators/SettingsControls`, `io/RobotSettings`)
User: "musimy dodać możliwość zmiany ustawień z symulatora" - the robot's settings (docs/firmware.md Settings) without
typing passwords with its joystick. A folding section at the end of the left panel (`+ ROBOT SETTINGS`): Connection (the mode),
hotspot name / password / channel, network name (typed, or picked after Scan) / password, robot name (`name.local`),
Show pass., battery cells / low per cell, brightness, saver after; Read / Apply, a status line (the robot's Wi-Fi now:
state, network, IP, `.local` name, signal; the last result).
- Read: on connecting, on getting the control token (the passwords come only then - user's choice) and every 2 s while
  the section is open; the fields refill only when the robot's values change (what is being typed stays).
- Apply sends only the changed fields (`RobotSettings.changes`); each checked as typed with the firmware's rules (the
  red mark, the rule as the tooltip). A Wi-Fi field restarts the robot's Wi-Fi - a Wi-Fi link to it drops for a while.
  Connection (the mode): hotspot / wifi / bluetooth / disabled - to or from bluetooth the robot restarts (Bluetooth is
  set up at boot; the status says so; in bluetooth mode only the USB serial link reaches it). Pairing the gamepad is on
  the robot's screen only (Connection > Gamepad).
- Disabled with the reason: not connected; not controlling (Control robot - the token); the robot refusing changes now
  (it accepts them in the menu or lying down in walk mode; not standing, manual, the calibration, its own settings
  screens open).
- Over the CLI: `robot.py settings [--show]`, `robot.py settings set KEY=VALUE...`, `robot.py settings scan`.
- uiLib got for it: masked inputs (U13), `DropdownList.select` (U14).

## Joint load (2026-10-20, `sketch/kinematics/JointLoad`)
The static torque each joint holds against the robot's weight (715 g, weighed by the user), as a share of
the HD-1810MG stall torque (3.9 kg cm at 6 V). The weight is shared by the feet on the floor: the minimum norm
distribution balancing the force and the moments about the centre of mass (the body origin), feet that would
pull dropped; each foot pushes straight up in the world (the body may be tilted); torque = (foot - joint axis)
x force. In the air: swinging, or > 10 mm above the lowest foot (manual mode has no phases); lying on the
floor (height <= 20 mm) nothing. No dynamics, no friction, the legs' mass ignored - an estimate.
**Simulator only** (user: the robot's telemetry and black box already carry the joint angles, phases, height
and tilt - no point loading the ESP32 with it): `ServoMonitor` computes it every tick from the commanded pose
for the local planner, the robot (telemetry) and black box recordings (old ones too). The joint axes are drawn
green -> yellow (35 %) -> red (70 % and more) and thicker; the panel line "Load N % of stall (leg n joint)" is
the largest over the last 2 s.

| height | tripod: femur / tibia | six feet: femur / tibia |
|---|---|---|
| 30 mm | 75 / 51 % | 30 / 20 % |
| 50 mm | 59 / 34 % | 24 / 14 % |
| 80 mm | 47 / 15 % | 19 / 6 % |
| 120 mm | 28 / 6 % | 11 / 3 % |

(the most loaded leg standing still, `JointLoadTest.printsTheTripodTable`). Walking at 50 mm: up to ~55 %.

## Four legs (2026-10-22)
Checkbox **Four legs** under Servo model: the local Free gait raises the front legs and walks on the other four
(`docs/gait.md` Quadruped mode - every way at 40-100 mm); unticked it puts them down again. Controlling the robot, it is sent to it. **Dance** + the tempo slider
(60-160 bpm): on four legs the claws and the body move to the beat, the right stick tilts (stick mode TILT forced).

## Control port (2026-10-23, `sketch/SimControl`, `sim/tools/simctl.py`)
Drives the running app for automated tests, at the app level (no system input injection - an xdotool click once
nearly hit another window). Off unless started with `-Dsim.control=PORT`; HTTP on 127.0.0.1 only, `POST /cmd` with a
JSON command, a JSON reply. Clicks / keys go in as Processing mouse / key events at the element's place (the GUI and
the 3D view handle them like the user's), the on-screen joysticks are set every frame. Commands run on the draw
thread after the frame; multi-frame ones (a dropdown opens, then its option is clicked) reply when done; a failing
command answers `ok: false` and the drawing goes on.

```sh
cd sim
tools/simctl.py launch                       # mvn compile exec:java -Dsim.control=7777, waits for an answer
tools/simctl.py state                        # mode, gait, pose (+ drawnPose), free gait (posture, phases...), robot link
tools/simctl.py pause on; tools/simctl.py reset; tools/simctl.py step 150   # the Free gait: time stopped, from the start, exactly 150 ticks - the same sticks give the same frames
tools/simctl.py render /tmp/x.png 1600x1000    # the scene now, offscreen, no panels / text, the window's framing scaled to the height
tools/simctl.py render /tmp/x.png --schematic  # the robot as lines: legs in their colours (Config.colors: LF red, LM magenta, LB blue, RB cyan, RM green, RF yellow), the front triangle (also the Schematic checkbox)
tools/simctl.py legs                         # legs + body as JSON (GaitDump): commanded / servo model angles and feet, Free: planner phases / neutral points / swing targets, Robot: robotState, link lag
tools/simctl.py camera yaw=90 pitch=0 dist=450 # the view (deg; dist towards the robot, start 300): level, from above (pitch=89)...
tools/simctl.py ui [ID]                      # elements with an id: type, shown, value / options / text, bounds
tools/simctl.py select modeSelect MANUAL     # also: click ID, check ID on|off, slider ID V, input ID TEXT
tools/simctl.py sticks 0 60 0 0; tools/simctl.py frames 120; tools/simctl.py sticks off
tools/simctl.py keydown ctrl; tools/simctl.py mouse press 600 900; ...drag...; release; keyup ctrl
tools/simctl.py screenshot /path/x.png       # the simulator's own frame (no grim needed)
tools/simctl.py stop                         # SIGTERM to the process group launch started, waits for it
```
Log: `sim/target/simctl.log`. Notes: a slider lands on the pixel nearest the value (120 -> 119.5); the uiLib debug
overlay (element tree under the mouse) is off since 2026-10-23 - `gui.getDebugOverlay().setEnabled(true)` in `Hex`.
Ids are the `id` attributes in `gui.xml`. Used 2026-10-23 for the live checks of cleanup B6 / B8 (robot over serial).

## Robot CLI (2026-10-23, `pl.siarko.cli`, `sim/tools/robot.py`)
The robot from the command line, for the user and for Claude: one command, its answer, exit (0 done, 1 refused /
failed, 2 no connection). Through the simulator's own connection code (`ConnectionManager` + `Serial` /
`Websocket`, `RobotLink`), no window. The serial port by default (CP2102; the serial link's control priority - it
takes the robot from anyone); `--wifi` = the WebSocket / HTTP (192.168.4.1, or `--wifi IP`, `--wifi=HOST`; the
simulator's priority via `hello`). Options also after the command; `-h` after a file command = sizes in KB / MB. The
GUI simulator connected over serial holds the port. It does not ask for the telemetry. A command that took the
control token gives it up before exiting unless `--keep` (a serial client never disconnects - the phone would stay
locked out). `robot.py` compiles the simulator when a source changed and caches the classpath (`target/cli.*`).

```sh
cd sim
tools/robot.py state                 # robotState JSON (mode, posture, battery, controller, black box...)
tools/robot.py mode walk|manual|menu # menu = like holding PRESS on the board (setMode menu, firmware 2026-10-23)
tools/robot.py take | free           # the control token
tools/robot.py mark [TEXT]           # a black box mark
tools/robot.py reset                 # restart the board (only in the menu) - also closes the black box file
tools/robot.py watch [SECONDS]       # state changes + the robot's log
tools/robot.py send '{"type":"..."}' [SECONDS]   # raw, prints the answers
tools/robot.py --wifi mode walk      # over Wi-Fi: refused while the serial link holds the token
```
Library prints (the serial port found...) go to stderr, the answers to stdout. The black box records one file per
boot from the first walk / manual - `mode menu` does not close it, `reset` does.

**The SD card** - the same commands over both links (`cli/files`: `SerialFiles` = the serial link's file messages,
firmware `docs/firmware.md` "The SD card over serial"; `HttpFiles` = the HTTP file API, used with `--wifi` without a
WebSocket):
```sh
tools/robot.py ls [DIR] [-h]          # also: tree [DIR] [-h]
tools/robot.py get REMOTE [LOCAL]     # put LOCAL [REMOTE] (.part + rename), rm REMOTE, mkdir REMOTE
tools/robot.py push ../firmware/sdcard           # the web app onto the card (pull [REMOTE] [LOCAL_DIR] back)
tools/robot.py blackbox list [-h]     # the recordings; blackbox pull [DIR] (default firmware/blackbox)
```
`blackbox pull` keeps `tools/blackbox.py`'s rules (`cli/files/Recordings`): a recording is known by its header id, a
copy already there (also below, e.g. `card1/`) is skipped, a different recording with a taken name goes to
`00001-1.hbb`. Speeds (2026-10-23): serial ~14 KB/s up (each 512 B part acked, CRC per part, resent if damaged / lost),
~65 KB/s down; Wi-Fi ~180 KB/s. Checked live: put / get byte-identical both ways, push + pull of the web app,
`blackbox pull` over serial (skipping) and Wi-Fi (all 28, a name clash) identical to `tools/blackbox.py`'s copies;
the refusals ("not found", "being recorded", "directory not empty?") are the robot's texts, exit 1. Tests:
`SerialFilesTest` (a fake robot losing / damaging lines), `RecordingsTest`. `tools/sd.py` / `blackbox.py` still work
(summary / csv decoding is there).
Robustness (review 2026-10-23): FILE: control lines matched with their space (a base64 line can start with "END");
a failed or interrupted (Ctrl+C: a shutdown hook) transfer sends `fileCancel`; Wi-Fi with a 30 s read timeout per read
(HttpURLConnection - HttpClient's timeout does not cover the body); serial lines UTF-8 (Polish file names); progress
only on a terminal (`robot.py` passes `-Dhexapod.tty`), 10 updates / s. An upload the card failed to write ("write failed": a card busy
over 500 ms, mostly on fast Wi-Fi uploads - cleanup B16) is sent again, up to 3 times.

`robot.py ui` prints the OLED's screen as text (the `ui` message: title, rows, the selected one, the toast);
`press ... --ui` after the presses.

## Memory tests (2026-10-31, `pl.siarko.cli.memtest`, `robot.py memtest`)
The memory problems came back after every few features and were found only when something broke (2026-10-30: hotspot,
the phone refreshed the page -> a memory error, the Wi-Fi off). No emulator has the ESP32's Wi-Fi / Bluetooth (what
eats and fragments the heap), so the tests run on the real board: on USB (always), the servo battery unplugged (refused
otherwise - walk scenarios drive the servo outputs). **The critical path: one Wi-Fi client must always work.**
```sh
tools/robot.py memtest list                        # the scenarios
tools/robot.py memtest run all --keep-going        # ~30 min; run [NAME...] [--strict] [--repeat N]
```
- One serial session; each scenario: the robot set to its Wi-Fi mode (+ the screen saver off), restarted (`testReset`:
  a clean heap, "since boot" = since the scenario), the PC's Wi-Fi set up, the scenario run, every robotState sampled
  (`HeapMonitor`: heap8Kb, heapLargestKb, heapMinKb, heapFails, overruns, uptime, problems).
- Judged (`Limits`, `sim/memtest/limits.json` if present - per scenario or default `minFreeKb` / `minBlockKb` /
  `maxOverruns`; the defaults = the firmware's lowMemory 12 / 6 KB, 10 overruns): no restart, no failed allocation,
  never below the limits, no lowMemory / wifiStarved, every client operation succeeded. A margin scenario (harsher than
  a phone) fails the run only with `--strict`.
- Results: a table (the change against the newest earlier run in brackets) + `sim/memtest/results/<time>-<git>.json`
  (`+dirty` with uncommitted firmware), a failed scenario's serial log beside it.
- Put back at the end (also after an error / Ctrl+C): the robot's settings - backed up on its SD card first
  (`settings export memtest-backup`, imported back and removed at the end; a backup found at the start = an unfinished
  run's: imported first - 2026-10-31 a failed restore had left the robot on the test network), the PC's Wi-Fi connection.
- A scenario whose setup fails reports "setup: ..." with nothing measured; the stacks are judged too (`minStackB`,
  default 1024 B). `MEMTEST_DEBUG=1` prints the token requests' answers.
- **The PC's Wi-Fi** (`WifiHost`, nmcli): only the Wi-Fi device (every device command with its `ifname`), only the
  `hexapod-test` hotspot profile it makes or the connection the card had - checked before every call, never ethernet or
  bridges (user, 2026-10-31). hotspot mode: the PC joins the robot's AP; wifi mode: the PC's own 2.4 GHz hotspot,
  the robot set to join it (its IP from the settings' link).
- **The phone** (`PhoneClient`): the page like a browser (index.html, its assets in parallel on connections of their
  own, read by Content-Length - the robot's server doesn't always close after `Connection: close`), the WebSocket
  (java.net.http), controlUpdate every 50 ms like the app, a refresh = every socket reset + the WebSocket aborted.
- Scenarios: `idle-hotspot / bluetooth / disabled` (30 s in the menu), `oled` (every settings screen with the joystick
  and `ui`, the Wi-Fi scan), `bt-scan` (Pair new 4 x 20 s), and in both Wi-Fi modes `join` (associated, idle), `page`
  (60 s), `refresh` (30 x), `drive` (the phone takes control, walk mode, 2 min of sticks), `files` (a recording
  downloaded, 100 KB up + back + removed, ls, the recordings' list), `rejoin` (the PC's Wi-Fi off / on 8 x); margin:
  `margin-burst` (10 pages at once, 10 rounds), `margin-slow` (a file read at 2 KB/s while refreshing).
- After the memory work (2026-10-31, docs/firmware.md Memory): every critical scenario passes in both Wi-Fi modes, the
  least free 36 KB (files-hotspot), no failed allocation; the margin ones time out (one file sent at a time: 60
  requests queue longer than the client's 10 s) - not a requirement.
- First runs (2026-10-31, `86c52b8`): the serial-only ones pass (hotspot idle 15 KB free / 14 KB block, oled 12 / 12,
  bluetooth 27 / 26, disabled 89 / 51); every hotspot Wi-Fi scenario fails - **no file of the page is ever sent**: a
  file response waits for 20 KB free / an 8 KB block before opening the file (`SdCard::fileResponse` OPEN_MIN_FREE /
  OPEN_MIN_BLOCK), hotspot mode has 12-15 KB since NimBLE was linked (42 KB right after the AP is up; serving starts
  eat it); the waiting connections then starve the Wi-Fi (files-hotspot: 135 failed allocations of 1.5-5.9 KB,
  WIFI STUCK, the self-repair restarted the Wi-Fi). Sometimes after that the robot stopped answering the serial
  token request (once in a fresh run too): the harness restarts it once (testReset needs no token).

## Gait runs (2026-10-24, `pl.siarko.cli.GaitRun`, `sim/tools/gaitrun.py`)

The planner without a window, as fast as the CPU goes: a start (`--height`, `--resting`, `--quad`), the servo travel
(`--limits sim` or a file from `robot.py limits FILE` - the robot's calibration) and segments of commands
(`vx= vy= vz= yaw= roll= pitch= t=`, `stand=MM`, `lie`, `quad=on|off`). Per segment: distance, turn, seconds nearly
still, the lowest stability margin, the mean speed scale, the posture / height at the end; `--csv FILE` every tick.
`gaitrun.py --quad vy=110,yaw=0.4,t=20` shows B28 in a second. `simjava.py` runs both it and `robot.py`.

## Four legs harness (2026-10-24, `pl.siarko.cli.QuadSweep`, `sim/tools/quadsweep.py`)
The planner without a window on four legs, driven every way (`docs/quadruped-plan.md` step 2). Jam = motion commanded
and < 5 mm and < 2 deg in 2 s; unsettled = after the idle (6 s, `--idle`) a foot > 10 mm from its neutral point.
Parts: `--grid` (heights 40-100 x 40 / 80 / 160 mm/s x 16 directions x turn 0, +-0.15, +-0.3, +-0.6 rad/s + turning in
place, 10 s each: a table height x turn rate), `--random N` (60 s stick sequences like a person drives, seeds 1..N),
`--replay F.hbb` (a recording's four legs parts: its sticks through StickCommand). No part named: the grid, 20 random
sequences, the replays of `firmware/blackbox/00032.hbb` / `00038.hbb`. `--list`: every failing case. Parallel,
deterministic, ~2 s for everything.

## Tests
`mvn test` - 127 tests: kinematics, frames, geometry, DI, STL validation, gait scenarios and a randomized
driving test (10 x 60 s) asserting all gait invariants every tick and < 5 % blocked time.

## Dev tooling notes

- **Screenshot check of rendering changes**: `tools/simctl.py screenshot` (Control port above); or (Hyprland) run the app, find the window with
  `hyprctl clients -j`, capture with `grim -g "x,y wxh"`. For motion without a joystick, temporarily force
  `hexModel.setMoveDirection(...)` in `Hex.draw()` (never commit it). Rendering was verified pixel-identical
  after the mm refactor this way.
- **Gait diagnostics**: small throwaway Java mains against `target/classes` (scenario speed, random stress,
  explaining blocks - the `describeLegs()` / `describeBlock()` of then, deleted 2026-10-23) were the main tuning tool.
- Maven is not on PATH: `/usr/share/idea/plugins/maven-plugin/lib/maven3/bin/mvn`.

## Environment gotchas (history)
- Wayland (Hyprland, 2026-10-25): the P3D window is NEWT on XWayland. Processing makes it non-resizable unless asked -
  it announced min = max = 1200 x 800: it couldn't be resized and, once floating, Hyprland couldn't tile it again.
  `Hex.setup` calls `surface.setResizable(true)` (the hints are gone - `xprop WM_NORMAL_HINTS`) and sets the title
  "Hexapod simulator". NEWT sets no WM_CLASS and Processing names the window after it is mapped (`initialTitle` is
  empty): a Hyprland window rule can match only the `title:` (dynamic rules), not the class.
- Old run configs pointed `java.library.path` at `D:\...` - jinput natives are now extracted at runtime
  by `JInputNatives`.
- Microsoft OpenJDK 11 (`~/.jdks/ms-11...`) lacks the `SUNWprivate_1.1` symbol in `libjawt.so` that old
  JOGL needed; irrelevant since Processing 4 / JOGL 2.6, but use a regular OpenJDK.
- XStream bumped to 1.4.21 (security fixes).
- `DebugOverlay` OOM from the old TODO was already fixed by caching the buffer (measured: no growth over
  46k frames); remaining leak when disabled fixed.

## Legacy / leftovers
- `Element.clone()` always failed (not `Cloneable`), now throws explicitly; `@AutoCollectionPopulate` unimplemented.
