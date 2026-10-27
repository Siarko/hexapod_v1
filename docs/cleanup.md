# Code cleanup (started 2026-10-22)

User, 2026-10-22: "GaitPlanner has >3000 lines, not good code - split it into readable, logically sensible pieces";
"not only GaitPlanner - analyse the whole code for architecture: big classes, cognitively complex constructs,
tech debt. The simulator first, then the firmware - plan for parity with the robot's firmware". This file is the
working list across sessions: every finding has an id, a status and the files it concerns. Update it with every
cleanup commit (status + commit id); add findings found on the way.

Source: three read-only reviews (2026-10-22) - portable core + parity, simulator app, firmware outside the planner.
Line numbers are from that day (`HEAD` 96146db) - they drift; search for the names.

Status: `[ ]` open, `[~]` in progress, `[x]` done (commit), `[-]` dropped (why).

## Rules for every cleanup step

- **Behaviour stays identical** unless the item says otherwise (bugs). Six legs traces bit-identical.
- **Java first, then C++** for anything in the portable core / planner; one logical step per commit; after each step
  regenerate `firmware/test/test_gait/trace.csv` from the refactored Java and check it is unchanged
  (`git diff --exit-code firmware/test/test_gait/trace.csv`), then port and run `pio test -e native`.
- Core rules stay: no allocations in `tick()`, plain float math, deterministic, fixed arrays (`MAX_LEGS`), no
  lambdas / interfaces in hot paths (a capturing lambda allocates in Java).
- Keep the order of float operations and of side effects on scratch buffers when moving code (see P-HIDDEN).
- `sketch/uiLib` is the user's work in progress: targeted fixes only.
- Tests: `cd sim && mvn test` (162), `cd firmware && pio test -e native` (138), `node firmware/tools/webapp_test.js` after every step; screenshots for
  rendering changes (`docs/simulator.md`).

## Plan (agreed order)

1. Bugs (B-*) - small separate commits.
2. Dead code (D-*).
3. Harden the Java / C++ parity harness (T-PARITY) - before any planner split.
4. Planner split (P-*), step by step in the order of P-SPLIT.
5. Simulator app structure (S-*).
6. Firmware outside the planner (F-*).
7. Shared constants / formats across firmware, simulator, tools, web app (X-*).

## Progress log

**User's decisions 2026-10-24 (late):** finish the cleanup first (readable architecture, ready for further work),
then the four legs plan (`quadruped-plan.md`). X-BLACKBOX: the v4 format is accepted ("we need the data") - plus
system data (CPU, memory...) in the black box. X-CONST: send the limits to the remotes (wanted). P-FLAGS: one model
of the six / four legs modes accepted if it improves things. Remaining order: P-HIDDEN, P-STRUCTDIFF, P-FLAGS,
P-OTHER, X-BLACKBOX v4 + system data, X-CONST limits, F-WEBAPP, S-BIG, T-APP, T-FW.

Status 2026-10-24 night: **the cleanup list is done** - every item closed except B28 (four legs walking + turning
jams), which moves to the four legs plan (`quadruped-plan.md`). The firmware on the robot: the black box format 4 +
system record, the limits message, BlockPacker (f22e062); the web app on the card (0a9816b). Checked on the board with
the servos unpowered; the user's tests on the powered robot done 2026-10-24: "everything looks right".

Newest first.

**Live checks**: done 2026-10-23 through the simulator's control port (`sim/tools/simctl.py`), the robot over serial
(walk mode, lying): B6 - 20 s in Blackbox, back to Walk: 4-9 samples queued (the normal buffer, no backlog), Manual
starts from the robot's lying pose; B8 - Manual, Ctrl / Alt + drag moves leg 1's foot, Ctrl + click on a panel does not.

| Date | Item | Commit | Note |
|---|---|---|---|
| 2026-10-25 | B29 Firmware: tick overruns | 0011473 (IK cache), a1fda8c | closed: IK cache (260 -> 0), then the IMU read on core 0 + the OLED only with time left (00065: 327 -> 5 in 195 s on the board, LEVEL + tilt, 158 mm/s); the powered walk not needed - the black box of normal use shows a regression |
| 2026-10-24 | T-APP, T-FW | f22e062, this commit | RobotGait / ReplayGait / ManualControlGait / formats 1-3 tests, BlockPacker; Java 162, native 138 |
| 2026-10-24 | S-BIG (rest) | this commit | SimControl.start, drawTargetVector; renders identical; gamepad left (no device) |
| 2026-10-24 | F-WEBAPP | this commit | main.js regrouped, text-only status, webapp_test.js (old vs new: only the TILT note) |
| 2026-10-24 | X-CONST limits | this commit | limits message on connect / hello; web app sliders, simulator check; live serial + Wi-Fi |
| 2026-10-24 | X-BLACKBOX v4 + system record | this commit | 96 B records, SYSTEM 1 Hz; decoders 1-4; board recording decoded |
| 2026-10-24 | P-OTHER | this commit | JointLoad out of the core, ServoModel latency checked, LegClearance lengths; traces identical, live render |
| 2026-10-24 | P-FLAGS | this commit | closed: three layers on purpose (doc); startLyingDown; traces identical |
| 2026-10-24 | B30 | this commit | download brake 16 -> 28 KB: heap minimum 6 -> 19 KB |
| 2026-10-24 | P-STRUCTDIFF | this commit | minf / maxf = Math.min / max; deliberate differences in gait.md |
| 2026-10-24 | P-HIDDEN | this commit | infeasible leg / height cut short as return values; traces identical |
| 2026-10-24 | S-BIG (part): STL tables, ConnectionControls, FreeGait.renderWorld | beb488f, 2d71b8b, 7955941 | renders byte-identical before / after (3 views) |
| 2026-10-24 | X-ENUMS, X-BLACKBOX / X-CONST (parts) | e0d071a, 086fb69, 8bf12e2 | EnumParityTest (C++ / Java / Python); the stale sample found and refreshed |
| 2026-10-24 | F-PACKETS, F-DRIVERS, F-MAGIC, F-BOARD | dff9fb8, 81e6440, b271545, c64d4b1, 7eb7b22 | host tests; F-BOARD: every value dumped before / after identical; board checks |
| 2026-10-24 | Test tools (simulator) | edcd6a2, 7386316, 07cb781, cd2291b, b7c8eae, 3c2ad16 | camera, legs dump, pause / step / reset, gaitrun, render, schematic |
| 2026-10-24 | B27, lost controller's token | 1e282b7, ee883ad | user decided B27; token found on the board |
| 2026-10-24 | F-INO + review fixes | 068d066, d4719b4, 64ff67a, e0a1f1d, bcce0ee, this commit | RobotController, buildTick, stateSnapshot, walkScreens, network.cpp + Channels; review: stale comments / docs, `isPicked`, `manualPose.h`, Channels begun by Network::start; tests 126; to flash and test |
| 2026-10-24 | B23-B26 (user's issues) + serial damaged lines | aa8ae64, 8e73d2b, 402f030, 3692676, 902c968, 9b4a0c3 | body height, stutter, telemetry lag, lost controller; B25 / B26 tested by the user ("everything works") |
| 2026-10-24 | S-BIG (part) | 865fc3f | Hex.draw, GaitControls.configure split; live check |
| 2026-10-24 | S-DI | 61d49b7 | DI by type, create() unregistered, service locators out; tests + live check |
| 2026-10-24 | S-IK | 5941d9d | the IK / FK wrappers gone, HexLeg on LegKinematics, tests moved; live check |
| 2026-10-24 | S-LAYERS | 20082cc | IGait.getServos, ServoMonitor.Stats, the show-all-limits flag out of GaitControls; live check |
| 2026-10-24 | S-CONST | ce10410 | GaitPlanner.TICK, LEG_COUNT, GOVERNOR_SHOWN_BELOW, StickCommand.DEADZONE in Manual, Environment / MODEL_DEBUG final |
| 2026-10-24 | S-PROTOCOL + S-ROBOTLINK | 34abfef | RobotProtocol (JSON messages, parsers, layout constants, postures), ControlSender (lazy thread); live take / free |
| 2026-10-24 | S-VIEWSTATE | 6e41268 | ViewState: selected / shown gait, replay, manual, follow mode, posture button - one place; live check |
| 2026-10-24 | S-STICKS + B10 | 42f6657, 7eef5aa | portable StickCommand (Java + C++), FreeGait / GaitDriver use it; live: forward + raise 70 mm/s (was <= 57) |
| 2026-10-24 | P-LIMITS | 981079c, 2bbdf53, 2fb8498 | Java JointLimits like C++, trace L rows (calibrated limits under the parity check), firmware servoLimits, simulator ServoTravel (Free planner, Manual clamp, sliders); tested live over serial |
| 2026-10-24 | B18-B22 (review findings) | 963d2d8, 7b0e115, 33b38e8, 855b060, 6305d51, 72ef9a2, 5f6fdb5, d9d99da | user decisions; new tests (Java 117, C++ 110) + 2 trace scenarios (B19, B21) |
| 2026-10-24 | P-DUP | ca2ff27, 42a652f | advanceStages, behindNeutral, startHere, staysDown; the rest kept on purpose (different rounding - see the item); trace unchanged |
| 2026-10-24 | Robot test of the split planner | - | firmware at 684a65d flashed (robot in the menu, battery off); user drove it from the simulator: works |
| 2026-10-24 | P-SPECIALS + P-STEPS numbers | d2f2f5b, 4ff9c6a | urgency(i) helper, named constants; C++ INFINITY -> FLT_MAX parity; trace unchanged |
| 2026-10-24 | P-STEPS enum + review fixes; B18-B22 recorded | f804aed, abe54e6 | Step enum (Java) / enum class (C++); quad doc, one clamp, stage defaults, dead constants, docs (gait.md settleTolerance, layout); review findings with motion changes -> B18-B22 for the user; trace unchanged |
| 2026-10-24 | P-SPLIT step 12: PostureMachine (+ P-STEPS names, P-FLAGS in one place) | 88432c0, 09ad106 | PostureMachine (Java + C++ gait/postureMachine.{h,cpp}), named steps, gaitTypes.h; trace unchanged, 115 / 108 tests |
| 2026-10-24 | P-SPLIT step 11: Settler | 7cffb5d, 5ba9252 | Settler (Java + C++ gait/settler.{h,cpp}); copy3 shared in gaitMath.h; trace unchanged, 115 / 108 tests |
| 2026-10-24 | P-SPLIT step 10: LiftScheduler + Crawl | 20b12d0, 8906489 | LiftScheduler (six legs) and Crawl (four legs), Java + C++ gait/liftScheduler, gait/crawl; trace unchanged, 115 / 108 tests |
| 2026-10-24 | P-SPLIT step 9: SwingLegs | ed40cbf, f0415ce | SwingLegs (Java + C++ gait/swingLegs.{h,cpp}): swing state, advance / replan / putDown, path, timing, footholds; trace unchanged, 115 / 108 tests |
| 2026-10-24 | P-SPLIT step 8: Stability + P-HIDDEN polygon | a6168ea, 6e70944 | Stability (Java + C++ gait/stability.{h,cpp}); isFeasible takes the support polygon, checks without a leg use their own; trace unchanged, 115 / 108 tests |
| 2026-10-24 | P-SPLIT step 7: RaisedLegs | d16c76b, 1268e2d | RaisedLegs (Java + C++ gait/raisedLegs.{h,cpp}): Raise state, raise / lower, raised pose, dance offsets, foot(); trace unchanged, 115 / 108 tests |
| 2026-10-24 | P-SPLIT step 6: Reach + P-HIDDEN reachTilt | 481cc87, 8f9d1c8 | Reach (Java + C++ gait/reach.{h,cpp}), Tilt own file; reachTilt + swaps gone, tilt passed explicitly; trace unchanged, 115 / 108 tests |
| 2026-10-23 | P-SPLIT step 5: NeutralPoints + P-NEUTRALCACHE | 5fa3e34, fc9e0da | NeutralPoints class (Java + C++ gait/neutralPoints.{h,cpp}); one Spec key incl. standUpTo; trace changed in 3 rows (neutral columns only, stale cache fixed), C++ matches; 115 / 108 tests |
| 2026-10-23 | P-SPLIT step 4: Governor | 3bf07be, 42deacb | Governor class (Java package-private, C++ gait/governor.{h,cpp}, friend); planner keeps governorScale; trace unchanged, 115 / 108 tests |
| 2026-10-23 | P-LEGSTRUCTS Swing / Raise structs | 098708a, 502596d | 17 per-leg arrays -> swings[] / raises[] (Java + C++); trace unchanged, 115 / 108 tests |
| 2026-10-23 | P-CONFIG tuning in GaitConfig | 5a236db, 8bdc4cf | 43 fields -> GaitConfig (Java + C++), getConfig(); setters / getters gone except setGovernorK; constants in one place; trace unchanged, 115 / 108 tests |
| 2026-10-23 | F-SDSPI steps 2-4, B16, B17 | 40e358b | ESP-IDF SDSPI driver at 20 MHz instead of the Arduino SD library (`SdCard::begin` / `fs()`); downloads hold back below 16 KB free heap; A/B measured on the robot (docs/firmware.md "The driver") |
| 2026-10-23 | F-SDSPI step 1, B17 found | e546873 | `cpu-profile` env (PROFILE line: idle loops, heap, AsyncTCP queue, SD reads); baseline of the Arduino driver; the Wi-Fi wedge = heap drained by AsyncTCP's queue |
| 2026-10-23 | B15 follow-up + B16 | 48e3c54 | 2 ms pauses (downloads + uploads; bisected a Wi-Fi wedge); CLI retries uploads the card failed to write; gait-bench run on the robot: 12790 ticks, mean 1.7 ms, worst 7.3 ms |
| 2026-10-23 | P-COMMENTS planner comments | 758b863 | 5 stale comments fixed; history (dates, user quotes, "was X") moved to gait.md; trace unchanged |
| 2026-10-23 | P-NAMES Java / C++ names | fc6c853 | Java renamed to the C++ names (+ postureSpeed); C++ setBodyTilt returns *this; point-function params documented; trace unchanged |
| 2026-10-23 | T-PARITY exact parity harness | 495e979 | bit-for-bit compare, +roll/pitch/governor/margin/neutral points, tuning + reused-planner scenarios; 12790 ticks identical; gait-bench parser updated (was broken since the Q / raised-mask format) |
| 2026-10-23 | D-PLANNER Planner debug strings | f186441 | describeLegs / describeBlock deleted (no callers); gait.md Debugging updated; trace.csv regenerated - unchanged |
| 2026-10-23 | B4 live check | - | walk mode (setMode over serial), recording 00029: DELETE, DELETE in upper case, PUT of it -> 409 "being recorded"; the recording went on (errors 0) |
| 2026-10-23 | B15 Firmware: Wi-Fi downloads reset the board | 9db9b87 | found live; old firmware 6291345 the same (A/B); read timing measured (no stalls, core 0 full); SdCard::fileResponse sleeps 1 ms per read; full pull 37 MB + 900 web app requests, 0 resets; F-SDSPI added for later |
| 2026-10-23 | D4 Firmware: dead code | ff3792d | split(), SCREEN_*, Maestro defines, AbstractDataPacket valid, duplicate Wire.h, typos, test/README; IMU fields marked kept; client Wi-Fi path kept (user) |
| 2026-10-23 | B14 Firmware: servo ids | 368c6c4 | std::map -> int8_t ledcChannel[32]; ids < 0, >= 32 or > 15 without LEDC are skipped (setPWM(-1) before); unused setAngle deleted (D4) |
| 2026-10-23 | B13 Firmware: drops while FAILED | 117b183 | log() counts the records lost while the card fails in dropped |
| 2026-10-23 | B4 Firmware: SD shared by the tasks | d9c5271 | hardware/sdCard (Guard for short ops, streams counted - HTTP via request->onDisconnect, serial fileGet); remount refused while a stream is open; DELETE / PUT of the recording -> 409. Remount not testable live on the good card |
| 2026-10-23 | Control priorities (user decision, with B2) | fe505cb | serial 3 > simulator over Wi-Fi 2 (hello) > other remotes 1; takeControl only from the same or a lower level; robotState controller; web app locks with the reason; simulator says who controls |
| 2026-10-23 | B3 Firmware: serial whole lines | 606a672 | JSON: / FILE: frames built in one buffer, one write; every log line one printf / print ending in \\n (~50 println sites); rule in serialLink.h; driver log_e not covered |
| 2026-10-23 | B5 Firmware: serial-only boot | 8332b61 | packets + Websocket::init() always (no network needed), only the HTTP server under Wi-Fi success; webLoop never skips |
| 2026-10-23 | B2 Firmware: ControlToken | 25daeae | web/controlToken.h (atomic owner, host test); no token on connect (it stole the serial client's / a watching simulator kept the phone out); only commands take a free token; no clientId+1 hack. Residual: sendTokenInfoToAll from the serial path walks the library's client list without its lock (as before; rare) |
| 2026-10-23 | B1 Firmware: admin path | 8229d49 | setSelfAdmin / adminRetransmission / adminClientIds deleted (nothing used them; every disconnected client became an admin); the admin part of D4 |
| 2026-10-23 | B6, B8 live checks | - | passed, driven through the control port (see above) |
| 2026-10-22 | (review) | - | this list |
| 2026-10-22 | D3 Simulator unused members | 20d876f | all listed members + ILegMovedEvent + unused imports (onJsonMessage / WS null checks already in B11); startup checked |
| 2026-10-22 | D2 Simulator unreferenced | 79bbf56 | Oscilator, Cone2D, ITargetUpdated removed; IK / FK part moved to S-IK |
| 2026-10-22 | D1 Simulator old gaits | 9e064a5 | Tripod / Quad / MovementService / exceptions / usesParableWalk / parable input / gait row removed; Geometry (only parabola + line helpers left, used only by its test) and getBorderByVector removed with their tests |
| 2026-10-22 | B11 Simulator: connection event wiring | 2c50095 | events of non-active connections ignored, switching closes the old one + reports the disconnect, WS stale client check + swap before close, serial one port, RobotLink.onDisconnected, onJsonMessage removed; ConnectionManagerTest; serial connect checked live |
| 2026-10-22 | B7 Simulator: network threads | c8d92a7 | polled, not queued: GUI follows isConnected() in update(); freshState(); Serial AtomicReference + synchronized sendText; WS volatile + safe send; errors shown (no-port error checked live) |
| 2026-10-22 | B6 Simulator: telemetry backlog | 09c0280 | queue capped (500, newest kept), discarded while the robot is not shown, RobotGait.resync when shown again (no stale Manual start); live check by the user |
| 2026-10-22 | B12 Simulator: small ones | e5246fc | initialized set; System.exit -> IllegalStateException; parableSize goes with D1 |
| 2026-10-22 | B8 Simulator: PlaneSelectionManager | 0dd0cec | direct Processing registration removed (the MouseEventManager chain stays); live Ctrl-drag check still to do by the user |
| 2026-10-22 | B9 Simulator: floor grid | b2a627a | one loop: 100 lines instead of 2550; screenshot visually identical |

---

## B - bugs found by the review (fix first)

- [x] **B1 Firmware: `adminClientIds` grows on every WebSocket disconnect.** `web/websocket.cpp` `setClientType(id,
  false)` falls into the `else` branch and `push_back`s the id when it is not in the list; `freeClient()` runs on every
  disconnect -> every disconnected client becomes an "admin"; the vector grows without limit and
  `passPacketToAdmin` walks it on every controlUpdate (20 Hz). `setSelfAdmin` lets anyone become admin. Nothing
  (web app, simulator, tools) sends `setSelfAdmin` or reads `adminRetransmission` -> delete the whole admin /
  retransmission path (~60 lines + `AdminRetransmissionPacket.h`); fixes the bug too.
- [x] **B2 Firmware: control token state touched from two tasks without the mutex.** `handleMessage` takes a mutex
  (WebSocket on the AsyncTCP task, serial on the web task), but `onConnect` / `onDisconnect` change the
  `TokenInfoPacket` (its `requestingUser` / token) and `adminClientIds` without it. The token lives inside a packet
  object that is also the serialisation buffer. Direction: a `ControlToken` class (owner id, take / free / isOwner, one
  lock), token info serialised from it; every entry point through the lock. Also the grant hack in
  `handleMessageLocked` (token set to `clientId+1` so the broadcast reads "someone else", then back) and "any message,
  even junk, takes a free token" (F-TOKEN).
- [x] **B3 Firmware: serial output from several tasks interleaves.** `SerialLink::sendJson` writes `"JSON:"`, the
  payload and `'\n'` as three writes (`serialLink.cpp`); `sendFile` the same per `FILE:` line; the control loop
  (battery log every 5 s, mode changes), the black box task and AsyncTCP `Serial.printf` meanwhile -> a log line can
  land inside a message (broken JSON, broken `FILE:` CRC). `blackboxList` may block. Direction: format each frame
  into one buffer and write it once / one logger aware of the link.
- [x] **B4 Firmware: SD card shared by four tasks; `SD.end()` during remount.** Black box writer, AsyncTCP (file
  API, static files, `/api/blackbox` listing), web task (serial `fileGet`, `blackboxList`). `Blackbox::remount()`
  calls `SD.end()` / `SD.begin()` while a transfer may hold an open `File`; the file API can delete / overwrite the
  file being recorded. Direction: an "SD owner" lock remount waits on; refuse writes / deletes of the current
  recording.
- [x] **B5 Firmware: serial-only boot.** If Wi-Fi fails, `Websocket::init()` never runs: a serial message
  dereferences a null `TokenInfoPacket` (`getPacketById` returns nullptr) and robotState is never sent over serial
  (`webLoop` returns early when `ws == nullptr`).
- [x] **B6 Simulator: telemetry backlog.** `RobotLink.samples` is an unbounded `ConcurrentLinkedQueue`, drained only by
  `RobotGait.advance`, which `Hex.draw` skips while connected in Blackbox mode -> samples pile up (50/s); back in
  Robot view `RobotGait` resyncs on the oldest sample and the drawn robot lags reality by the whole time spent in
  Blackbox mode; memory grows. Fix: drain when RobotGait is not active / cap / resync to the newest.
- [x] **B7 Simulator: network threads touch GUI and state.** Connect / disconnect handlers
  (`ConnectionControls.configure`) change uiLib elements on the WebSocket / jSerialComm thread; `RobotLink.describe()`
  / `accepts()` copy `state` then call `isStateFresh()` which reads `state` again (NPE window);
  `Serial.sendText` called from the control timer, the UI and the IO thread without synchronisation (lines can
  interleave); `ConnectionManager.activeConnection` not volatile. Direction: IO events queued and handled in
  `draw()`; `isStateFresh` on the copy; `sendText` synchronized.
- [x] **B8 Simulator: PlaneSelectionManager gets every mouse event twice** - `registerMethod("mouseEvent", this)` and
  `MouseEventManager` (`Hex.java`); the direct one bypasses the GUI's event consumption: Ctrl / Alt + click on a panel in
  Manual mode also moves the foot. Fix: remove the direct registration.
- [x] **B9 Simulator: floor grid draws 2500 lines instead of 50** (`models/Environment.java`: vertical lines inside the
  inner loop). Same picture.
- [x] **B10 Simulator: sticks mapped differently from the robot.** `HexModel.setMoveDirection` -> `scaleVector` scales
  the 3D vector incl. height to length 1; the firmware (`gaitDriver.h` `fromCommand`) caps only the horizontal speed
  (height independent), dead zone 5, speed limit 20..160. Walking while raising the body is slower in the simulator;
  no dead zone. Fixed properly by S-STICKS.
  Done 2026-10-24 with S-STICKS (42f6657, 7eef5aa).
- [x] **B11 Simulator: connection event wiring.** `ConnectionManager.onEvent` doesn't check the event's source;
  `Websocket.connect` closes the old client asynchronously (an old `onClose` after a new `onOpen` -> button shows
  Connect while connected); disconnect doesn't reset RobotLink (old token / state); error / general handlers never set
  (open errors only on stderr); `Serial.findAndConnect` may open several CP2102 ports and leak them; `Serial.close`
  emits DISCONNECT but keeps `activePort` and its listener. (Same class as the fixed 96146db.)
- [x] **B12 Simulator: small ones.** `MovementController.initialize` never sets `initialized = true`;
  `MovementControls.initializeGamepad` calls `System.exit(1)`; `parableSize` input `Integer.parseInt` unguarded
  (goes with D1).
- [x] **B13 Firmware: black box `log()` drops records silently while FAILED** (not counted in `dropped`).
- [x] **B14 Firmware: `Servo::setAngles`** looks up a `std::map` per servo per tick; an id < 0 reaches
  `PCAPwm->setPWM(-1, ...)`. Fixed array, reject bad ids.
- [x] **B15 Firmware: downloads over Wi-Fi reset the board** (found live 2026-10-23, not by the review; the old
  firmware too). The task watchdog: IDLE0 starved on core 0 (async_tcp / tiT / wifi running) after 23-80 s of
  downloading. Measured: no read stalls (max 22 ms), but the SD driver's busy-wait reads took half of core 0, Wi-Fi /
  TCP the rest. Fix: `SdCard::fileResponse` sleeps 1 ms after every read (downloads + the web app's files). Follow-up
  the same day: 2 ms (with 1 ms the Wi-Fi stack wedged under 5 MB downloads in some builds - bisected, layout
  dependent); uploads paused the same way (a 5 MB upload reset the board).
- [x] **B16 Firmware: fast uploads over Wi-Fi fail now and then with "write failed"** (found 2026-10-23): the SD write
  returns 0 at a random offset (1-3 MB into a 5 MB upload, ~1 in 2 uploads); the Arduino driver gives up on a card
  busy over 500 ms; over serial (slower) not seen. Mitigated: the CLI retries the upload (safe - `.part` + rename).
  Proper fix with F-SDSPI (the IDF driver's timeouts) or a slower write rate. Fixed by F-SDSPI: the busy timeout is
  5 s; 5 of 5 uploads of 5 MB without an error (the CLI retry stays).
- [x] **B17 Firmware: big Wi-Fi downloads wedge the Wi-Fi - the heap runs out** (measured 2026-10-23, `cpu-profile`
  env): AsyncTCP's event queue has no limit (only poll events are dropped). Each ACK event runs the response filler
  in async_tcp: an SD read (~1.9 KB, 2.5 ms of busy-wait at 4 MHz) + the B15 2 ms sleep -> ~92 reads/s = 450 ms
  reading + 180 ms sleeping per second; the task falls behind, the queue grows to 100-450 events, the free heap
  drops with it (57 KB -> 14 KB, minimum 1.8 KB) and the Wi-Fi stack stops (no ARP, the station still associated;
  the board itself fine). The same firmware: 2 wedges in 6 downloads of 5 MB. So the B15 "2 ms: none" was luck -
  the sleep makes the queue longer. Uploads: the queue stays small (the TCP window limits the sender). Fix: reads
  that cost less in async_tcp - faster SPI clock and DMA (F-SDSPI), then no sleep; maybe also reading ahead in
  another task.
  Fixed (with F-SDSPI): `fileResponse` sends nothing below 16 KB free heap (`RESPONSE_TRY_AGAIN` - the queue drains)
  + SDSPI at 20 MHz (reads 3x faster). 26 single 5 MB downloads fine (queue <= 62-115, heap >= 12 KB); three at
  once: without the brake the Wi-Fi died in 4 s, with it the Wi-Fi stayed up (2 of 6 timed out - one big download at
  a time is the supported case).
- [x] **B18 Planner: `standUp(h)` caps h only from above** (code review 2026-10-24, older than the split): `standUp(0)`
  stays in STANDING_UP for good (body at MIN_BODY_HEIGHT), `standUp(5)` stands 13 mm below the belly's rest height (the
  legs would push the body into the floor); NaN: Java hangs, C++ (`minf`) stands up to 120. The apps never send such
  values, gait-bench reads them from a file. Fix: clamp to [restHeight, maxBodyHeight], NaN -> ignore. **Changes motion
  - user's decision.**
  User 2026-10-24: only the 0 / NaN softlock matters (on the robot a too low target just leaves the feet short of the
  floor) - fix that.
  Done 2026-10-24 (33b38e8, 855b060: clamped to restHeight..maxBodyHeight, NaN ignored; tests in both languages).
- [x] **B19 Planner: STANDING_UP PLAN does not wait for the body to stop** (review 2026-10-24): LYING_DOWN's PLAN checks
  `!isMovingCommanded()`, STANDING_UP's not - walking fast, lieDown then standUp at once plans the stages while the
  body still coasts (walking steps during the transition). **Motion - user's decision.**
  User 2026-10-24: optional - do it if lying down / standing up stay as they are.
  Done 2026-10-24 (5f6fdb5, d9d99da: PLAN waits like lying down; trace scenario (17 ticks differ from before: which pair steps first, <= 3 mm)).
- [x] **B20 Planner (C++): `reset()` changes state before it can fail** (review 2026-10-24): the doc says "state
  unchanged" on false, but posture / quad flags / raised legs are reset before `neutral.prepare` - a failed reset leaves
  RAISED phases with the flags cleared. Fix: prepare first (or document); no trace change expected.
  User 2026-10-24: do it (matters when the firmware moves to another robot).
  Done 2026-10-24 (963d2d8: NeutralPoints::prepareWalking first, restores its spec on failure; test_failed_reset_changes_nothing).
- [x] **B21 Planner: RAISING_LEGS TO_QUAD_HEIGHT can hang** (review 2026-10-24): no fallback when a leg's reach stops
  the height change (STAGE_MOVE has `heightLimited` -> restart, stepping steps have STEP_TIMEOUT); the target is the
  clamped current height, so the approach overshoots the range by ~0.4 mm. **Motion - user's decision.**
  User 2026-10-24: do it.
  Done 2026-10-24 (6305d51, 72ef9a2: quadEntry fixed at the start, from the current height if a leg's reach stops the body; test + trace scenario from 30 mm).
- [x] **B22 Firmware: `GaitDriver` dances while the legs go down** (review 2026-10-24): `dance = command.dance &&
  isQuadruped()` - `quad` stays true through LOWERING_LEGS; harmless today (the planner acts on the dance only while
  STANDING). Fix with B21 / P-FLAGS (`isQuadruped() && posture == STANDING` or a "dancing allowed" query).
  User 2026-10-24: do it.
  Done 2026-10-24 (7b0e115: GaitPlanner.canDance() (Java + C++), used by GaitDriver, FreeGait, RaisedLegs).
- [x] **B23 Simulator: the body model is drawn too high** (user 2026-10-24; horizontally right). Not a lost offset:
  the baseline (6895937) had it too - leg mounts at z = 0 (the coxa plane, `RobotGeometry.LEGS`, before that
  `Config.legDrawingTranslations`), the body STL parts placed from z = 0 up (`HexBody.loadModels`, each part centred
  on its translate point: body_bottom -4.5..4.5, thigh_bottom -1..15, thigh_top 25..30, body_top 27.5..31.5), while
  the leg's coxa bracket is centred on z = 0 (joint_top / joint_bottom at +-17). So the coxa servo plates sit ~15 mm
  above the bracket that wraps their servo. Fix: one body z offset in `HexBody` (about -14.5 mm = the thigh plates
  centred on the coxa plane; the exact value from a measurement / photo of the robot), checked on a screenshot.
  Drawing only - no planner / firmware change.
  User 2026-10-24: -14.5 (only looks; they adjust it by eye if needed). Done 2026-10-24 (`HexBody.BODY_Z`).
- [x] **B24 Simulator: the robot micro-stutters while walking** (user 2026-10-24; the grid moves smoothly). Cause: the
  planner ticks at a fixed 50 Hz (`FreeGait.advance`, like the robot), the frames come at ~60 fps, so every 6th
  frame gets no tick - the drawn body pose (`getBodyPose()` = the last tick's) stands still for a frame, then jumps
  (a 10 Hz beat), while the legs (the servo model) move every frame. `RobotGait` the same: the pose of the last
  played sample. Fix: draw the body pose interpolated between the last two ticks (`sinceTick / TICK`; 20 ms later
  than the plan, the servo model is late anyway), in both gaits; the planner untouched.
  Done 2026-10-24 (`IGait.getDrawnPose`, `BodyPose.interpolate`; Free, Robot and Replay; live: the plan moved
  0 / 1.6 mm per frame (every 6th frame 0), the drawn body 1.31-1.37 mm every frame).
- [x] **B25 Robot -> simulator lag grows to seconds** (user 2026-10-24: in Control robot a fraction of a second, after
  ~40 s several seconds). Cause (very likely, to confirm with a measurement): the firmware sends the telemetry every
  100 ms (5 samples) and robotState every 200 ms = ~15 WebSocket messages/s; `AsyncWebSocket` queues up to 32
  messages per client and `client->canSend()` (`Websocket::sendTelemetry`) only refuses when that queue is full. A
  short Wi-Fi slowdown fills the queue and it never drains (the link carries just what is produced) - ~2-3 s behind
  for good. The simulator plays what it gets (`RobotGait` resyncs only to the arrival time), so its lag = the queue's.
  Fix: live data only into a near-empty queue (`client->queueLen() <= 1`, else dropped and counted in `dropped` -
  the simulator already bridges missing samples), the same for robotState; the simulator shows the link lag
  (arrival - robot ms, relative to the minimum seen) so it can be checked. The commands (simulator -> robot) were
  fine (the robot reacted at once); the 1-slot queue + 500 ms timeout keep them fresh.
  Done 2026-10-24 (`Websocket::keepsUp` / `sendLive`: nothing in the library queue, <= 2 KB unacknowledged in the TCP
  buffer, else skipped (gaps in `ms`, not counted); simulator `LinkLag`, status `late Nms`) - to check on the robot.
- [x] **B26 Robot: a lost controller -> menu** (user 2026-10-24: the simulator closed, the Wi-Fi client gone,
  anything). Today: a command older than 500 ms = the sticks centred, the posture and walk mode stay, servos hold;
  a WebSocket disconnect frees the token but the robot stays in walk (no ping - a client that just vanished from
  Wi-Fi is noticed only by the TCP timeout); the serial client never disconnects. Proposal: in walk / manual with a
  controller, no command for N s (e.g. 2 s; also the token freed / the controller disconnected) -> menu, like
  holding PRESS (servo commands stop, the servos keep their position, the black box closes with an event).
  **Motion - user's decision**: the timeout, lie down first or not (menu holds the pose; lying down needs commands),
  phone screen lock = lost too (the web app stops sending), what happens with no controller ever taken.
  User 2026-10-24: 10 s (time to reconnect, no pointless recording); lie down first (standing, the servos keep
  working); the phone's screen off = lost. Done 2026-10-24 (`Control::ControllerWatchdog`, armed by the first command
  of the session, latched; from manual the legs step back first; lying down > 20 s -> the menu anyway; black box
  event 10 in both decoders; host tests) - to check on the robot.
  Checked 2026-10-24 on the board (servos unpowered, the simulator in Control robot over serial): closed the simulator
  standing -> lost after 10 s, lying down 6.4 s, the menu (black box 00033). Found: the token stayed with the serial
  client (it never disconnects) -> now freed when the controller is lost (`Websocket::freeTokenOfLostController`).
- [x] **B27 Firmware: the staggered start drives all six legs on its first tick** (found 2026-10-24 by F-INO):
  `startGait` calls `gaitDriver.begin(millis())` after the black box file is created, a few ms after the tick's `now`;
  `posedLegs = (now - startMs) / START_STAGGER_MS + 1` underflows (unsigned) -> all 6 legs commanded to the rest pose
  at once on that tick, then one leg at a time as designed. The black box shows it: `driven` = 63 on the first walk
  tick in 8 of 12 recordings. Fix: `begin(now)` (`RobotController::Input::startMs` = `nowMs`), or a signed age in the
  driver. **Motion - user's decision** (the legs would really move one by one, as the stagger was meant to).
  User 2026-10-24: the battery is no reason (all servos work while walking anyway), the start was always simultaneous
  and fine - remove the one-by-one start. Done 2026-10-24: `GaitDriver` poses all legs on the first tick (the planner
  runs from the second), no START_STAGGER_MS / start time; the gait answers ~1.5 s sooner after Walk. Calibration /
  servo test keep their own (working) stagger.

- [x] **B28 Planner: on four legs, walking and turning at once jams the crawl** (user 2026-10-24, robot at 80 mm,
  speed 157, stick forward + left: 1-3 mm/s for 10+ s; black box 00032). Not a cleanup regression - the same since
  the quadruped mode (d89043c, 2026-10-22), every height 50-100 mm, also slowly (40 mm/s + 0.15 rad/s); straight lines
  and turning in place work (in place it drifts 20-170 mm in 20 s). Cause: `Crawl.nextInOrder` orders the legs by
  the translation only; turning, the outer legs fall behind faster than their turn comes - one (RM) reaches its limit
  (urgency <= 0, the body holds), the next in the order (LB) is already ahead and its shift can't happen, nothing
  moves. Tried (not kept): the out-of-room leg first - better at 50 mm, worse turning in place. Needs a design: the
  order from each foot's real velocity (translation + yaw x r), or the most behind leg first when one is out of room,
  checked by a quadruped sweep (forward / sideways / turn combinations x heights) before Java + C++ + traces.
  The jam stays: a straight forward segment after it moves 0-4 mm in 10 s (`gaitrun.py --quad vy=110,yaw=0.4,t=20
  vy=110,t=10`).
  2026-10-24, the robot (black box 00038, 7427-7468 s, 85 mm, 160 mm/s, forward + turn, then straight / idle: stuck
  until the menu) - reproduced by `gaitrun.py --quad --height 85 vy=160,yaw=0.12,t=8 vy=160,yaw=0.6,t=6
  vy=160,yaw=-0.6,t=3 vy=160,t=5 t=5`, the same feet as the robot's. Two mechanisms:
  (1) the next leg (RB) has no reachable stable body pose (a grid search over shifts: 0 poses), but `swayFor` moves
  the body 0.8 mm a tick to and fro between two triangle edges - each tick's bit is feasible, so the "shift not
  possible -> the next leg" fallback never fires; only LB could lift (a ~5 mm shift).
  (2) LB's step lands where it already is: walking forward the foothold is the neutral point + the step offset, and
  LB already stands ~25 mm ahead of its neutral point (it stepped while the body waited) - it does not make room for
  LM (the fore leg of that side, 60 mm behind its neutral point, out of the comfort radius = due), whose triangle
  needs LB further back (user: "the rear legs should move and make room for the front ones").
  Idle (`Settler.settleShifting`): always the furthest leg (LM), its shift blocked, no other leg tried.
  Prototype (scratch, not committed): no progress of the need for 0.3 s = the shift is impossible; a crawl step
  shorter than 10 mm goes to the neutral point. B28 scenario 83 -> 162 mm, 20 -> 61 deg in 20 s, the stuck
  straight after it still mostly stuck (22 mm / 10 s) - not enough yet.
  **Motion - user's decision.**
  Done 2026-10-24 by the four legs plan (`docs/quadruped-plan.md`): the user chose a periodic crawl; harness grid 0 jams
  in the envelope (40-75 mm, walking tilt <= 5 deg), the feet always settle; the robot's own commands (00032, 00038)
  replayed without the jam.


- [x] **B29 Firmware: the planner overruns the 20 ms tick with the body high and walking fast** (found 2026-10-24 in
  the user's black box 00039, format 4: 272 overruns, ticks up to 33 ms, core 1 idle 17 %, while walking on six legs at
  70-101 mm, 150 mm/s, turning, step 40). Reproduced on the board (servos unpowered; simulator Control robot, 120 mm,
  160 mm/s, step 40): partsUs gait 9-15.6 ms + servos 2.6 + the OLED draw 5-6 on its tick. **Not a cleanup regression**:
  the firmware from before the cleanup (1688d9a) is worse in the same run (gait 15-22 ms, overruns faster). The cost:
  `LiftScheduler.liftLegs` -> `timeToLimit` -> `isLegFeasibleAt` ~2/3 of the planner (each an IK + both neighbours'
  segment ends), up to ~70 a tick (native profile).
  Measured further (2026-10-24, native, IK calls counted per planner section; the ESP32 ~45 us per IK with its math):
  the worst ticks ~330 IK - the urgency pass 110-140, moveBody's bisection 70-100, the rest 100-170 (footholds:
  reachAlongRay / isFootholdClear, the swings' paths and wouldGetCloser, updateFeet); maxStepHeight 30 every 10th tick.
  Caching the neighbours' segment ends across the urgency pass (bit-identical) gained only ~4 % - not kept. The tick
  also carries the OLED: draw 5-6 ms on the frame tick + 2.7 ms I2C send every tick (worst tick = planner 15 + servos
  2.6 + draw 6 + send 2.7). Options (the user's choice): (1) draw the OLED frame in a task on core 0 (only the I2C send
  stays in the loop, it shares the bus with the PCA9685) - ~5 ms off the worst tick, no motion change; (2) fewer
  feasibility checks in the planner (an algorithm change, traces change - six legs!); (3) a speed / height limit high
  up (behaviour). Until then: high (> ~90 mm) and fast walking overruns now and then (as before the cleanup).
  **The planner analysed (2026-10-25)**, tools: `gait/gaitProfile.h` (sections with inclusive / self time and calls per
  tick, the CPU cycle counter; only with `-D GAIT_PROFILE`), env `gait-profile` (live, a report every 10 s on the
  serial port), the gait bench replaying a black box recording through `GaitDriver` (`/gait/replay.hbb`, envs
  `gait-bench` / `gait-bench-profile`; `docs/firmware.md` Planner profile). Findings:
  - **The replay of 00039 is exact** (posture, height, position identical in all 6504 walk ticks) - the user's session
    is now a repeatable benchmark.
  - **On the bench the same ticks take at most 12.4 ms** (mean 1.4, p99 9.0; 23 over 10 ms, none over 15) - **on the
    robot in that session up to ~28 ms** (`workUs` 30.7 minus ~3 ms servos / UI; 106 over 20 ms). The planner's work is
    the same (deterministic): **the robot runs it 2-2.5x slower than the idle bench** - the rest of the firmware on the
    other core (Wi-Fi / AsyncTCP, web task, SD writer) slows the loop down, most likely through the flash cache (the
    planner runs from flash). Evidence: the profile build (only more code, the same work) replays *faster* (mean 0.95
    ms, worst 8.5) - the timing depends on the code's layout in flash by ~40 %. Not proven yet: to measure.
  - Where the time goes (the worst tick on the bench, 8.3 ms): **IK 52 %** (422 calls, ~10 us each; live up to ~21 us
    each), liftLegs 4.8 ms (`timeToLimit` -> `isLegFeasibleAt` 59 calls 3.8 ms), moveBody 1.7 (`feasibility` x9 - the
    bisection), tilt 1.7, neutral points recomputed 1.4; segment ends 267 calls 0.6 ms, reach checks 278. Live (90 mm,
    turning): two kinds of slow tick - liftLegs heavy (timeToLimit 7.7 ms + chooseFoothold 5.5) and moveBody's
    bisection heavy (13 feasibility calls ~6 ms).
  - Next (to decide with the user): (a) the cache first - the hot planner code (IK, Frames, Reach, LegClearance) into
    IRAM (`IRAM_ATTR`, no behaviour change, traces identical), measured on the robot; (b) fewer IK calls - the same
    foot's IK is computed several times per tick (reach, segment ends, feasibility at the look-ahead): a per-tick
    cache; (c) a shorter bisection (behaviour: traces change).
  **IK cache (2026-10-25, (b))**: `tools/blackbox_replay.cpp` (00039 on the PC): 57 % of the IK calls repeat an input of
  the same tick, 9 % one of the previous tick - from many places (moveBody's feasibility -> liftLegs' timeToLimit at the
  same pose 12 %, updateFeet -> GaitDriver's servo angles 6.5 %, timeToLimit itself ~9 %, the swing's position twice
  3.5 %...), so a cache in `LegKinematics::inverse` rather than fixes at each place: the point's float bits -> the angles,
  64 sets x 2 (3.6 KB), never cleared (a pure function), C++ only (identical results; traces bit-identical). Hits 65 %
  (of 66.6 % possible). The gait bench, 00039 replayed exactly: mean 1358 -> 506 us, p99 9.0 -> 3.8 ms, worst 12.4 ->
  6.0 ms, over 10 ms 23 -> 0. **On the robot** (servos unpowered, the same scripted walk from the simulator before / after:
  120 and 90 mm, 159 mm/s, step 40, turning and crab, 2 min): tick work mean 9.55 -> 6.88 ms, p99 18.6 -> 12.5, worst
  21.8 -> 13.8 ms, over 15 ms 307 -> 0, **overruns 260 -> 0**. (a) IRAM not needed for now.
  **Again 2026-10-25** (the user's 00065, walking fast with LEVEL on, tilted: 327 overruns in 143 s, ticks up to 31 ms):
  the IMU read (2.2 ms, added with the IMU work) before the planner and the OLED after it -> the IMU read on core 0
  during the planner, the OLED only with time left in the tick (`docs/firmware.md` Control loop, a1fda8c). On the board
  (servos unpowered, simulator over Wi-Fi, 158 mm/s, step 30, LEVEL + the TILT stick, 195 s): 5 overruns, slowest tick
  21.0 ms. **Closed 2026-10-25** (user): the powered robot only adds the body's real motion and the phone - the black box
  of normal use shows overruns (`summary`: "ticks over 20 ms", system "overruns"); reopen if they come back.

- [x] **B33 Planner: a swing hung in the air for good high up with LEVEL (2026-10-26, user's 00072: a jam on six
  legs at 101 mm, full speed turning, LEVEL on)**: the planner on the PC did not reproduce it from the recorded sticks
  (the gait depends on its whole history); random 60 s sequences at 90-110 mm with LEVEL-like tilt / slope (+-3 deg) did:
  4 of 100 stalled (2.4-7.2 s), none without the tilt / slope. Two livelocks: a held swing replanned every 3 ticks to a
  foothold "clear" of the neighbours whose path was blocked again at once; once that was capped (3 replans -> the
  foot put straight down), the foot put down won the urgency tie with its neighbour (both out of room) and was lifted
  into the same path again. Fixed (Java + C++, `SwingLegs` `MAX_REPLANS`, `PUT_DOWN_REST` 0.5 s): 0 of 600; the earlier
  traces identical, a new trace scenario (`highUpWithLevel`, the robot's calibration) runs the put-down - C++ matches;
  `GaitPlannerTest.noSwingHangsHighUpWithLevel` fails without the fix.

- [x] **B32 Firmware: one page load killed the Wi-Fi until a reset (2026-10-26, user: "no route to host")**: 00070 - the
  phone's app connected (WebSocket, control every 50 ms) in walk mode, then a page load: the heap 30 -> 2.7 KB in a
  second, the largest block 1 KB, it never came back (58 KB free in the menu later, the largest block 4 KB, the PC's ARP
  unanswered, serial answers cut mid-line). Reproduced in the menu (`curl` 5 files at once + a WebSocket client sending
  like the app): each sending response holds ~13 KB until its last ACK (the open file, the library's 2 MSS send
  buffer, the unacknowledged segments); two at ~26 KB free left nothing for the Wi-Fi driver to take in the ACKs that
  would free it - every response stuck for good. Fixed (`SdCard::fileResponse`): a file is opened only with >= 20 KB
  free and an 8 KB block (waiting before the first byte - B31's safe place), its C library buffer 512 B instead of
  4 KB, the size from `stat` (no extra open). Tested: 5 page loads x 5 files with the WebSocket sending - 25 / 25, at most
  0.9 s, the Wi-Fi alive; a recording alone 2.7 s, with the WebSocket 21 s (the brake). Still open (B31): a recording
  downloaded while pages load stops (the Wi-Fi stays up now). Untested in walk mode (~30 KB free: one file at a time).
  Follow-ups (same day, user): at most 3 WebSocket clients, observers' robotState once a second; the robot shows its
  problems on the OLED and repairs a starved Wi-Fi in the menu (`docs/firmware.md` Problems on the OLED).

- [x] **B31 Firmware: the web app did not load (2026-10-25, user: phone and PC)**: every file answered 200 with 0 bytes.
  Causes: (1) the gait bench's planner + kinematics were in every build (`GaitBench::planner`, `::kinematics` - with the IK
  cache 6.8 KB of static RAM): the heap at rest fell below B30's 28 KB brake, which then held every file for good - fixed:
  `gaitBench.cpp` only with `GAIT_BENCH` (static RAM as before the cache); (2) found while testing: two clients loading
  the page at once (8 files) sank the heap to 3 KB and the Wi-Fi stack stopped - each response opened its file at once
  and an open file costs ~10 KB (FatFs's per-file sector cache, `CONFIG_FATFS_PER_FILE_CACHE`, + the C library's
  buffer; the VFS allows 5 open files - 404s); (3) B30's brake on every file: waiting responses hold the memory they
  wait for - no file ever sent. Fixed (`SdCard::fileResponse`): a file is opened only when its response gets one of 2
  sending slots and closed when sent (the others wait without a file - as browsers queue), the LOW_HEAP brake only for
  files >= 64 KB (recordings). Tested (`curl`, 2 clients x 6 page loads, page loads during a 3.2 MB download): 64 / 64
  requests, at most 1.4 s; a download alone 3.2 MB in 14 s.
  **Open**: a big download while pages load stops for good (~700 KB): ESPAsyncWebServer takes an in-flight credit
  for every `_ack` round of a response longer than the TCP window, also one that sent nothing (`RESPONSE_TRY_AGAIN` of
  the brake), and only an ACK gives it back - after two empty rounds nothing is in flight, no ACK comes, the response is
  never asked again. A trickle instead of nothing (256 B) sank the heap to 3 KB - reverted. To do: patch the library (no
  credit for an empty round) or a brake that never returns nothing mid-file; until then: download recordings with the
  page closed (`robot.py` / the simulator).

- [x] **B30 Firmware: the heap fell to 5 KB during Wi-Fi downloads** (found 2026-10-24 by the black box's system record
  - B17's "heap >= 12 KB" was sampled once a second; the true minimum, `heap_caps_get_minimum_free_size`, is lower): the
  user's 00039 5 KB, a 2.6 MB download 6 KB. The download brake (`SdCard` `LOW_HEAP`, sends nothing below it) 16 ->
  28 KB: the minimum 19 KB (twice), the download as fast (11 s). Commit: this one.

## T - tests / parity harness

- [x] **T-PARITY (high, before P-*)**: `test_gait` compares with a 1e-3 mm tolerance and `speedScale` to 1e-3, parses
  `stabilityMargin` but never asserts it, doesn't trace roll / pitch / `governorScale` / neutral points; only default
  tuning (never `maxJointSpeed > 0`, governorK / minStanceKnee / maxCenteredStepOffset = 0, `setStepHeight` changes,
  `maxStepHeight()`); `GaitTraceExport` creates a new planner on every reset while `GaitDriver` reuses one - `reset()`
  leaves `governorLeg`, `governorCachedLimit`, `swingHeldTicks`, `postureStep` / `stage`, `reachHint` as they were
  (untested path). Do: exact comparison (compare Java's printed text / `%a`), add the missing columns and scenarios
  (incl. tuning variants and a reused planner). Done: every value bit for bit (a 1 ulp change fails, checked);
  columns roll, pitch, governorScale, stability margin (asserted), 6 neutral points (`getNeutralPoint`, both
  languages); rows `C` (tuning), `H` (`maxStepHeight`), `r` / `z` (the same planner); scenarios for each tuning
  switch, the step height slider, a GaitDriver-like session. All bit-identical at once - the port had no hidden
  difference there. Whether `reset()` should clear the governor / posture state is a planner question (P-HIDDEN), now
  covered either way. `gait-bench` follows the format.
- [x] **T-APP (simulator)**: outgoing protocol messages (after S-PROTOCOL), RobotGait timing (resync, backlog, restart,
  undriven legs), ReplayGait seek / preroll / end, ConnectionManager routing with a fake `IConnection`, stick mapping
  parity (S-STICKS), ManualControlGait stick -> foot -> IK, BlackboxFile v1 / v2 records + new flags.
  Done 2026-10-24 (this commit): RobotGaitTest (the playback delay, resync on a stall / a restarted robot, undriven
  legs keep their command, resync() forgets), ReplayGaitTest (seek with the preroll, the ends, speed, the end and
  starting over), ManualControlGaitTest (stick -> foot in the body frame, dead zone, unreachable, joint clamp),
  BlackboxFileTest formats 1-3 built in the test (v4 by the firmware's sample). `RobotGait.update(now)`,
  `ReplayGait.update(dt)`, `ManualControlGait.moveFoot(dt)` take the time instead of reading the clock. Already
  covered: the outgoing messages (RobotProtocolTest), ConnectionManager routing, StickCommand parity, flags
  (EnumParityTest).
- [x] **T-FW**: `Hexapod.ino` orchestration (after F-INO), web layer (token / dispatch, packet parsers' defaults,
  `RobotStatePacket` JSON shape), `serialLink` framing / base64 / crc32 vs `tools/serial_link.py`, black box writer
  (block split, fail / remount, header clock patch), `DisplayPager`, `Mailbox` / `Fifo`; Python tools; Java decoding of
  the C-generated sample `.hbb` (`test_blackbox` writes `.pio/blackbox_sample.hbb`; the Java test reads a checked-in
  copy).

## P - portable core / planner (Java `sim/.../robot`, C++ `firmware/src/gait`)

Sizes: `GaitPlanner.java` 3131 lines (~140 methods, ~150 fields: 60+ state, 45 tuning); `gaitPlanner.cpp` + `.h`
2378 + 553; `GaitPlannerTest.java` 840. Methods > 45 lines: `updatePosture` 86, `isFeasibleTilted` 81, `tilt` 64,
`swingPosition` 64, `liftLegs` 56, `crawlNext` 53, `settleShifting` 51, `settleLegs` 50, `tick` 48,
`computeNeutralPoint` 48, `neutralPoint` 45, `describeBlock` 44, `liftLegsOnFour` 44, `swayNeed` 43, `governor` /
`isLegFeasibleAt` / `isFootholdClear` 42.

  Closed 2026-10-24 (this commit): covered by now - the orchestration (test_robot_controller), token / dispatch /
  parsers / robotState / limits (test_control_token, test_remote_commands), base64 / CRC32 / uploads
  (test_serial_upload), the C sample decoded by Java and Python, the writer's block packing (`BlockPacker`, the
  writer uses it). Not worth host stubs: `Mailbox` / `Fifo` (one FreeRTOS call each), `DisplayPager` (U8g2), the
  writer's remount / header patch (Arduino `File`; checked live - B16, a write error test 2026-10-20). The serial
  framing is checked end to end by the CLI's SerialFilesTest and live transfers.
- [x] **P-SPLIT** - decomposition (both languages): `GaitPlanner` stays the facade (public API + `tick()` order, ~400
  lines); shared `PlannerState` (pose, phase, feet, command) referenced by member components (Java final fields, C++
  by-value members), cross-calls through references, no interfaces / lambdas. Components and their state:
  | Component | Members | Own state |
  |---|---|---|
  | Reach (tilt-aware queries) - **done** (`Reach`: the pure queries; isFootAllowed / isClearOf / reachAlongRay / maxStepHeight stay in the planner - they need the feet) | `isReachableIn{Body,Leg,RealLeg}`, `levelLegToLeg` / `legToLevelLeg`, `isFootAllowed(By)`, `isClearOf`, `legDistance`, `reachAlongRay`, `reachRange` / `reachEdge` / `isReachableAtSample`, `maxStepHeight` | `reachTilt`, `reachHint[]`, `angles` (hidden output), `minFootRadius`, `minStanceKnee`, `legClearance` |
  | NeutralPoints - **done** | `neutralPoint`, `computeNeutralPoint`, `centreQuadrupedNeutral`, `isQuadrupedShiftReachable`, `neutralOffset` | `neutral[][]`, spec + cache fields, `quadNeutral`, `raiseMask` |
  | Feasibility | `isFeasible(Tilted)`, `infeasibleAt`, `isLegFeasibleAt`, `footAt`, `timeToLimit`, `stepPose` | `candidate`, `candidateTilt`, `candidateFoot`, `infeasibleLeg` |
  | Stability - **done** (`Stability`: support / without polygons) | `currentStabilityMargin`, `isStableWithout`, `requiredMargin`, `swayNeed` | `polygon`, `stabilityMargin`, `swayX/Y` |
  | BodyMotion | `accelerate`, `moveBody`, `moveHeight`, `moveHeightBob`, `shiftBody`, `tilt` | `commandV*`, `heightSpeed`, `heightLimited`, `speedScale`, `bodyShiftX/Y`, `tiltRoll/Pitch`, `tiltBlockingLeg` |
  | Swing - **done** (`SwingLegs`) | `startSwing`, `advanceSwings`, `replanSwing`, `putDown`, `wouldGetCloser`, `swingPosition`, `jointSpaceSwingPosition`, `swingTimeFor` / `stepTimeFor`, `chooseFoothold`, `isFootholdClear`, `rememberLiftOffset` | `swings[]` (`Swing`) |
  | Governor (most self-contained) - **done** (`Governor` class) | `governor`, `governorLegLimit` | 17 `governor*` fields |
  | LiftScheduler (six legs) - **done** | `liftLegs`, `lift`, `liftAheadFor`, `has{Swinging,Waiting}Neighbour`, `shiftBodyTowardsSupportWithout` | `urgency`, `considered`, `waiting` |
  | Crawl (four legs) - **done** | `liftLegsOnFour`, `crawlNext`, `swap`, `indexIn`, `behindNeutral`, `swayFor`, `isAgainstMotion`, `getCrawlNext` | `swayHold`, `swayLeg`, `crawlLast`, `crawl*[4]` |
  | Settler - **done** (shouldSettle / idleTime stay with the postures) | `shouldSettle`, `settleLegs`, `settleShifting`, `settleDuration` | `idleTime` |
  | RaisedLegs + dance hooks - **done** (`RaisedLegs`; heightBob stays in the planner: a body motion) | `startRaise`, `advanceRaised`, `raisedFoot`, `raisedAngles`, `raiseNextLeg`, `lowerNextLeg`, `hasRaisedOffset`, `setRaisedOffset`, `setHeightBob` | `raises[]` (`Raise`), `raiseMask`, `heightBob(Wanted)` |
  | PostureMachine - **done** | `updatePosture`, stage methods, `postureTargetHeight`, `postureHeightSpeed`, `isSteppingStuck`, `areFeetSettled`, `isStill`, `isAtHeight`, `standUp`, `lieDown`, `setQuadruped` | `posture`, `postureStep(Time)`, `stage*`, `standHeight`, `quad`, `quadWanted`, `lieDownPending` |

  Extraction order (each its own commit pair Java -> C++, trace unchanged): (0) T-PARITY; (1) cosmetics P-NAMES /
  P-COMMENTS; (2) P-CONFIG; (3) P-LEGSTRUCTS; (4) Governor; (5) NeutralPoints (with P-NEUTRALCACHE); (6) Reach (with
  P-HIDDEN `reachTilt` as a parameter); (7) RaisedLegs; (8) Stability; (9) Swing; (10) Crawl + LiftScheduler; (11)
  Settler; (12) PostureMachine (with P-FLAGS, P-STEPS).
  Done 2026-10-24 (steps 2-12, progress log): GaitPlanner (Java 3062 -> 1117 lines, C++ .cpp 2379 -> 810) keeps
  the public API, tick() order, body motion (accelerate / moveBody / moveHeight / shiftBody / tilt), feasibility
  (isFeasible, timeToLimit, isLegFeasibleAt) and the output (updateFeet); parts: GaitConfig, Governor,
  NeutralPoints, Reach (+ Tilt), RaisedLegs, Stability, SwingLegs, LiftScheduler, Crawl, Settler, PostureMachine.
  The parts reach the planner's state through package access (Java) / friend (C++) - no PlannerState object yet
  (BodyMotion / Feasibility not split off: they are what the planner itself does now).
- [x] **P-CONFIG**: the 45 tuning values -> `GaitConfig` (Java class with public fields, C++ POD); ~30 non-final fields
  without setters are de facto constants; setters only used by tests / `tools/gait_sweep.cpp` / nothing
  (`setSwingDuration`, `setLiftAheadTime`, `setFootholdFraction`, `setMinStabilityMargin`, `setMinFootRadius`,
  `setMaxBodyHeight`, `setMaxAcceleration`) go through the config. Constants are declared in two places on each side
  (Java top + middle of the class; C++ `.cpp` and `.h`) - one place.
  Done 2026-10-23 (5a236db Java, 8bdc4cf C++): 43 fields in `GaitConfig` (Java class / C++ struct `gait/gaitConfig.h`)
  behind `getConfig()`, read every tick; only `setGovernorK` stays (drops the cached limit); constants in one block.
- [x] **P-LEGSTRUCTS**: per-leg parallel arrays (swing, raise) -> arrays of structs (`SwingState swing[MAX_LEGS]`).
  Done 2026-10-23 (098708a Java, 502596d C++): 17 arrays -> `Swing swings[]` (start, target, progress, lift, time,
  minTime, down, heldTicks, lastWalkTime, liftBehind) and `Raise raises[]` (progress, direction, ground, lifted, from,
  offsetWanted, offset).
- [x] **P-HIDDEN (high)**: hidden channels - `reachTilt` swapped and restored in 3 places; `angles` an implicit IK output
  read later (comment warns); `infeasibleLeg` side output read only by `tilt()`; `heightLimited` set in `moveHeight`,
  read in `updatePosture`; `swayHold` set in `liftLegsOnFour`, read by `moveBody` next tick; `point2` overwritten by
  `neutralPoint`; the polygon built by `currentStabilityMargin()` before `isFeasible` uses it. Make them explicit
  parameters / return values where it doesn't change float results.
  The support polygon done 2026-10-24 (a6168ea, 6e70944): isFeasible takes it as a parameter; stability checks use their
  own polygon; swayNeed's direction is an out parameter.
  `reachTilt` done 2026-10-24 (481cc87, 8f9d1c8): every Reach query takes its Tilt; `angles` stays Reach's IK output
  (documented, the planner reads the knee right after a check).
  The rest done 2026-10-24 (this commit): `infeasibleLeg` -> `feasibility()` returns FEASIBLE / INFEASIBLE / the
  blocking leg (`tilt()` takes it from its first check); `moveHeight` / `moveHeightBob` return "cut short", `tick()`
  sets `heightLimited` from them in one place; `swayHold` is `Crawl.isHolding()` since P-SPLIT; `point2` is a local
  scratch filled by `neutralPoint(i, out)` - nothing hidden. Traces identical.
- [x] **P-FLAGS (high)**: mode flags overlap - `quad`, `quadWanted`, `quadNeutral`, `neutralCachedQuad`,
  `hasRaisedLegs()` (from phases, 9 uses; true during RAISING step 2 while `quad` is false), RAISING / LOWERING
  postures, `raiseMask`; `lieDown()` re-enters itself via `lieDownPending` from `updatePosture`. One clear model
  (e.g. stance mode enum + transition) in the PostureMachine.
  Partly 2026-10-24 (88432c0, 09ad106): quad / quadWanted / lieDownPending live in PostureMachine with one doc of how they
  relate to the RAISED phases and NeutralPoints' quad; no new state model (would change the transition logic -
  to discuss).
  Closed 2026-10-24 (this commit; the user accepted a new model only if it improves things): the flags are three
  layers on purpose - the request (`quadWanted`, `lieDownPending`), the mode (`quad`, its neutral points) and the
  legs really in the air (the RAISED phases: `hasRaisedLegs()` picks the crawl / stability / governor values, true
  already while the legs go up). One enum would multiply the postures (lying down / dancing from four legs...) for
  no gain. Done: `lieDown()` no longer re-enters itself from `update()` (`startLyingDown`). Traces identical.
- [x] **P-NEUTRALCACHE (high)**: the neutral point cache key is a NaN sentinel (`neutralSpecHeight` NaN = follow
  the height) + 4 spec fields + 4 cached copies + `neutralHeight/Roll/Pitch` + `neutralCachedQuad`; it misses
  `posture == STANDING_UP` and `standHeight`, which `computeNeutralPoint` reads (works only because they change with
  the spec); C++ `reset()` has a third copy of the staleness rule. -> a `NeutralSpec` value compared as one unit.
  Done 2026-10-23 (5fa3e34 Java, fc9e0da C++): `NeutralPoints` with a `Spec` (height, blend, transition + from, quad,
  standUpTo) compared as one unit; `reset()` uses the same rule (`prepare`). standUpTo in the key changed trace.csv in
  3 rows (neutral point columns only: standUp during lying down kept stale points for 3 ticks); feet / pose identical.
- [x] **P-SPECIALS**: `tiltBlockingLeg` override in 5 places; `governorCachedLimit = NaN` invalidation in 3.
  Done 2026-10-24 (d2f2f5b, 4ff9c6a): `GaitPlanner.urgency(i)`, Settler `FIRST` (C++ used INFINITY in one of the two -
  same choice); the governor invalidation is `Governor.forgetLimit` / `restart` since step 4.
- [x] **P-DUP (medium)**: `behindNeutral` == `rememberLiftOffset`'s formula; `describeBlock` an old drifted copy of
  `isFeasibleTilted` (delete with D-PLANNER); two near-duplicate branches of `isLegFeasibleAt`; best-leg selection in
  `settleLegs` and `settleShifting`; the polar swing arc midpoint in `swingPosition` and `isFootholdClear`; the
  swing-start copy in `startSwing`, `replanSwing`, `putDown`; stage steps 1-2 same for LYING_DOWN and STANDING_UP;
  predicted centre of mass (yaw x command x swingDuration) in `isStableWithout`, `swayNeed`, `isAgainstMotion`;
  `(raiseMask & (1 << i)) == 0` x5; "skip RAISED" loops (RAISED appears 30x); neighbour loop `for k = -1..1 step 2` x4;
  12 hand-written bisections (a helper needs a non-allocating predicate in Java - pre-built inner objects - or keep).
  Careful: `neutralOffset` (sqrt) and `settleShifting` (`Math.hypot`) round differently - don't merge.
  Done 2026-10-24 (ca2ff27, 42a652f): stage steps (`PostureMachine.advanceStages`), `behindNeutral` once
  (`SwingLegs`), the swing start copy (`startHere`), the raiseMask test in NeutralPoints (`staysDown`); `describeBlock`
  went with D-PLANNER. Kept on purpose: the predicted centre of mass (isStableWithout multiplies by swingDuration
  before the rotation, swayNeed / isAgainstMotion after - different rounding), the two branches of isLegFeasibleAt
  (the tilted one reuses the IK for the clearance), the settling best-leg loops (sqrt vs hypot), the swing arc
  midpoint (position interpolates by s, isFootholdClear takes the middle), the neighbour loops and the bisections
  (a shared helper would need a predicate object in Java).
- [x] **P-STEPS**: posture steps 0-4 bare ints -> per-posture enums (same values); magic numbers 0.5f (cache step, reach
  grid x3), 0.2f (foothold fraction step), 3 (min stance legs), 4 (crawl), `Float.MAX_VALUE` as a priority.
  Steps named 2026-10-24 (88432c0, 09ad106), an enum since (f804aed, abe54e6 - the quadruped transitions start at
  their own first step); the magic numbers named 2026-10-24 (d2f2f5b, 4ff9c6a): Reach.GRID, SwingLegs.FRACTION_STEP,
  MIN_STANCE_LEGS, Crawl.LEGS, Settler.FIRST (the 0.5 mm neutral cache step was NeutralPoints.SAME_HEIGHT already).
- [x] **P-COMMENTS**: comments telling history (dates, "before", "12 made the slowest ticks") -> `docs/gait.md`, keep a
  one-line why. Stale: `.h` Posture doc says stages ~10 mm (STAGE_HEIGHT 20); `neutralSpecHeight` doc mentions a
  non-existent field; `maxStepHeight` hard-codes "60"; Java orphan Javadoc before the governor; `getStepHeight` carries
  `speedScale`'s doc. Done: the five stale ones fixed; dates, "user" attributions and "was X" stories out of the
  planner's comments (both languages) into `docs/gait.md` "Where the defaults came from" - the measured reasons stay
  at the values (they explain the numbers); `gait.md`'s stale `postureHeightSpeed` (15 -> 40 mm/s) fixed.
- [x] **P-NAMES**: Java / C++ naming differences - `next` / `previous` vs `nextLeg` / `previousLeg`, `swap` vs
  `swapCrawl`, `postureHeightSpeed()` vs `postureSpeed()`, `reachRange(.., float[] out)` vs `(.., float& first, float&
  last)`, `centreQuadrupedNeutral` field vs parameter, locals `cos/sin` vs `c/s`; `setBodyTilt` returns `this` in Java,
  `void` in C++. Unused params: `footVelocityX(x, y)` ignores x, `footVelocityY` ignores y; `stepTimeFor` ignores
  `to[2]`. Done: Java `nextLeg` / `previousLeg` / `swapCrawl`, the method `postureSpeed()` (it shared the field's
  name), `c` / `s` locals; C++ `setBodyTilt` returns `*this`. Kept on purpose: `footVelocityX/Y(x, y)` and
  `stepTimeFor`'s `to` are functions of a point (documented); `reachRange` out-array vs references = the languages'
  idioms; `centreQuadrupedNeutral(points)` goes with the NeutralPoints step (P-NEUTRALCACHE / P-STRUCTDIFF).
- [x] **P-STRUCTDIFF (parity, medium)**: C++ only - `updateNeutralPoints` / `neutralError` (keeps old points where Java
  throws); the `candidateEnd` / `segmentEndAt` IK reuse; trig caches in `BodyPose` / `LegMount`; per-leg `JointLimits`
  (Java has only the symmetric model -> calibrated limits tested only by `test_gait_driver`, no parity check); `minf` /
  `maxf` vs `Math.min/max` on NaN and +-0; `!(a == b)` vs `Float.compare` for `neutralCachedFrom` (safe only because
  `from` is never NaN during a transition). Java only - `describe*`, `getSwingTarget`, `getNeighbourDistance`,
  `getSupportPolygon`, `getLegClearance`, 4-arg `tick`. Direction: Java `JointLimits` mirroring C++ (P-LIMITS).
  Done 2026-10-24 (this commit): per-leg limits came with P-LIMITS; `neutralError` / `updateNeutralPoints` and the
  `neutralCachedFrom` compare are gone since P-NEUTRALCACHE; `minf` / `maxf` now Java's exactly (NaN wins, -0 below
  +0; test `test_min_max_as_java`); the rest kept on purpose and listed in `docs/gait.md` (code layout).
- [x] **P-LIMITS**: `LegKinematics.withinServoLimits(mount, ...)` static symmetric model + overloads without margin ->
  Java `JointLimits` like C++, so Java tests can run the robot's calibration.
  User 2026-10-24: do it - Java planner / manual mode / the simulator moving servos within the same per-servo ranges
  as the robot, and the base for a later servo end point calibration (CLAUDE.md item 12).
  Done 2026-10-24: (1) 981079c Java JointLimits + the planner per leg, trace L rows + a scenario with the robot's
  calibration defaults (C++ bit-identical; the calibrated limits are in the parity check now); (2) 2bbdf53 firmware
  `servoLimits` message; (3) 2fb8498 simulator ServoTravel: the Free planner, Manual (clamp) and the joint sliders use
  the robot's travel while connected. Left: the drawn limit arcs (LegLimitsRenderer, HexLeg) show the model.
- [x] **P-OTHER**: `JointLoad` (simulator only) mixes double / float, flattens joints `leg*3+joint` where the rest uses
  `[leg][3]`, re-derives forward kinematics instead of `LegKinematics`, one global stall torque - mark as outside the
  port. `ServoModel`: a latency above the 16-slot queue applies commands early silently. `Frames.java` recomputes trig
  where C++ caches (identical results). `LegClearance.java` takes coxa / femur lengths the kinematics already has.
  `RobotGeometry.INITIAL_FOOT_DISTANCE` only used by the old `MovementController`.
  Done 2026-10-24 (this commit): `JointLoad` moved out of the portable core to `sketch/kinematics` (simulator only -
  its double / flat arrays / own FK stay, it is not ported); `ServoModel.setLatency` refuses more than the queue holds
  (`MAX_LATENCY` 0.3 s - it applied commands early silently); `LegClearance` takes the lengths from its
  `LegKinematics` (as C++; GaitPlanner passed RobotGeometry's even with other kinematics); `INITIAL_FOOT_DISTANCE`
  -> `MovementController`. `Frames` without trig caches: listed in gait.md (P-STRUCTDIFF). Traces identical.

## D - dead code / legacy (delete, behaviour identical)

- [x] **D1 Simulator old gaits**: `TripodGait` (breaks after the first leg; `MovementService.advance` returns the
  target -> does nothing), `QuadGait` (empty) - registered in `Hex.java`, listed in `gui.xml` as "unfinished".
  `MovementService` (154 lines; private methods unused: `advanceLine`, `advanceParable`, `generateTarget`,
  `invertVector`; static `parableHeight` fed by the `parableSize` input). With them: `IGait.usesParableWalk`,
  `parableSizeControls`, `exception/*`, `HexLeg.getBorderFromDirection` x2, `getWalkerService`.
- [x] **D2 Simulator unreferenced**: `util/Oscilator`, `models/Cone2D`, `exception/StartPositionNotSet`,
  `models/event/ITargetUpdated`; `kinematics/FK` + `AbstractKinematicModel` (only `IKTest`); `sketch/kinematics/IK`
  duplicates `robot/LegKinematics` (`HexLeg.move` uses IK, `setAngles` uses LegKinematics) -> unify on LegKinematics.
  uiLib (note only): `IView`, `text/Selection`, `ISetHandler`, `IGetHandler`. Done: the three unreferenced classes;
  the IK / FK / AbstractKinematicModel part is a refactor -> **S-IK** below.
- [x] **D3 Simulator unused members**: `IConnection.onJsonMessage` + per-type handler maps in Serial / Websocket;
  `ConnectionManager.getConnectionRawObject`; no-op MESSAGE handler in `ConnectionControls`;
  `GaitController.setGaitToPrevious` / `previousGaitId`; `Serial.getActivePort` (public `activePort`);
  `HexModel.setModelPosition`; `HexLeg.rotate`, `getRelative/AbsolutePosition`; `Hex.RUMBLE_OFF`;
  `ManualControlGait.registerLegMovedEventHandler`; shadowed `Gamepad.eventQueue`; unused imports (IDE warnings:
  `AbstractEventManager` HashAttributeSet, Websocket Serial, ConnectionControls Config / EventType, HexLeg PConstants ...);
  pointless `connectionEventHandlers != null` checks in Websocket.
- [x] **D-PLANNER**: `describeLegs` / `describeBlock` (no callers; `describeBlock` drifted) - keep a debugging aid only
  if it is rewritten on top of `isFeasible`. Deleted (Java only; `describeLegs` also called `chooseFoothold`, which
  changes scratch state).
- [x] **D4 Firmware**: admin / retransmission path (B1); `Servo::setAngle` (only `setAngles` used); `split()` and
  `SCREEN_WIDTH/HEIGHT` in `Hexapod.ino`; Maestro defines in `hardware.h`; `AbstractDataPacket::valid` / `setValid`
  (never set, `ModeRequestPacket` shadows it); duplicate includes (`Wire.h` twice, `stdlib`, `string`); typos
  "AcessPoint", "avilable"; `test/README` PlatformIO boilerplate; client Wi-Fi path (`connectToWifi`) unreachable while
  `ALWAYS_HOTSPOT` (keep or delete - user decision); `Config::saveConfig` writes defaults on first boot. Keep (planned
  IMU work, mark them): unused IMU fields (`mpuInterrupt`, `fifoCount`, `mpuIntStatus`), `getAngle`, `math/vector3F`.

## S - simulator app structure (`sim/.../sketch`)

  Done 2026-10-23: everything above deleted; the IMU fields marked as kept in `imu.h`. The client Wi-Fi path
  (`connectToWifi`, `Config::saveConfig` / `/config.cf`) stays - user 2026-10-23: they will refine and implement it.
  Done 2026-10-27: replaced by the settings in NVS (`settings/`, `web/link.h`, docs/firmware.md Settings) - `Config.h`,
  `/config.cf` and `ALWAYS_HOTSPOT` deleted; joining a network works (non-blocking, the hotspot when it fails).
- [x] **S-VIEWSTATE (high)**: "which gait is shown" rebuilt in 5 places (`Hex.draw`, `GaitControls.refresh`,
  `ConnectionControls.update` posture button, `ReplayControls.update`, `PlaneSelectionManager.isManual`), each with
  its own `connected && != REPLAY` rule. -> one `AppMode` / `ViewState` object (mode, walk gait, connected) deriving the
  active gait, follow mode, panel visibility; `Hex.draw` only input -> state -> render.
  Done 2026-10-24 (6e41268): `sketch/ui/ViewState` (unit tested), owned by GaitControls; checked live.
- [x] **S-STICKS (high)**: stick mapping in `Hex.draw` (local gait, RobotLink, Manual), tilt mapping a third copy; port
  `axis` / `fromCommand` / `tiltFromCommand` from `gaitDriver.h` into the portable core (`robot/gait/StickCommand`),
  use it from FreeGait (and the dance), pin it with a Java / C++ test (fixes B10).
  Done 2026-10-24 (42f6657 Java, 7eef5aa C++): StickCommand (Java robot/gait, C++ gait/stickCommand.h), FreeGait and GaitDriver
  use it, the same 7 cases in StickCommandTest / test_stick_command_cases; HexModel's direction only draws the arrow,
  IGait.advance(MovementController). blackbox.py still has its own copy (X-CONST).
- [x] **S-ROBOTLINK**: `RobotLink` (385 lines) = protocol + state cache + control timer + manual mode -> `RobotProtocol`
  (build / parse), `RobotStateCache`, `ControlSender`; every instance starts a never-stopped timer thread (tests too).
  Done 2026-10-24 (34abfef): RobotProtocol + ControlSender (thread from the first control); RobotLink keeps the state cache
  and the API (no separate RobotStateCache - small enough now).
- [x] **S-PROTOCOL**: JSON built by concatenation / `String.format`, telemetry layout hard-coded (`7 + j`, roll / pitch
  at 25), posture strings copied from `robotState.h`. -> `Protocol` constants, messages via `JSONObject`, golden-string
  test shared with `firmware/test/test_control`.
  Done 2026-10-24 (34abfef): RobotProtocol, RobotProtocolTest (messages read back as JSON; the robot->client examples are
  the firmware test_control ones in RobotLinkTest).
- [x] **S-DI**: `ObjectManager.create` matches constructor parameters by name; no `-parameters` -> names are `arg0`,
  `injectParent`'s "parent" never matches; HexLeg's `MovementService` / `LegLimitsRenderer` get their leg only because
  `create` registers the half-built leg before injecting; every `create` overwrites the class-name singleton
  (`get(HexLeg.class)` = the last leg). Service locator on top: `GaitController.getInstance()` in GaitControls,
  `Hex.objectManager` public static.
  Done 2026-10-24 (61d49b7): parameters by type, create unregistered, getInstance gone (Camera's two static helpers still
  use ObjectManager.getInstance - left).
- [x] **S-LAYERS**: model layer depends on UI (`LegLimitsRenderer` injects `GaitControls`, `PlaneSelectionManager`);
  `GaitControls.update` picks the ServoMonitor with an `instanceof` chain and splits `ServoMonitor.describe()` on "\n"
  indexing [0..3]. -> `IGait.getServos()` default method, a stats record from ServoMonitor.
  Done 2026-10-24 (20082cc): as proposed; the show-all flag in PlaneSelectionManager (LegLimitsRenderer still injects
  that one - it decides the plane selection it draws).
- [x] **S-BIG**: `GaitControls.configure` (~90 lines: joint sliders, legacy parable input, leg radios built in code),
  `LegMovementAreaResolver.getBorderByVector` 89, `HexBody.loadModels` 71 / `HexLeg.loadModels` 64 (hard-coded STL
  offsets -> data), `Hex.draw` 61, `ConnectionControls.configure` 58, `FreeGait.renderWorld` 58,
  `GaitControls.configureFreeGait` 49, `MovementControls.initializeGamepad` 47. Biggest files: uiLib `Element` 469,
  `HexLeg` 359, `Camera` 337, `ServoMonitor` 327, `GaitControls` 309, `FreeGait` 279, `BlackboxFile` 262.
  Part done 2026-10-24 (865fc3f): Hex.draw and GaitControls.configure split into named steps (getBorderByVector went with
  D1). Open: HexBody / HexLeg.loadModels (STL offsets -> data), ConnectionControls.configure / update, FreeGait.renderWorld,
  SimControl.start, HexModel.drawTargetVector, MovementControls.initializeGamepad.
  HexBody / HexLeg.loadModels -> `StlPart` tables done 2026-10-24 (renders before / after byte-identical, 3 views).
  Closed 2026-10-24 (this commit): `SimControl.start` (a dispatcher: check, sticks, the Free gait's pause / step /
  reset and render as methods, 95 -> 51 lines), `HexModel.drawTargetVector` (elevation + drawArrow); renders
  byte-identical (2 views with the arrow), the moved commands driven live. Left: `MovementControls.initializeGamepad`
  (repetitive, but no gamepad here to check a change on - not worth an untested edit).
- [x] **S-CONST**: leg count 6 in `RobotLink`, `ReplayGait`, `BlackboxFile` (use `RobotGeometry.LEG_COUNT`); 0.02 s tick in
  FreeGait `TICK`, `ReplayGait`, `RobotGait`; governor display threshold 0.97 twice; status refresh counters 15 / 5
  frames; dead zones 0.1 / 0.08 / 5; gamepad buttons `_3/_4/_5`; mutable public statics `Environment.size / spacing /
  translationZ`, `Config.MODEL_DEBUG`; camera start values.
  Done 2026-10-24 (ce10410): tick, leg count, governor threshold, manual dead zone, the mutable statics. Left as they are
  (local, used once): the status refresh counters, the gamepad button ids, the camera start values, the gamepad dead
  zone 0.1 (a stick axis -1..1, not the protocol's 5 of 100).
- [x] **S-IK**: `sketch/kinematics/IK` + `FK` + `AbstractKinematicModel` duplicate `robot/LegKinematics` (IK is a thin wrapper
  with offsets; `HexLeg.move` / `isInRangeOfMotion` use it, `setAngles` uses LegKinematics; FK only `IKTest`) -> unify on
  LegKinematics (from D2).
  Done 2026-10-24 (5941d9d): HexLeg uses LegKinematics; IK / FK / AbstractKinematicModel and IKTest deleted (tests moved).
- [x] **S-UILIB (targeted)**: three `catch (Exception e)` in the XML converters swallow layout errors.
  Checked 2026-10-24: already rethrown as ConversionException with the type / id (ac25d7c, the first cleanup) - the
  review read an old copy; only the unknown style tag is skipped on purpose (logged).

## F - firmware outside the planner

Sizes: `Hexapod.ino` 769, `tools/blackbox.py` 480, `test_gait_driver` 480, `blackbox.cpp` 424, `sdcard/.../main.js`
381, `gaitDriver.h` 315, `websocket.cpp` 297. Good shape (Arduino-free, host-tested): command, robotState, telemetry,
gaitDriver, manualDriver, record, retention, tail, boardMode, calibrationLogic, servoMath.

- [x] **F-INO (high)**: `Hexapod.ino` (~35 globals) holds control orchestration (`loop()` 88 lines, `manualTick`,
  `returnFromManualTick`, near-identical `controlTick` / `manualDriverTick`), black box record building (`logBlackbox` 65
  lines, `startBlackbox`), the robotState snapshot (`postState`), two OLED screens (`drawStatus`, `drawManual`), Wi-Fi
  bring-up + HTTP catch-all route, the web task loop + telemetry batching - none tested. Split: `control/robotController`
  (mode state machine walk / manual / return, drivers, which driver fills the telemetry - Arduino-free, host-tested),
  `blackbox/tickBuilder.h` (pure), `control/stateSnapshot.h` (pure), `ui/walkScreens.cpp`, `web/network.cpp`. Small:
  telemetry sample computed twice per tick with both black box and telemetry on; `mode == MANUAL ? poseFresh : fresh`
  repeated; ad hoc "driving" / manual-screen predicates; `hasReading() && !isBelowRange()` x3 (-> `Monitor::isValid()`);
  `isActive && !isReturning && !isReturned` (-> `manualDriver.isHolding()`); global `walking` also covers manual.
  Step 1 done 2026-10-24: `control/robotController.h` (startGait, controlTick, manualTick, returnFromManualTick,
  watchController, `walking` -> one class; `isManualHolding()`; test_robot_controller, 8 cases) - behaviour identical
  (B27 kept on purpose).
  Step 2 done 2026-10-24: `blackbox/tickBuilder.h` (`buildTick`, pure, test_blackbox case), the telemetry sample filled
  once per tick for the telemetry and the black box, `Battery::Monitor::isValid()` (x3).
  Step 3 done 2026-10-24: `control/stateSnapshot.h` (`fillGaitState`, `fillBatteryState`; test_control case).
  Step 4 done 2026-10-24: the walk / manual OLED screens -> `diagnostics/walkScreens.cpp` (next to `boardUi`, not a new
  `ui/`).
  Step 5 done 2026-10-24: `web/network.cpp` (Wi-Fi, HTTP routes, the web task loop, telemetry batching, servo limits,
  the packet handlers) + `control/channels.h` (the mailboxes / telemetry FIFO between the loop and the web side as one
  struct). `Hexapod.ino` 775 -> ~350 lines: setup, the inputs, `loop()`, postState / logBlackbox glue.
  Review fixes: `RobotController::isPicked` (the black box, with *_STARTING) next to `isDriving` (servos, telemetry). To check on the robot (flash + walk / manual / lost controller).
- [x] **F-PACKETS (medium)**: packets are long-lived `new` objects doubling as parse buffers (shared state), handlers
  get `AbstractDataPacket*` and cast C-style; IDs `static const String` in headers ("include in one TU only"),
  `ControllUpdatePacket` (typo) with a 2-line `.cpp`; `std::map<String, fnptr>` lookup; `RobotStatePacket` magic slots
  `text[10][12]` (`format(7, ...)`). -> dispatch table `{const char* type, bool (*parse)(JsonObjectConst, T&)}` producing the
  existing POD types (`Control::Command`, `Manual::Pose`, `ModeRequest`) posted to the mailboxes; host-testable
  (ArduinoJson is header-only); rename to `ControlUpdate`.
  Done 2026-10-24 (dff9fb8 + next): `web/remoteCommands.h` (controlUpdate / setMode / manualPose -> Command / Mode /
  Pose), `web/remoteMessages.h` (robotState / tokenInfo into a buffer, named number buffers), a dispatch table
  (`Websocket::setCommandHandlers`); all packet classes + AbstractDataPacket gone; test_remote_commands (8), ArduinoJson
  in the native env. Checked on the board: serial + Wi-Fi state, take / free, setMode, Control robot (walk, manual).
- [x] **F-TOKEN**: see B2 (token class, grant hack, any message takes a free token) - done with B2.
- [x] **F-BOARD (medium, reusable driver)**: board definition spread - `hardware.h` 6 legs x 9 per-leg `#define`s + `LEG_*`,
  no include guard, Maestro defines; `legConfig.cpp` token-pastes them (`LEG_CALIBRATION(n)`); LED pins, `SERVO_FREQ`
  (duplicates `SERVO_FREQUENCY`), PCA address 0x40 in `.ino` and again in `servo.h`; internal PWM servos 16 / 17 -> pins
  25 / 26 as literals; `INTERRUPT_PIN 27` in `imu.h`; the I2C clock (400 kHz) set inside `Imu::begin()` (PCA + OLED bus
  speed depends on IMU init; it also runs a blocking calibration at boot). -> one `boardConfig.h/.cpp` with `constexpr`
  structs (`LegHardware{servo[3], offsetDeg[3], inverted[3]}` x 6, pins, PCA address / frequency); `printCalibration`
  prints that format.
  Done 2026-10-24: `hardware/boardConfig.h` (namespace `Board`: `LegHardware LEGS[6]`, `LEG_AT`, pins, LEDs, PCA
  address, `INTERNAL_PWM`, battery, IMU pin, body heights); `legConfig.cpp` builds its tables from it; `printCalibration`
  prints `LEGS` rows. Checked: a host dump of every value (channels, offsets, the calibration floats bit for bit, pins)
  identical before / after; on the board `servoLimits` identical, walking. Not done: the I2C clock set in `Imu::begin`
  (moving it changes the init order of the OLED / PCA bus - not worth it while the IMU is unused).
- [x] **F-DRIVERS**: `gaitDriver.h` / `manualDriver.h` duplicate the servo emission loop and the pose copy in
  `fillTelemetry` -> `emitLeg(...)`, `fillPose(...)`.
  Done 2026-10-24: `GaitDriver::appendCommands` / `fillJointsAndPose`, used by both drivers.
- [x] **F-MAGIC**: `vTaskDelay(11)` (ticks, not ms), web task stack 10000 / priority 6, `% 50` (once a second), IMU offsets
  hard-coded in `imu.cpp`; black box records straddling the 4096 B block boundary (correct but hard to read - 4080 B
  blocks = 51 records would remove the split).
  Done 2026-10-24: web task WEB_POLL_MS / stack / priority / core named (pdMS_TO_TICKS, the same 11 ms), the black box's
  1 Hz in ticks from ControlLoop::PERIOD_MS, the IMU's start offsets named. Not done: 4080 B blocks - a file format
  change (both decoders, old recordings) for readability only. Checked on the board (menu ticks 1000 ms apart).
- [x] **F-SDSPI (user 2026-10-23)**: the ESP-IDF SDSPI driver (`esp_vfs_fat_sdspi_mount`, already in the
  framework) instead of the Arduino `SD` library: SPI by DMA, the task sleeps during a transfer instead of polling ->
  core 0 free during downloads (the B15 1 ms sleep could go), the black box writer cheaper, maybe a faster SPI clock
  (test on the card). An `fs::FS` over the VFS mount (`VFSImpl`, mount point `/sd`) keeps `fileApi` / black box / the
  web server code. Check the black box remount after a write error. SD_MMC (native host) is not possible: fixed pins,
  the board wires the card to VSPI (18 / 19 / 23, CS 5) - the user won't change the board for this.
  Research (2026-10-23, IDF 4.4.7 in Arduino core 2.0.17 - `esp_vfs_fat_sdspi_mount`, `sdspi_host_*` are in the
  prebuilt libs, no IDF build needed):
  - Data blocks (512 B) go by DMA with `spi_device_transmit`: the task sleeps on a semaphore during the transfer.
    Everything else still polls without yielding: commands, the read data token wait, and `poll_busy` after every
    written block (the card's busy time). So reads get most of the gain; writes spin while the card is busy, as
    now.
  - The write busy timeout is 5000 ms (`SDMMC_WRITE_CMD_TIMEOUT_MS`) vs the Arduino driver's 500 ms -> the likely
    fix for B16. But a 5 s spin on core 0 = the task watchdog: keep the upload pauses.
  - CRC is on in SPI mode (CMD59); multi-block reads / writes (CMD18 / CMD25); non-DMA buffers go through a
    one-sector bounce buffer. Same FatFs (LFN, UTF-8, `FF_FS_LOCK 0`, per-file cache) - the files and names stay the same.
  - Arduino glue: a `fs::FS` subclass with `VFSImpl` + `mountpoint("/sd")` (as `SDFS` does) -> `File`, `open`,
    `exists`, `openNextFile`... unchanged; `totalBytes` / `usedBytes` via `f_getfree`.
  - The SPI ISR is allocated on the core that initialises the bus: mount on core 0 (boot from a core 0 task; the
    remount already runs in the black box writer there). Otherwise every block interrupts the control loop on core 1.
  Baseline 2026-10-23 (Arduino driver, 4 MHz, `cpu-profile` env - core 0 idle loops/s vs ~400 k in the quiet menu):
  download 5 MB 176 KB/s, core 0 idle ~12 %, reads 450 ms/s, AsyncTCP queue up to 290-450, heap minimum 1.8-15 KB,
  2 wedges in 6 (B17); upload 5 MB 142 KB/s, core 0 idle ~12 %, queue <= 106, 2 of 2 fine. Black box / control loop
  timing not measured yet (needs walk mode - the battery is connected, servos would move: ask first).
  Plan (each step a commit, A/B on the robot):
  1. Baseline on today's driver: download / upload speed, core 0 idle share during a 5 MB download, the black box's
     slowest write / flush, the control loop timing (13 ms max) - the same scripts as B15.
  2. `hardware/sdCard`: `SdCard::begin(hz)` / `end()` / `fs()` (bus on SPI3_HOST, DMA auto, internal pull-ups,
     `format_if_mount_failed = false` - never formats, max_files 5 as now), `remount` over it. All `SD.` call sites
     (Config.h, sdFiles, fileApi, serialLink, blackbox, gaitBench, Hexapod.ino - ~40) -> `SdCard::fs()`. A build
     flag keeps the Arduino driver for the A/B until step 4.
  3. Measure as in 1 at 4 MHz; then 10 / 20 MHz (download speed, 10x 5 MB get + put, byte-identical, no errors).
     Black box: record in walk mode, then `blackbox pull` - no errors, no drops. The remount: only by forcing an
     error in a test build (the good card never fails).
  4. Drop the Arduino driver and the flag; the 2 ms pauses shortened / dropped only if the measurement says so;
     B16 closed if 10 fast uploads pass. docs/firmware.md "SD card".
  Done 2026-10-23 (steps 2-4 in one commit; numbers in docs/firmware.md "The driver"): SDSPI at 20 MHz (10 MHz not
  needed - 20 works, CRC on; IDF 4.4 kept any clock under 20 MHz at 400 kHz until `SdCard` set it), mounted by a
  task on core 0 (~1.7 KB of its 4 KB stack); remount tested at boot; gait-bench, black box in walk mode (0 dropped,
  0 errors, loop max 8.6 ms), serial / Wi-Fi file transfers byte-identical, web app, a full `blackbox pull` (40 MB).
  The 2 ms pauses stay (without: faster, but a longer AsyncTCP queue - B17). B16 closed after 5 of 5 uploads. Not
  done: the new 16 GB card (failed with the Arduino driver) not retried.
- [x] **F-WEBAPP**: `main.js` - ~15 page-level globals + `MODE='prod'` dev switches; localStorage try/catch load / save x4
  (-> `persisted(slider, key)`); `updateLock()` mixes lock state, button sync, status HTML (runs every 250 ms + every
  message) -> state + render; `joyleft` vs `joyRight`; status `innerHTML` with robot values; ignores `tokenInfo` (can't
  say the simulator holds control).
  Done 2026-10-24 (this commit): `main.js` regrouped - the elements in `el`, the link's state in `link`, the page's
  wishes in `controls`; `persisted(slider, key, show)` + `loadSetting` / `saveSetting` for the four saved settings;
  `updateLock` (lock / overlay) and `showStatus` (text only - nothing from the robot as HTML) apart; `MODE` dev switch
  gone; `joyLeft`; stale references to deleted firmware files fixed; the controller lock (tokenInfo, robotState
  controller) was already there. One intended change: in the stick mode TILT the governor note no longer counts the
  right stick as crab speed. New `tools/webapp_test.js` (node, stub DOM): the scenario's checks + the old main.js
  through it - only that note differs. On the card (byte-identical); the user's phone test pending.

## X - shared constants / formats (firmware, simulator, tools, web app)

- [x] **X-ENUMS (high)**: mode / posture name tables in `robotState.h`, `tools/blackbox.py`, `BlackboxFile.java`, `main.js`
  (+ `POSTURES[]` abbreviations in `Hexapod.ino`); `BoardMode::Mode` and `GaitPlanner::Posture` have no explicit values -
  reordering silently breaks every recording decoder. -> explicit values marked as wire format + a native test pinning
  them; Java `POSTURES` from `GaitPlanner.Posture`; `t.mode == 2 || t.mode == 4` magic in `ReplayControls` and
  `blackbox.py`.
  Done 2026-10-24: explicit values on `BoardMode::Mode` / `GaitPlanner::Posture` (wire format), test_control pins
  them; `EnumParityTest` (Java) reads boardMode.h / gaitTypes.h / robotState.h / record.h and tools/blackbox.py and checks
  every copy (modes, postures, the Java Posture order, event codes, tick flags; a swapped Python entry fails it); Java
  `POSTURES` from `GaitPlanner.Posture`, `BlackboxFile.isGaitMode`, the missing flags 32 / 64 / 128; Python `GAIT_MODES`.
- [x] **X-BLACKBOX**: record layout coded three times (`record.h`, Python `struct` strings + hard-coded offset 160,
  Java hand offsets + header offset 152); `BlackboxFile` lacks the newer flags (32 gaitStarted, 64 quadruped, 128
  dance). Tilt mode isn't recorded (all 8 flag bits used) - `tools/blackbox.py commanded_speed` copies
  `GaitDriver::fromCommand` and counts the right stick X as crab speed in tilt mode -> a v4 record with a second flags
  byte (format change). Decode the C-generated sample in Python and Java tests.
  Part done 2026-10-24: the checked-in sample was stale (from before the recording id, 2026-10-20 - Java never decoded the
  current layout); refreshed, `BlackboxFileTest` fails when it differs from the firmware's fresh `.pio/blackbox_sample.hbb`,
  checks the header offsets, and runs tools/blackbox.py on it (the same values as Java). Flags 32 / 64 / 128 in Java
  (X-ENUMS). Open: v4 with tilt mode recorded - a file format change, for the user.
  Done 2026-10-24 (this commit; user: "we need the data", plus system data): format 4 - 96 B records; the tick
  gets `flags2` (TILT), the planner's commanded velocity / height rate (the decoders' copy of the stick mapping is
  only the fallback for v1-3), the crawl's next leg; a 1 Hz SYSTEM record (`diagnostics/systemStats`: heap, idle per
  core, task stacks, controller, Wi-Fi clients, slowest tick, queue high-water, SD timing). The layout stays coded in
  three languages, guarded: firmware offsets test, the C-written sample decoded by Java and Python to the same values,
  EnumParityTest (TickFlag2 too). Checked on the board (servos unpowered): a walk recording decoded.
- [x] **X-CONST**: leg count defined 5x in the firmware (`LegConfig::LEG_COUNT`, `GaitDriver::LEG_COUNT`,
  `Control::TELEMETRY_LEGS`, `Blackbox::LEGS`, `Manual::`) -> `static_assert`s; 0.1 deg conversion in `telemetry.h`,
  `record.h`, `ManualPosePacket.h` + Java; stick ranges and limits in `main.js` (STEP_MIN / MAX), `index.html` (speed
  slider), `blackbox.py` (MAX_SPEED / MIN_SPEED_LIMIT / DEADZONE), `main.js showGovernor`, `Hex.java`; the "standing-ish
  posture" predicate in `main.js` and `RobotLink.java`. Direction: send the limits in `robotState` / a one-off `hello` so
  remotes don't hard-code them.
  Part done 2026-10-24: every firmware leg count checked by static_asserts in `legConfig.cpp` (`LegConfig::LEG_COUNT` from
  `Board::LEGS`; telemetry / black box counts stay explicit - their layouts fix them); the 0.1 deg factors in
  `control/wireUnits.h` (`WireFormat`; not `Wire` - Arduino's I2C object), the same float expressions. Open: the limits
  in robotState / hello for the remotes - a protocol change (web app, simulator).
  Done 2026-10-24 (this commit; user: wanted): a `limits` message (speed, step height, tempo, yaw / height rates,
  tilt, height ranges) to every remote on connecting and on `hello`; the web app sets its sliders from it, the
  simulator compares it with its own portable constants (`RobotProtocol.limitsDiffer`, shown in `simctl state`).
  Checked: serial + Wi-Fi (the simulator: no difference), the web app on the card (the user's phone test pending).
  Left as is: `tools/blackbox.py`'s stick constants (only the fallback for format 1-3 recordings); the "standing-ish"
  predicates of `main.js` (controls unlocked) and `RobotProtocol.isUp` (taking over must not lay it down) answer
  different questions.
