# Body levelling with the IMU - plan

Agreed with the user 2026-10-25 (CLAUDE.md items 8 and 14). Working list, updated with every step (like
`quadruped-plan.md`).

## Goal and rules

- **Goal**: the body stays level relative to gravity on a slope or an uneven floor, standing and walking; the same loop
  takes out the legs' sag under load.
- **Off by default** (user): a toggle LEVEL in the web app and the simulator; off, the robot behaves exactly as before.
- **The planner does not change**: it already tilts the body relative to the floor (`setBodyTilt`, walking tilted is
  tested on the robot); its footholds, swings and reach stay relative to the floor. Levelling only chooses that tilt:
  on a slope of a, the body relative to the floor = -a. The portable planner (Java + C++, bit-identical traces) is not
  touched; levelling lives in the firmware's `GaitDriver` step before the planner, host tested.
- **The TILT stick with LEVEL on** (user): the tilt relative to gravity - the stick in the middle = level, forward =
  the front up from level, whatever the slope. LEVEL off: relative to the floor, as today.
- **Limits stay**: the tilt relative to the floor at most `maxTilt` (20 deg), on four legs walking `quadWalkTilt` (5);
  a steeper slope is levelled as far as it goes and reported ("slope beyond range"). Only while STANDING (also
  walking) - not standing up, lying down, resting, dancing.
- Motion changes reach the robot only after the user's OK; the user tests on the powered robot.

## Design

- **Measured**: the IMU's up vector (`imuFrame.h`, levelled by the floor reference) -> the body's tilt relative to
  gravity (roll / pitch, only while `usable`, <= 60 deg).
- **Controller**: an integrator on the error between the wanted tilt (relative to gravity: the stick, or 0) and the
  measured one: the command to the planner (relative to the floor) += k * error * dt. Slow on purpose: settling ~1 s
  (the servos lag ~0.1 s, the DMP a little - a fast loop would rock the body); a dead band ~0.5 deg (the IMU's noise is
  ~0.02 deg, the body's own rocking while walking is larger - not to be chased step by step).
- **Anti-windup**: the integrator does not push further where the planner cannot follow (its pose's tilt behind the
  command by more than ~1 deg - reach, `tiltBlockingLeg`, the planner's own rate limit) and clamps at the limits above.
- **No response check** (one was tried 2026-10-25 after 00061 and removed after 00066): stopping the integrator where the
  measured tilt did not follow the pose cannot tell a floor turning with the body (a board held in hands, 00061) from a
  floor tilted meanwhile - on a board tilted by hand it stopped real corrections and took them back, the body jumped
  back and forth (~0.6 s period). The measurement trails the command by ~0.2 s on the robot (00066).
  **Known limitation**: where the body really does not answer - the robot held by its body, or standing on a board
  that turns with it - the correction grows until the command reaches `maxTilt` (20 deg) and is reported "slope
  beyond range"; put down, it levels back from there at the integrator's rate (~3 s for 20 deg). LEVEL is meant for
  the robot standing on its own feet.
- **Freeze** (keep the correction, don't integrate): no IMU reading, the IMU not usable (tipped), a leg in the air on
  four legs if it rocks (to measure), the posture not STANDING. **Reset** to 0 when the robot lies down (the floor under
  it may differ the next time it stands).
- **Data**: robotState `levelling` {on, correction roll / pitch (deg), limited}; the black box: a flags2 bit LEVEL (the
  rest is in the tick already: the planner's tilt = the command, the IMU's up vector = the result); controlUpdate
  `level` (bool). Additive - no protocol version change (old remotes / firmware ignore the new field).

## Steps

1. **The controller** - `control/bodyLevel.h` (no Arduino, `test_body_level`): update(on, standing, wanted tilt, the
   IMU, the planner's pose tilt, the limit, dt) -> the tilt to command; its state (correction, limited, frozen). Host
   tests against a model body: tilt = command + slope + sag x load, the servos' lag: converges within ~1-2 s without
   overshoot on a 5 / 10 / 15 deg slope in roll, pitch, both; the limit (25 deg slope -> 20 + limited); anti-windup;
   freeze on no / unusable IMU; reset when lying down; the dead band; off = the stick passes straight through.
2. **GaitDriver**: the command's `level`, the IMU's reading into `tick`, `planner.setBodyTilt(level output)`; the
   controlUpdate parser, robotState fields, the black box bit; host tests (`test_gait_driver`, `test_remote_commands`).
3. **The remotes**: the web app's LEVEL toggle (remembered like the other settings) and its note ("levelling", "slope
   beyond range"); the simulator's checkbox, its status line; `webapp_test`.
4. **On the board, servos unpowered** (my check): tilting the board by hand -> the command goes the opposite way and
   stops at the limit; LEVEL off = no change; loop timing.
5. **On the robot** (the user): flat floor (no change, no rocking); a ramp (a board / a book) standing - crosswise,
   lengthwise, diagonal: level within ~1-2 s; the sag (measured vs commanded tilt standing on flat ground); walking
   across and along the slope; four legs; the black box of each - the gain and the dead band tuned from them.
6. **Docs**: `docs/gait.md` / `firmware.md`, CLAUDE.md items 8 and 14, this file's progress.

Stage 2 (started 2026-10-25, user: "you can start stage 2"): gravity in the planner's stability - on a slope the centre
of mass projects downhill of the body centre by height x tan(slope) along the floor (levelled or not), the planner's
margins assumed a level floor.
- **Planner** (Java + C++, d54fa65): `setFloorSlope(roll, pitch)`; every stability check takes `centreOfMass` (the
  margin, lifting a leg now and at its landing, `isFeasible`'s floor, the four legs' sway, the crawl's triangle);
  `docs/gait.md` Body tilt. 0 = bit-identical to before.
- **Firmware**: `BodyLevel` estimates the floor's slope - the measured tilt less the planner's, smoothed (0.5 s) - while
  standing with a usable IMU; held otherwise; 0 with LEVEL off (LEVEL off = exactly as before). `GaitDriver` passes it
  to `setFloorSlope`; robotState `levelling.slopeRoll / slopePitch` (deg), the simulator's IMU line `floor r.. p..`.
- Not done yet: shifting the body uphill to win the margin back (six legs: the margin shrinks, the planner limits
  lifts / speed instead); the simulator simulating a slope to try it without the robot.

## Progress

| Date | Step | Commit | Note |
|---|---|---|---|
| 2026-10-25 | plan | de93ad5 | agreed with the user: the stick relative to gravity with LEVEL on, off by default, the limits as today |
| 2026-10-25 | 1 | this commit | `control/bodyLevel.h` + `test_body_level` (8 tests against a model: the planner at 45 deg/s and its reach, the servos' 0.1 s lag, the IMU 2 ticks late, a slope, sag): slopes 5-15 deg in roll / pitch / both levelled within ~2 s, no overshoot past 1 deg, then within the 0.5 deg dead band; RATE 1.5/s (time constant ~0.7 s: a 20 deg change takes ~3 s to within 1 deg); 25 deg -> limited at 20, no wind-up; the planner's reach (8 deg) -> the correction stops there; frozen without the IMU; reset lying |
| 2026-10-25 | 2 | this commit | `GaitDriver`: `setImu` before each tick, LEVEL from the last fresh command (a short gap keeps it), not while dancing; `Command.level` / controlUpdate `level`; robotState `levelling` {roll, pitch, limited, frozen}; black box `FLAG2_LEVEL`. Found by the driver test: at 50 mm the legs can't take a 10 / -6 deg slope (the planner reaches ~8.6 / 5.6) - `limited` now also when the planner can't follow, not only at 20 deg ("slope beyond range" for this height); a 5 / -3 deg slope levelled exactly |
| 2026-10-25 | 3 | this commit | the web app's LEVEL: ON / OFF (remembered; controlUpdate `level`; notes "slope beyond range", "level: no IMU"; `webapp_test`); the simulator's "Level (robot IMU)" checkbox (sent while controlling; the local simulation has no IMU) and the IMU line's `LEVEL r.. p..` correction / SLOPE BEYOND RANGE |
| 2026-10-25 | 5 (part) | - | the user on a glass board held in hands: the body follows the tilt ("a bit slow but OK"). 00061: at 52-63 s the pose crept 0 -> 5 deg pitch while the measured pitch stayed at -0.88 deg (the board turned back with the body - LEVEL off at 63.6 s moved the pose 5 deg in 0.15 s, the IMU 0.05) |
| 2026-10-25 | 1b | this commit | the response check in `BodyLevel` (above): no creep when the body does not answer, the move taken back, `noResponse` in robotState / the web app ("level: body not answering") / the simulator's IMU line; tests: the floor turning with the body (correction <= 3.5 deg, back to ~0), real slopes 1.2-18 deg never stopped |
| 2026-10-25 | stage 2 | d54fa65 + this commit | the planner's `setFloorSlope` (above); `BodyLevel` slope estimate -> `GaitDriver` -> the planner; robotState `levelling.slopeRoll / slopePitch`; tests: the estimate levelled or not (test_body_level), the driver passes it on (the margin back up with LEVEL off) |
| 2026-10-25 | 1c | this commit | 00066 (the user, a board tilted by hand): "it tries to adjust and comes back, as if it jumps" - the response check (1b) fired every ~0.6 s and took the correction back (the replay of the recorded IMU through BodyLevel shows it). Removed with `noResponse`; the test model gets the robot's lag (servos 0.15 s, the IMU 5 ticks - its peaks ~0.2 s after the command's) and a hand-tilted board (-15 / +12 / 0 deg, held): levelled in each hold, the command never steps back (the old regulator: "jumped back") |
