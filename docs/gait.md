# Free gait

`sim/src/main/java/pl/siarko/robot/gait/GaitPlanner.java` - portable (no Processing, no allocations in
`tick`). Ported 1:1 to C++ in `firmware/src/gait/` - bit-identical, checked by replaying traces recorded
from Java (see `docs/firmware.md`, "Gait planner port"); change both together and regenerate the trace.
`sketch/kinematics/gait/FreeGait.java` is the thin simulator adapter (sticks -> `StickCommand` -> velocities and tilt,
real-time `dt`, rendering of the floor overlay). `robot/gait/StickCommand` (C++ `gait/stickCommand.h`) maps the
sticks for the robot (GaitDriver) and the simulator alike: dead zone 5, speed limited as a whole (20..160 mm/s), the
height rate on its own (20 mm/s), turning 0.6 rad/s, stick mode TILT and the dance.

Code layout (cleanup P-SPLIT, 2026-10-24; the same classes in `firmware/src/gait/`): `GaitPlanner` is the facade -
the public API, the `tick()` order, the body motion (acceleration, moving the body / its height, the tilt), the
feasibility checks and the output. Its parts: `GaitConfig` (tuning), `Reach` + `Tilt` (where a foot can go),
`NeutralPoints`, `Stability` (support polygon, margins), `SwingLegs` (footholds, swing paths, step timing),
`LiftScheduler` (six legs) / `Crawl` (four legs), `Settler`, `RaisedLegs`, `Governor` (speed governor),
`PostureMachine` (postures, transitions, the four legs mode flags). The parts with a planner reference use its state
directly (package access in Java, `friend` in C++); `Reach`, `Tilt`, `GaitConfig`, `LegClearance` don't need one.
C++ only: `gaitTypes.h` - `Phase` / `Posture` in a base class of `GaitPlanner`, so the parts can name them
(`GaitPlanner::STANDING` as before).
Deliberate Java / C++ differences (cleanup P-STRUCTDIFF; the traces prove the results bit-identical): C++ caches the
IK results (`LegKinematics::inverse`, 128 points by their exact float bits - B29); C++ also caches the
trig of `BodyPose` / `LegMount` (`toWorldTrig`) and reuses the IK of the reach check for the clearance segment ends
(`candidateEnd`, `LegClearance::segmentEndAt`) - speed on the ESP32; Java only has the simulator's views
(`describe*`, `getSwingTarget`, `getNeighbourDistance`, `getSupportPolygon`, `getLegClearance`) and a 4-argument
`tick`. `GaitMath::minf` / `maxf` are Java's `Math.min` / `max` exactly (NaN, -0).

Units: mm, mm/s, radians, rad/s, seconds.

## Idea

A *free gait* (literature since McGhee & Frank, 1960s-70s): no fixed tripod/wave pattern.
The user only gives a body velocity `(vx, vy)`, yaw rate `w` and height rate `vz`; the planner decides
which leg steps when and where.

**Key shift: move the body, not the legs.** Feet on the ground (stance) are fixed in the world frame.
Moving the body by `v*dt` makes every stance foot move by `-(v + w x r)*dt` in the body frame; IK turns
that into joint angles. That *is* walking. The only real decisions are when to lift which leg and where
to put it down.

## One tick

0. **Acceleration limits** (`accelerate`): the body velocity follows the command with at most 200 mm/s^2
   (vector), 2 rad/s^2 (yaw), 40 mm/s^2 (height) - smooth starts and stops. Commands count only in
   STANDING.
1. **Height** (`moveHeight`): change body height by `vz*dt`, bisection-limited by feasibility.
2. **Body motion** (`moveBody`): move by the command; if infeasible, bisection finds the largest
   feasible fraction (`speedScale`, 0..1). The body slows down instead of breaking a constraint.
3. **Swings** (`SwingLegs.advance`): legs in the air progress; land at progress 1.
4. **Lift-off** (`liftLegs`, only while a motion is commanded): stance legs sorted by urgency
   (time until they run out of room); the most urgent are lifted first if allowed.
   **Settling** (`Settler.settle`, after `settleDelay` = 1 s without a motion command; height changes
   don't count as motion): feet further than `settleTolerance` (6 mm) from their neutral points step back
   there, furthest first, with the same rules (no neighbour in the air, stable without the leg, foothold
   clear). Slower, lower steps (0.5 s, 10 mm). The body stays where it is.
5. **Output**: foot positions in each leg's frame (`getFootInLegFrame`) -> IK.

### Feasibility (`isFeasible`) - checked for every candidate body pose
- every stance foot reachable (IK + servo limits, planned **1 deg inside** the hard limits, and at least
  `minFootRadius` from the coxa axis - see "Body height" below), the knee bent at least `minStanceKnee`
  (8 deg) - or at least not straighter than now,
- landing point of every swing leg still reachable (height changes move it in the body frame),
- neighbouring legs keep `legClearance` (25 mm) - or at least don't get closer if already closer,
- stability margin does not drop below `minStabilityMargin / 2` - or at least doesn't get worse.

### Lift-off conditions
- urgency (`timeToLimit`) below `liftAheadTime`,
- at least 3 other feet stay on the ground, no neighbour (i-1, i+1) in the air,
- no neighbour is waiting for its turn: legs are tried most urgent first, and one that can't go because
  a neighbour is in the air reserves its turn - its other neighbour (less urgent) stays down. Without it,
  when a whole step takes less than `liftAheadTime` (>= ~120 mm/s), a leg was due again right after
  landing and one tripod stepped on the spot while the other waited forever.
- remaining support polygon keeps the centre of mass `minStabilityMargin` inside - now and where the
  body will be when the leg lands,
- a clear foothold exists.

**Urgency** is computed by simulating the body ahead (along an arc when turning) in 0.1 s steps (`URGENCY_STEP`) up to 1.5 s, then
refining with bisection. A leg is "out of room" when it is out of reach, closer than `legClearance` to a
neighbour (neighbours move too - differently when rotating), further than `comfortRadius` from its
neutral point, or its knee straighter than `minStanceKnee`.

### Foothold (`chooseFoothold`)
From the leg's **neutral point** (middle of the reachable distance along the coxa centre direction, on the
ground, cached per body height) go against the direction the foot will travel during stance, by
`footholdFraction` (0.8) of the reach in that direction (the knee bent at least `minStanceKnee` there),
capped at `maxStepOffset` (35 mm) - or, **stroke centring** (2026-10-19), as far as the foot was behind the
neutral point at lift-off, at most `maxCenteredStepOffset` (55 mm). Must be clear of both neighbours now and
where they will be at landing; the step is shortened in 20 % steps until it is.

Why centring and the knee limit (user, in the simulator at full speed and step height: "the legs facing
forward make small steps, the rear ones much longer and almost straighten"): at 160 mm/s every leg is
urgent, the body drags the feet 50-64 mm behind their neutral points, but they were put down at most 35 mm
ahead - the whole stroke sat behind the neutral point. Moving a foot backwards pulls a front leg in (knee
bends, looks short) and pushes a rear leg out: the rear legs, last in line to step, ended every stroke at
the edge of their reach (knee 1-3 deg). Now +48/-48 mm, the rear knees stay >= 8 deg, ~6 % faster
(160 mm/s straight, 50 mm: 2212 instead of 2092 mm in 12 s). Slow walking is unchanged. Each can be
switched off (`maxCenteredStepOffset = 0`, `minStanceKnee = 0` - bit-identical to before, checked with
the old traces).

### Swing path (`SwingLegs.position`)
Interpolated in the leg's **polar coordinates** (coxa angle + distance), smoothstep in time, lift of
`stepHeight` (15 mm, set from the remote) shaped t(1-t)(2-t) (`LIFT_SHAPE`): smooth like the old parabola but
up ~30 % faster after lift-off, highest at 42 % of the swing, a gentler landing - the feet caught on a soft
blanket (user, 2026-10-19; a sharp "up, across, down" path would look odd). The reachable area is an annular sector around the coxa: a straight line can
cut through its inner hole, an arc can't. Where even the arc leaves the reachable area (close to the body)
the foot follows **joint-space interpolation** (servo limits are a box in joint space, so linear
interpolation between two valid poses is always valid), as close to the desired point as reachable. The
lift is reduced where the servos don't allow it.

If a neighbour moves into the path (command changed mid-swing) the swing waits; after 3 ticks it replans
from the current position - without predicting the neighbours' motion (they are stuck too: the body waits
for this leg; with the prediction every foothold failed and the two legs waited for each other forever).

### Joint speed limit (2026-10-19)
The servos (Power HD 1810MG: 0.13 s / 60 deg at 6 V without load = 460 deg/s, 3.9 kg cm) could not follow the
plans: with the fixed 0.3 s swing the joints had to turn at 450 deg/s (default 15 mm steps, 80 mm/s) up to
700-1000 deg/s (30-40 mm steps, 160 mm/s) - the servos lagged and the steps came out lower than planned.
`maxJointSpeed` (300 deg/s, ~65 % of the no-load speed) now limits:
- **swings**: each takes as long as its joint moves need (`SwingLegs.timeFor`, 3 IK calls: the joint change of
  the whole move x 1.5 - peak of smoothstep - and of the lift alone x 5.2 - peak of the lift shape right
  after lift-off), at least `swingDuration` / `settleSwingDuration`;
- **the body**: a stance joint may not turn further than the limit x dt in one tick (`isFeasible`, so the
  body slows down by itself - moving, raising, shifting);
- **look-ahead**: a leg whose last walking step took longer looks ahead as much longer (`LiftScheduler.liftAheadFor`:
  `liftAheadTime` x last swing / `swingDuration`) - it may have to wait for a neighbour's slower swing.

Also found while doing it:
- a swing held by a neighbour whose replan finds no foothold now **puts the foot straight down** where it
  is (`putDown`: no move seen from above, no closer to the neighbour) - it could hang in the air for good;
- the planner keeps the **knee bent by 1 deg** at least: a straight leg is the edge of the geometry, not of a
  servo (the robot's tibia servo goes to -8 deg), a stance foot stopped exactly there and rounding made the
  next IK fail (a leg went undriven in a driver test).

**Off by default** (`maxJointSpeed = 0`) since the same evening: on the robot it was much slower at full
speed and stalled every few steps at ~80 mm (user) - the slower swings need a speed governor first (sweep
with the limit and the fixes in "Stalls": 244 stuck at 300 deg/s, 99 at 400). The two fixes found with it
stay. Real feedback from the servos (encoders on the next robot) or a model of them: `CLAUDE.md`.

### Speed governor (2026-10-19)
Before the body moves (`tick` -> `governor`), the command (vx, vy, yaw) is scaled to what the legs keep up
with, so the body goes slower **smoothly** instead of stopping and going - before, the planner slowed the
body down on its own in 19 % of the ticks at 160 mm/s (`speedScale` < 0.95, "braking") and turning at
110-120 mm stalled. Per leg, at its neutral point: the foot moves at u (the command at that point, turning
included); the stroke = the landing point ahead (reach x `footholdFraction`, at most the centred step
offset) + the room behind (reach, at most `comfortRadius`), both along u, the reach alone (no neighbours);
the stance (stroke / |u|) must last at least `governorK` (2) swings - the swing from the joint speed limit if
it is on (`stepTimeFor`). The minimum over the legs gives the largest command. Foot speeds grow linearly with
the command, so the limit is found once per command direction (vx, vy, yaw x 100 mm) and body height
(~200 IK calls, cached; recomputed at most every 5 ticks while the direction changes by > 3 deg or the
height by > 2 mm) - **one leg per tick** (all six at once took ~10 ms on the ESP32: the black box showed
ticks of 21-31 ms when steering, 2026-10-19); the old limit applies until the new one is complete (120 ms). `getGovernorScale()`: its share in the last tick (`robotState.governor`, black box,
web app "limited to ~N mm/s", simulator "gov N %").

Sweep (robot limits, 20-120 mm; stuck / mean speed / braking):

| | stuck | 80 mm/s | 160 mm/s |
|---|---|---|---|
| no governor | 30 | 0.97 / 3 % | 0.82 / 19 % |
| k = 1.0 / 1.3 / 1.6 | 32 / 20 / 1 | | 0.81 / 0.78 / 0.71 |
| **k = 2.0** | **0** | 0.93 / 2 % | 0.60 / 4 % |
| k = 2.0 + joint speed limit 400 deg/s | 0 (was 245) | 0.81 / 1 % | 0.43 / 1 % |
| k = 2.0 + 300 deg/s | 12 (was 597) | 0.65 | 0.33 |

The mean speed at 160 mm/s drops from 0.82 to 0.60 of the command: the loss is at 20-40 and 100-120 mm (per
height at 160 mm/s straight: 20 mm 0.67 -> 0.52, 120 mm 0.92 -> 0.49; 50-90 mm unchanged), where the
straight walk got through with stops but turning stalled. The model is crude: at 90-100 mm the planner
still brakes in 8-17 % of the ticks (neighbours and stability, not modelled) while the governor sees
room. A feedback on the braking (shrink the command while the planner brakes, grow back slowly) was
tried and dropped: on top of k = 2 it slowed the body below 15 % and made more stuck cases (31-33), alone
it could not prevent the stalls (they need a low speed before, not braking after). `setGovernorK(0)` =
bit-identical to before. Test: `test_the_governor_keeps_full_speed_smooth_and_moving` (native).

### Body tilt (2026-10-19 standing, 2026-10-20 walking)
`setBodyTilt(roll, pitch)`: the body tilts about its centre (`BodyPose.roll` about the forward axis, > 0 =
the right side down; `pitch` about the sideways axis, > 0 = the front up; body -> world = roll, pitch, yaw -
`Frames`). Towards the target at 45 deg/s, each step as far as `isFeasible` allows; roll and pitch together
at most `maxTilt` = 20 deg (user). Driven by stick mode TILT (`controlUpdate.tilt`,
`GaitDriver::tiltFromCommand`): the right stick tilts, the left one walks and turns (user: either tilt or
height / crab, never both).

**The level body frame** (stage 2, 2026-10-20): the planner plans in `Frames` "level" - the body's position,
height and yaw without its tilt, the floor at z = -height. Neutral points, footholds, swing paths (the lift
stays vertical to the floor), the governor, `footBody` / `swingTarget` are all there, unchanged. The tilt
comes in only where a real leg is concerned: the reach (`Reach.inLeg` takes level leg frame points and
converts them, `levelLegToLeg`), the clearance between neighbours (legs hit each other in the body frame)
and the output (`footLeg`). `Tilt` keeps the cosines / sines (`poseTilt`, `candidateTilt`); every `Reach` query
takes the tilt it is for - the candidate's inside `isFeasible`, the body's elsewhere. A level body takes the old
arithmetic.
- **The tilt has priority** (user): `tilt()` runs first every tick while STANDING, walking takes the reach
  that is left. Lying down / standing up level the body first (step 0 waits for it).
- Beyond the reach the body slides along its edge: the furthest feasible tilt on the ray from level to the
  candidate (6 bisection steps), at most a step from the current tilt and only as far as feasible on the way.
- **Levelling is checked** too (stage 1 trusted it - nothing could have moved): the feet may have stepped
  while tilted. A stance leg that blocks it (`tiltBlockingLeg`, the leg `feasibility` names) steps
  to its neutral point - a settling step standing still, the most urgent leg walking. Without that the robot
  could stay 2 deg tilted forever before lying down (random test).
- A tilt step turns the body under a swing foot (it stays put in the level frame): the foot and its swing
  start (the joint space fallback of `SwingLegs.position`) must stay reachable.
- The neutral points (the middle of the reach on the floor - further out on the low side) and the governor's
  limit follow the tilt, recomputed per degree; a ray with no reachable floor while tilted falls back to the
  level point. Standing with the stick tilting the body the feet don't settle (they'd shuffle).
- The centre of mass is taken at the body centre, which the tilt does not move (it rotates about it).
- **On a slope** (`setFloorSlope`, 2026-10-25 - the firmware feeds it the floor's slope measured with the IMU,
  `docs/levelling-plan.md` stage 2): gravity puts the centre of mass downhill of the body centre by height x tan(slope)
  along the floor (14 mm at 80 mm on 10 deg) - whether the body is levelled or not. Every stability check takes that
  point (`centreOfMass`: the margin, `isStableWithout` now and at the landing, `isFeasible`'s margin floor, the four
  legs' `swayNeed` and the crawl's triangle). 0 = a level floor, bit-identical to before. Test: random driving on
  slopes ramping up to 12 deg (six legs levelled or not, four legs) keeps it inside - with the old checks it fell out
  (-3 mm); blocked 2 % of the moving time. Not done: shifting the body uphill to win the margin back.

Sweep (`TILT=`, `TILT_AXIS=`; robot limits, 2026-10-20; stuck cases of 6400 / mean speed at 80 mm/s):

| tilt | 20-90 mm | 20-120 mm |
|---|---|---|
| 0 | 0, 0.95 | 0 |
| roll 10 | 10, 0.83 | 867 (110-120 mm: no reach left) |
| pitch 10 | 16, 0.87 | 799 |
| roll 20 | 687 (80-90 mm), 0.48 | 2607 |
| pitch 20 | 21, 0.58 | 1930 |

Up to 90 mm 10 deg costs speed only (shorter strokes); high up the tilt eats the reach the steps need and
with the tilt's priority the robot stands. ESP32: worst tick 10.8 ms walking tilted (`docs/firmware.md`).

### Body height
`maxBodyHeight` (120 mm since 2026-10-19, user; was 110) caps the height when walking (`vz`) and `standUp`.
The robot could go up to ~130 mm (legs almost straight down), but up there only 2-4 cm of reach are left
for stepping and the planner stalls when turning (sweep `HMAX=120`, robot limits, now: 28 of the 352 cases
per speed / turn cell stuck at 120 mm, from 60 mm/s with 0.3-0.6 rad/s; straight ahead it walks; below
120 as before - the knee limit and stroke centring are not the cause, without them 34-38).

`minFootRadius` (coxa + 20 = 47 mm from the coxa axis, top view): above ~65 mm the servos can put a foot
under the coxa, even behind its axis. There the coxa angle swings wildly for a small foot move, the knee
of a tucked leg points at a neighbour (stalls at 70-100 mm), and the reach along a ray split into two
parts around 60-70 mm (an inner island near the axis), so the neutral points (middle of the reach) jumped
by ~20 mm with the height. 47 mm still lets the tibia lean inwards - walking on the tips stays.

### Body shift
If the most urgent leg can only be lifted after the centre of mass moves, the body shifts towards the
centroid of the remaining feet (20 mm/s, within feasibility) - what animals do before lifting a leg.

## Postures: resting on the floor, standing up, lying down
`resetResting()`, `standUp(height)`, `lieDown()`, `getPosture()`: RESTING / STANDING_UP / STANDING /
LYING_DOWN. **Rest pose**: body at `restHeight` (coxa plane on the belly, 20 mm - robot property), legs
straight out sideways (leg frame X, parallel to each other) at the middle of their reach for `restHeight`,
and the body `restFootLift` (2 mm) lower: the feet hang just above the floor, the belly carries the body.

**Rule: never rely on the feet sliding.** The first version raised the body 30 mm in one go on feet
splayed ~135 mm out - fine in the planner (the feet stay put), but on the robot the loaded servos bend and
the feet dragged; with rubber feet the robot would get stuck. Now:
- **stages** of ~20 mm (2-4): every foot steps to the stage's foothold, then the body moves to the stage
  height on the planted feet. Standing up 20 -> 50 mm (user's sequence): feet pulled in (in the air) and
  put down, body up half way, feet step to the walking footholds, body up the rest.
- **stage foothold** = reachable over the whole stage: the middle of the reach common to the stage's start
  and end height, but at most `TRANSITION_RADIUS` (115 mm) out (5 mm inside the reach) - less torque when
  the body is low, and a foothold that stays valid while the body moves.
- **loaded legs keep the walking coxa direction** (most room between front/back and middle legs). The
  sideways rest points are reached only unloaded (user's idea): standing up starts while still lying on
  the belly - the hovering feet are pulled in and turned before they touch the floor; lying down spreads
  them out only after the belly is down.
- standing up uses the walking neutral point of the final height as a stage foothold when it is valid
  for that stage (usually the last one) - no correcting step at the end; otherwise a final settle step.
- no tiny steps: a foot within `settleTolerance` (6 mm) of its target doesn't step (also when standing
  still); stage footholds keep `TRANSITION_MARGIN` (8 mm) inside the reach, so such a foot stays reachable.
- if a leg's reach stops the body inside a stage, the feet step to the neutral points of where the body is
  and the stage continues; a stepping step making no progress for 3 s goes on anyway (safety net - no
  test case needs it).

Bugs fixed on the way (2026-10-18): lying down after raising the body with the stick stopped at ~65 mm and
kept stepping (stage footholds at a fraction of the reach put the feet under the body when it was high,
the knees came close to the neighbours, lowering was blocked, the retry chose the same footholds). And
standing up to 70 mm stopped at the last stage (the walking middle at 70 mm, ~69 mm out, wasn't clear).

**Faster since 2026-10-22** (user): `postureHeightSpeed` 15 -> 40 mm/s, `postureHeightAcceleration` 40 -> 150 mm/s^2
(own, the stick's height change keeps `maxHeightAcceleration`), posture steps `postureSwingDuration` 0.3 s (as
walking; idle settling keeps 0.5 s): 20 -> 50 mm 6.3 -> 3.7 s, -> 80 mm 8.8 -> 4.9 s, lying down from 80 mm
8.7 -> 4.8 s; most of the time had been the body speeding up and slowing down in each stage. Before that:
Measured with the robot's calibration (C++): standing up 20 -> 50 mm 6.3 s - corner legs turn 45 deg and
pull in while still on the belly, then every loaded step is 8-16 mm, 2 per foot; lying down 6.7 s,
2 loaded steps per foot (6-14 mm) + spreading out on the belly. Robot calibration (C++, native test `test_postures_with_the_real_calibration_at_every_height`):
stand up to 30..80 mm and lie down from up to +60 mm higher - none stuck. Tests: `restsAndStandsUpSmoothly` (2-4 steps per foot),
`standsUpToAnyHeight`, `liesDownFromAnyHeight`, `changingTheMindHalfWay`, `randomPostureChangesWhileDriving`
(all invariants every tick incl. "stance feet never move"). Simulator: key **R** toggles.

## Quadruped mode (2026-10-22, Java + C++)
User's idea: the two front legs up and forward (free for other things later - waving, reaching onto an obstacle),
walking on the other four, one leg in the air at a time. `setQuadruped(true / false)`, `isQuadruped()`; the six
legs behaviour is untouched (traces bit-identical) - everything below runs only while a leg is `RAISED`.
- **Phase `RAISED`**: a leg out of the gait. It is no one's neighbour (the neighbours of a leg are the next
  non-raised legs around the body - `next` / `previous`), not in the support polygon, the clearance checks, the
  governor or `isFeasible`. Its joints hold the raised pose (`raisedCoxaTurn` 20 deg towards the front,
  `raisedFemur` 45 deg up, `raisedTibia` 40 deg bend - clamped to the servo travel), the body tilt turns them with it.
  Raising (`raiseDuration` 1.2 s): the foot straight up `raiseLift` (20 mm, as high as reachable), then the joints
  turn to the raised pose; lowering is the same path back, down onto a foothold.
- **Postures** `RAISING_LEGS`: (0) body stopped and level, within `quadMinHeight`..`quadMaxHeight` (40..75 mm; the
  height command stays limited to it on four legs), (1) the quadruped neutral points, every foot steps there,
  (2) the front legs go up one after the other, each once the rest keep the centre of mass inside (body shifted
  before if not). `LOWERING_LEGS`: (1) the raised legs down one after the other onto their six legs neutral
  points (waiting while a neighbour is in the way), (2) every foot to the six legs points. `lieDown()` in the
  mode puts the legs down first. Commands are ignored meanwhile, like in the other transitions. 80 mm: up 4.5 s,
  down 4.0 s.
- **Quadruped neutral points**: the middle legs turned `quadMiddleTurn` (30 deg) towards the front, the rear ones
  `quadRearTurn` (40 deg - nearly straight out), then all four moved together so that their centre is under the
  centre of mass (as far as reachable). With 20 deg for the rear legs the stance was long, the centring put the
  middle feet at the front of their reach and only forwards / sideways worked; sweep (every 45 deg, 40 mm/s,
  middle 10-30, rear 20-40, 60-75 mm): 30 / 40 and 20 / 30 walk every way, 30 / 40 from 40 to 100 mm.
- **Settling with body shifts** (`Settler.settleShifting`, also for the six legs step into the quadruped stance): one leg at
  a time, the body shifts before a leg that can't be lifted otherwise, the feet are judged against their neutral
  points moved by those shifts (`bodyShift`), and the body moves back at the end. Judging them against the mean
  offset of the feet instead swallowed the centring move and left the stance lopsided.
- **The crawl** (`Crawl`, 2026-10-24 - a periodic crawl, not reactive: user "the four legs gait need not be reactive";
  `docs/quadruped-plan.md` has why and the measurements). Standing on four legs (`Crawl.isActive`) the crawl moves the
  body and the legs, standing still too; step after step:
  - **shift** with all four feet down for `quadShiftTime` (0.3 s): the body to the nominal pose advanced by the
    command's share of a step (`quadShiftTime + swingDuration`), projected into the other three feet's triangle shrunk
    by the stability margin (+ `quadSwayExtra` 0 + 0.5 mm aim) - as little sway as the step needs; the step's leg may
    be dragged past its comfort radius meanwhile (`isFeasibleLifting`), its reach still counts;
  - **swing**: the leg lifts when the centre of mass is inside with the margin; the body holds still meanwhile.
  - **footholds**: the neutral point two steps' worth of the foot's own motion ahead (the translation and the turn,
    `footVelocity` at the neutral point), so four shifts later - its next lift - it is two steps behind.
  - **the command's share** (`speedScale`): the largest that keeps every stance foot within `quadStride` (25 mm) of
    its neutral point until its own next step (and the landing point too) - a turn or a reversal slows the body until
    the steps have re-centred the feet, no foot is ever dragged out of reach.
  - **order**: hind A, fore A, hind B, fore B along the motion (the old crawl's; within 22.5 deg of a diagonal the fore
    leg on the other side; turning in place around the body against the turn), rotated to start with the leg furthest
    behind; set when walking starts and when the command turns > 45 deg, otherwise the cycle goes on (restarting it
    every cycle made a leg step twice in a row - turning in place halved). A leg whose triangle can't be reached is
    passed over (it takes the next slot).
  - **the nominal pose**: the advance without the sway - footholds, foot offsets and the share are judged against it,
    standing still the feet step back to their neutral points (after `settleDelay`, not while the stick tilts the
    body) and then the body returns to it; judged against the swaying body, every sway moved every offset and the feet
    were never "in place".
  - **envelope** (the harness `sim/tools/quadsweep.py`, simulator limits): height 40-75 mm (`quadMaxHeight` 100 -> 75:
    jams from 90 up, at 80 tilted 5 deg), the tilt while walking at most `quadWalkTilt` 5 deg as a whole (the stick's
    tilt scaled down; standing / dancing the full 20); then zero jams in 1710 grid cases (16 directions x 3 speeds x 7
    turn rates + turning in place, 40-75 mm, tilted up to 20 deg on the stick), the feet always settle; random stick
    sequences only pause for ~3 s when the direction changes every 1-2 s (the feet are re-placed). Straight 18-19 mm/s
    every way, turning in place 0.13 rad/s (stride-limited: 25 mm). The six legs gait is untouched (`tools/trace_gate.py`).
  The simulator draws the step's leg's triangle (`getCrawlNext`, dashed light blue).
  **Stability on the robot (2026-10-26, stage A of `docs/quadruped-plan.md` "Rocking")**: the robot tipped 5-8 deg
  towards the lifted leg's corner at every step (00072, `tools/blackbox.py summary` "four legs" block - the IMU's tilt
  per swing). Now: `quadLiftDelay` 0.15 s - after a shift the body holds still before the lift (the real body is
  ~0.1-0.15 s behind the commands); `quadStabilityMargin` 5 -> 10 mm (minStabilityMargin 10 elsewhere); LEVEL holds
  its correction and slope while a leg is in the air on four legs and 0.2 s after (`BodyLevel` `hold`).
  `legMassShare` (one leg's share of the robot's mass; the raised legs' centre of mass, the stance centred under it)
  exists but is 0: the weights say ~0.11 = 28 mm forward and the crawl jams with the stance moved that far - to
  calibrate from the IMU. Walking on four is slower meanwhile (13.9-16 mm/s in the tests); stage B is to speed it up.
  Before (2026-10-22..24): a reactive crawl (the body walked continuously, a leg lifted when due, a shift for the next
  leg in a fixed order) - it jammed in 364 of 1710 grid cases and the feet did not settle in 651 (B28): the leading
  legs stepped on the spot while the trailing ones, out of room, could not be lifted.

- **Dance** (user 2026-10-22, "a bit like crab rave", variant: automatic moves + the remote's tilt leaning them):
  `Dance` (Java `pl.siarko.robot.gait.Dance`, C++ `gait/dance.h`, fed by FreeGait / GaitDriver) drives two planner
  inputs: `setRaisedOffset(leg, coxa, femur, tibia)` - the held raised legs' joints from the raised pose, followed
  at `raisedOffsetSpeed` (4 rad/s), clamped to the servo travel, back to none outside the four legs stance (the
  legs go down only from the plain pose); `setHeightBob(dz)` - the body height around its base, followed at
  `heightBobSpeed` (100 mm/s) through `moveHeight` (feasibility checked), only standing still; the neutral points
  stay those of the base height (`pose.z - heightBob`) so the feet don't step to the beat. The moves per beat
  (tempo 60-160 bpm): the claws wave up and down +-15 deg around the raised pose one after the other (one wave per
  two beats; the robot's front femurs reach ~58 deg up, the raised pose is 45), the knees snap +-12 deg on every
  beat, both coxas sway +-10 deg with the wave, the body dips 8 mm on every beat; leaning (roll) raises the claw on
  the lowered side up to 15 deg more. Dancing is on the spot: no walking, the right stick always tilts. Traces:
  rows `N,bpm` (Dance.tick) and `S` (stop) - the C++ dance is bit-identical too.

**State (2026-10-22)**: raising / lowering, standing, lying down from the mode, walking every way: 21-37 mm/s at
40 mm/s commanded, 40-100 mm high (backwards fastest: the middle legs have room that way), turning in place
0.09 rad/s at 0.4. The real centre of mass with the front legs up (their mass ahead of the body) is not modelled
yet. Tests: `raisesTheFrontLegsAndPutsThemDownAgain`, `walksEveryWayOnFourLegs` (8 directions x 40 / 80 / 100 mm),
`turnsOnFourLegs`, `randomDrivingOnFourLegsKeepsAllInvariants` (stance feet never slide, centre of mass inside, one
leg in the air), `liesDownFromFourLegs`.

## Tuning (defaults)

`GaitConfig` (Java `robot/gait/GaitConfig.java`, C++ `gait/gaitConfig.h`; `planner.getConfig()`): public fields, read
every tick - change them between ticks (`governorK` through `setGovernorK`, it drops the governor's cached limit).

| Parameter | Value | Notes |
|---|---|---|
| `swingDuration` | 0.3 s | |
| `stepHeight` | 15 mm | web slider 10..40; reduced where the servos don't allow it. `maxStepHeight()`: what they allow at the neutral points - with the robot's calibration 32 mm at 30 mm body height, **21 at 50**, 27 at 70, 43 at 90, 53 at 110 |
| `liftAheadTime` | 0.8 s | must be well over 2x swing: a leg may wait a neighbour's whole swing first. 0.45 s gave 67 % speed sideways, 36 % on curves; ~2.5x swing gives full speed everywhere |
| `footholdFraction` | 0.8 | |
| `maxStepOffset` | 35 mm | |
| `maxCenteredStepOffset` | 55 mm | stroke centring; 0 = off |
| `governorK` | 2.0 | speed governor: stance >= k swings; 0 = off |
| `minStanceKnee` | 8 deg | 0 = only the 1 deg geometric limit; 10-15 deg stalled at 100-110 mm (6-16 stuck of 6400) |
| `comfortRadius` | 60 mm | |
| `minStabilityMargin` | 10 mm | body never goes below half of it |
| `legClearance` | 25 mm | legs ~20 mm wide, centre lines |
| `minFootRadius` | 47 mm | coxa + 20 mm; feet never under the coxa |
| `maxJointSpeed` | 0 (off) | servos: 460 deg/s at 6 V without load; 300 tried - stalls without a speed governor |
| `STANCE_OFFSET_MARGIN` | 10 mm | stance feet at most comfortRadius + this from neutral, the body waits |
| `maxBodyHeight` | 120 mm | walking / standing up; physically ~130; turning stalls at 120 (see Body height) |
| `settleDelay` | 1 s | idle time before the feet return to the neutral points |
| `settleSwingDuration` / `settleStepHeight` | 0.5 s / 10 mm | settling and posture steps; their lift is `stepHeight` - 5 mm, at least 10 |
| `settleTolerance` | 6 mm | 8 mm while the body goes up or down; smaller steps are not worth it |
| `maxAcceleration` / yaw / height | 200 mm/s^2, 2 rad/s^2, 40 mm/s^2 | |
| `postureHeightSpeed` / acceleration / `postureSwingDuration` | 40 mm/s, 150 mm/s^2, 0.3 s | lying down / standing up / the four legs transitions |
| `restHeight` / `restFootLift` | 20 mm / 2 mm | firmware: `Board::BODY_REST_HEIGHT` in `hardware/boardConfig.h` (to measure) |
| servo planning margin | 1 deg | |
| sim: body height | 80 mm | `FreeGait`, like the robot's `BODY_STAND_HEIGHT` |
| sim: max speed / yaw / height rate | 40 mm/s, 0.6 rad/s, 20 mm/s | `FreeGait` |

### Where the defaults came from
History moved out of the planner's comments (cleanup P-COMMENTS, 2026-10-23); the code keeps the rule and its reason.
- 2026-10-19: `STANCE_OFFSET_MARGIN` - the robot stalled every few steps at 160 mm/s, 80 mm (user). Stroke centring
  (`maxCenteredStepOffset`) added; 0 = the earlier behaviour. `governorK` 2.0 from a 20-120 mm sweep. `maxTilt`
  20 deg - the user's starting value. `maxBodyHeight` 110 -> 120 mm (user). `maxJointSpeed` off: 300 deg/s stalled
  the robot every few steps at ~80 mm and made it much slower (user); the governor does the slowing down since. The
  tilt search: a step towards a tilt beyond the reach found nothing feasible and the body stuck (user).
- 2026-10-20: the tilt has priority over walking (user); standing tilted the feet stay put instead of settling.
- 2026-10-22: faster standing up / lying down (user): 15 mm/s, 40 mm/s^2, 0.5 s steps took 6.3 s to 50 mm and 8.8 s
  to 80 mm; now 3.7 / 4.9 s. Quadruped mode (user's idea); `quadStabilityMargin` 10 -> 5 mm - 10 made the body
  step back before every middle leg ("I want to see what happens", user). The quadruped height range from a sweep
  every 45 deg at 40 mm/s. The body stops instead of running past the next leg's triangle during a swing (user: "a
  strange little step back after every second step").

## Emergent patterns
Straight: diagonal pairs (1+4, 0+2, 3+5). Turning in place: two legs at a time. Curves: wave (one leg).

## Why each rule exists (failure history)

Found with scenario tests and a randomized driving stress test (200 runs x 60 s, random commands held
0.5-2 s, checking every tick: no stance foot slides, all joints within servo limits, >= 3 feet down,
CoM inside the support polygon, no leg collision).

| Problem | Fix |
|---|---|
| Legs collided (sideways, diagonal back, turning) | top-view leg segments + `legClearance` in feasibility, urgency and foothold |
| Swing foot unreachable mid-air when lifted at the edge of reach | lift clamped to what the servos allow per tick |
| Straight swing path cut through the hole around the coxa | polar interpolation, joint-space fallback near the body |
| Landing point out of reach after a height change mid-swing | swing landing points part of feasibility |
| Failures exactly at a servo limit (float rounding through frame conversions) | plan 1 deg inside the limits |
| Collisions / CoM outside after the command changed mid-swing (predictions wrong) | clearance and stability enforced from the *current* state on every body move; swing waits, then replans |
| Body blocked with no urgent leg (neighbours converge while body moves) | urgency simulates the motion including neighbour clearance |
| Urgency missed short excursions out of reach at low heights (bisection assumes monotonic) | march in 0.1 s steps, then bisect |
| Swing stuck forever behind a stance neighbour | replan after 3 held ticks |
| Dead-end poses: feet spread to max reach at low heights, a leg can neither stay nor lift | step cap 35 mm + comfort radius 60 mm + body shift |
| Fast walking: one tripod re-stepping on the spot, the other never lifted | waiting legs reserve their turn |
| Swing held in the air by a stuck neighbour, both waiting forever | replan without neighbour prediction |
| High up: feet tucked under the coxa, knee towards a neighbour; neutral points jumping at 60-70 mm | `minFootRadius`, `maxBodyHeight` |
| High up with LEVEL's tilt / slope (00072 at 101 mm, 2026-10-26): a held swing replanned to a "clear" foothold whose path was blocked again at once - forever; the foot hung just above the floor, the neighbour out of room could not lift, the body stood 2.6 s | a swing replanned 3 times puts the foot straight down (`MAX_REPLANS`); the foot put down rests 0.5 s (`PUT_DOWN_REST`) - as urgent as its neighbour it won the tie and was lifted into the same path again. Harness: 4 of 100 random 60 s sequences at 90-110 mm with +-3 deg tilt / slope stalled (up to 7 s), now 0 of 600 |

Stress test after all fixes: 0 failures, blocked 1.1 % of driving time (was 9.5 %), 99 % of commanded
speed, min stability margin 10.1 mm, min neighbour distance 24.3 mm.

## Debugging
The planner's getters (phases, `getNeighbourDistance`, `getStabilityMargin`, the governor) and the black box /
telemetry in the simulator. `describeLegs()` / `describeBlock()` were deleted 2026-10-23 (cleanup D-PLANNER): no
callers, `describeBlock` a drifted copy of the feasibility check, `describeLegs` called `chooseFoothold` (changes
scratch state - a debug print could change the gait).

Cost: ~34 us per tick on a desktop JIT. On the ESP32 (2026-10-19, measured on the robot): 4.5 ms median /
6.9 ms max walking (budget 20 ms at 50 Hz, shared with the servo and display I2C). The expensive part was
the neutral points - each leg's reach along a ray, recomputed every 0.5 mm of height: `Reach.range` searches
the two edges of the reach (one interval, see "Body height") instead of scanning a 0.5 mm grid, ~20 instead
of ~200 IK calls with the same result.

## Known limitations
- CoM = geometric body centre; leg masses ignored. IMU will replace this (project CoM along gravity,
  level the body).
- Leg collision check is top view only (conservative: a leg passing above another counts as a collision).

## Stalls when walking fast and turning
Sweep: `firmware/tools/gait_sweep.cpp` (how to build in the file, ~30 s; `JOINT_SPEED=deg/s` to compare).
C++ port with the robot's calibration, constant command for 10 s after 2 s warm-up, 16 directions x heights
20..110 mm (10 mm steps) x both turn directions = 320 cases per cell; "stuck" = in some 1 s the body got less
than 10 % of the commanded distance further. Second number: mean distance per second / commanded speed.

**The metric was wrong until 2026-10-19 evening** (speed scale < 0.05 for 1 s): it missed a body pushed
forward by the walk and back by the support shift every tick (scale 0.12, no progress) - exactly what the
user saw on the robot at ~80 mm body height, full speed: it stalled every few steps. With the honest metric
the gait had 36 stuck cases (12 at 80 mm), 160 mm/s straight at 70-110 mm stalled every time.

The mechanism (160 mm/s straight, 80 mm): two neighbours (right middle + right front) could not step in
time and the body dragged them to ~95 mm from their neutral points (comfortRadius 60 only made them
urgent); there the front one could not be lifted (the rest would tip over) and the middle one found no
foothold - chooseFoothold predicted the neighbours moving at the commanded speed, but the body was waiting.
Fixes:
- **stance offset cap** (`STANCE_OFFSET_MARGIN`): a stance foot goes at most comfortRadius + 10 mm from its
  neutral point, further the body waits (`isFeasible`, "not further" - never blocks a foot already beyond);
- a leg lifted **while the body waits** chooses its foothold without predicting the neighbours.
Test: `test_full_speed_straight_at_every_height_never_stalls` (native, the robot's limits).

Now (2026-10-19 late, stroke centring + knee limit, no joint speed limit):

| speed | no turn | 0.15 rad/s | 0.3 rad/s | 0.6 rad/s |
|---|---|---|---|---|
| 40 mm/s | 0 1.00 | 0 1.00 | 0 1.00 | 0 0.97 |
| 60 mm/s | 0 0.99 | 0 0.99 | 0 0.99 | 0 0.97 |
| 80 mm/s | 0 0.98 | 0 0.97 | 0 0.97 | 0 0.96 |
| 120 mm/s | 0 0.92 | 0 0.89 | 0 0.94 | 0 0.93 |
| 160 mm/s | 0 0.85 | 2 0.84 | 0 0.86 | 0 0.88 |

2 stuck of 6400 (simulator limits: 2). With the joint speed limit on top: 99 (400 deg/s), 244 (300 deg/s) -
it stays off until a speed governor (slow the body to what the swings can sustain) exists.
