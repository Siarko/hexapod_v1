# Free gait

`sim/src/main/java/pl/siarko/robot/gait/GaitPlanner.java` - portable (no Processing, no allocations in
`tick`). Ported 1:1 to C++ in `firmware/src/gait/` - bit-identical, checked by replaying traces recorded
from Java (see `docs/firmware.md`, "Gait planner port"); change both together and regenerate the trace.
`sketch/kinematics/gait/FreeGait.java` is the thin simulator adapter (joystick -> velocities, real-time
`dt`, rendering of the floor overlay).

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
3. **Swings** (`advanceSwings`): legs in the air progress; land at progress 1.
4. **Lift-off** (`liftLegs`, only while a motion is commanded): stance legs sorted by urgency
   (time until they run out of room); the most urgent are lifted first if allowed.
   **Settling** (`settleLegs`, after `settleDelay` = 1 s without a motion command; height changes
   don't count as motion): feet further than `settleTolerance` (3 mm) from their neutral points step back
   there, furthest first, with the same rules (no neighbour in the air, stable without the leg, foothold
   clear). Slower, lower steps (0.5 s, 10 mm). The body stays where it is.
5. **Output**: foot positions in each leg's frame (`getFootInLegFrame`) -> IK.

### Feasibility (`isFeasible`) - checked for every candidate body pose
- every stance foot reachable (IK + servo limits, planned **1 deg inside** the hard limits),
- landing point of every swing leg still reachable (height changes move it in the body frame),
- neighbouring legs keep `legClearance` (25 mm) - or at least don't get closer if already closer,
- stability margin does not drop below `minStabilityMargin / 2` - or at least doesn't get worse.

### Lift-off conditions
- urgency (`timeToLimit`) below `liftAheadTime`,
- at least 3 other feet stay on the ground, no neighbour (i-1, i+1) in the air,
- remaining support polygon keeps the centre of mass `minStabilityMargin` inside - now and where the
  body will be when the leg lands,
- a clear foothold exists.

**Urgency** is computed by simulating the body ahead in 0.1 s steps (`URGENCY_STEP`) up to 1.5 s, then
refining with bisection. A leg is "out of room" when it is out of reach, closer than `legClearance` to a
neighbour (neighbours move too - differently when rotating), or further than `comfortRadius` from its
neutral point.

### Foothold (`chooseFoothold`)
From the leg's **neutral point** (middle of the reachable distance along the coxa centre direction, on the
ground, cached per body height) go against the direction the foot will travel during stance, by
`footholdFraction` (0.8) of the reach in that direction, capped at `maxStepOffset` (35 mm). Must be clear
of both neighbours now and where they will be at landing; the step is shortened in 20 % steps until it is.

### Swing path (`swingPosition`)
Interpolated in the leg's **polar coordinates** (coxa angle + distance), smoothstep in time, parabolic
lift of `stepHeight` (15 mm). The reachable area is an annular sector around the coxa: a straight line can
cut through its inner hole, an arc can't. Where even the arc leaves the reachable area (close to the body)
the foot follows **joint-space interpolation** (servo limits are a box in joint space, so linear
interpolation between two valid poses is always valid), as close to the desired point as reachable. The
lift is reduced where the servos don't allow it.

If a neighbour moves into the path (command changed mid-swing) the swing waits; after 3 ticks it replans
from the current position.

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
- **stages** of ~10 mm (2-4): every foot steps to the next stage's neutral point, then the body moves to
  the stage height on the planted feet. The coxa direction blends between sideways (rest) and the coxa
  centre (walking) over the stages.
- **loaded feet closer in**: transition stages put the feet at 30 % of the reach (`TRANSITION_REACH`)
  instead of the middle (less torque); only the last standing-up stage goes to the walking middle.
- **far points only unloaded** (user's idea): standing up starts while still lying on the belly - the
  hovering feet are pulled in before they touch the floor; lying down spreads the feet out to the rest
  points only after the belly is down.
- neutral points of a transition are a spec (height, coxa direction blend, reach fraction), cached.
- if a leg's reach stops the body inside a stage, the feet step to the neutral points of where the body
  is and the stage continues.

Measured (Java, simulator limits): standing up ~7.8 s, 18 steps (3 per foot); lying down from walking
~10 s, 24 steps (3 stages + spreading out). Tests: `restsAndStandsUpSmoothly` (2-4 steps per foot),
`changingTheMindHalfWay`, `randomPostureChangesWhileDriving` (10 x 60 s random driving + random stand/lie
commands, all invariants every tick incl. "stance feet never move"). Simulator: key **R** toggles.

## Tuning (defaults)

| Parameter | Value | Notes |
|---|---|---|
| `swingDuration` | 0.3 s | |
| `stepHeight` | 15 mm | reduced near the edge of reach |
| `liftAheadTime` | 0.8 s | must be well over 2x swing: a leg may wait a neighbour's whole swing first. 0.45 s gave 67 % speed sideways, 36 % on curves; ~2.5x swing gives full speed everywhere |
| `footholdFraction` | 0.8 | |
| `maxStepOffset` | 35 mm | |
| `comfortRadius` | 60 mm | |
| `minStabilityMargin` | 10 mm | body never goes below half of it |
| `legClearance` | 25 mm | legs ~20 mm wide, centre lines |
| `settleDelay` | 1 s | idle time before the feet return to the neutral points |
| `settleSwingDuration` / `settleStepHeight` | 0.5 s / 10 mm | settling steps |
| `settleTolerance` | 3 mm | 8 mm while the body goes up or down |
| `maxAcceleration` / yaw / height | 200 mm/s^2, 2 rad/s^2, 40 mm/s^2 | |
| `postureHeightSpeed` | 15 mm/s | lying down / standing up |
| `restHeight` / `restFootLift` | 20 mm / 2 mm | firmware: `BODY_REST_HEIGHT` in `hardware.h` (to measure) |
| servo planning margin | 1 deg | |
| sim: body height | 50 mm | `FreeGait` |
| sim: max speed / yaw / height rate | 40 mm/s, 0.6 rad/s, 20 mm/s | `FreeGait` |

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

Stress test after all fixes: 0 failures, blocked 1.1 % of driving time (was 9.5 %), 99 % of commanded
speed, min stability margin 10.1 mm, min neighbour distance 24.3 mm.

## Debugging
`describeLegs()` - per leg: phase, time to limit, why it can't lift (`neighbourInAir`, `unstableWithout`,
`noFoothold`). `describeBlock(dt)` - which constraint stops the body. Both allocate; not for the robot.

Cost: ~34 us per tick on a desktop JIT; rough estimate 2-3 ms on the ESP32 (budget 20 ms at 50 Hz).

## Known limitations
- Robot stops in whatever pose it is in; no return to a neutral stance when idle.
- CoM = geometric body centre; leg masses ignored. IMU will replace this (project CoM along gravity,
  level the body).
- Leg collision check is top view only (conservative: a leg passing above another counts as a collision).
- Old gaits (`TripodGait`, `QuadGait`, `MovementService`) are unfinished leftovers.

## Known limit: stalls when walking fast and turning (2026-10-18)
Measured with the C++ port and the robot's calibration (`limitsFromCalibration`): constant command for
10 s after 2 s settling, 16 directions x heights 20..90 mm x both turn directions = 256 cases; "stuck" =
body blocked (speed scale < 0.05) for over 1 s.

| speed | no turn | 0.15 rad/s | 0.3 rad/s | 0.6 rad/s |
|---|---|---|---|---|
| 40 mm/s | 0 | 0 | 0 | 0 |
| 60 mm/s | 0 | 0 | 6 | 15 |
| 80 mm/s | 0 | 2 | 30 | 33 |
| 120 mm/s | 0 | 0 | 51 | 51 |
| 160 mm/s | 4 | 8 | 8 | 72 |

Straight walking keeps up to ~160 mm/s at 50-70 mm body height (theory: stroke ~95 mm per 0.3 s stance =
~300 mm/s), at 30 mm it saturates at ~120. Above ~200 mm/s every case stalls.
The stall is a livelock, not a fall (stability margin stays large): one mechanism found - a leg lands too
close to a neighbour stuck at the edge of reach, is due again at once (urgency 0 beats the neighbour's
0.02 s) and is lifted again in the same tick; the neighbour always has a leg in the air beside it and is
never lifted. Letting a leg yield to a neighbour that has waited longer only helped a little (80 mm/s:
33 -> 22 stuck) and added a case at 40 mm/s - there are other mechanisms. Releasing the stick ends it.
To do: fix in the planner (Java and C++ together), with this sweep as the test.
