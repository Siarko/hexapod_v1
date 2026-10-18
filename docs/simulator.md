# Simulator (`sim/`)

Java 17+, Processing 4.5.7 (JOGL 2.6 with natives from Maven Central), Maven. Run: `mvn compile exec:java`,
or open `sim/pom.xml` in IntelliJ and use the shared `Main` run configuration (`sim/.run/`).

## Packages

| Package | Role |
|---|---|
| `pl.siarko.robot` | **portable core**: `RobotGeometry`, `LegMount`, `LegKinematics`, `JointAngles`, `BodyPose`, `Frames` |
| `pl.siarko.robot.gait` | `GaitPlanner`, `SupportPolygon`, `LegClearance` - see `gait.md` |
| `pl.siarko.di` | own small DI container (`ObjectManager`, `@AutoDependency`); errors -> `DependencyInjectionException` |
| `pl.siarko.sketch` | Processing app: `Hex` (PApplet), `Config` (app settings + leg colours) |
| `sketch.kinematics` | `HexModel`, old `IK`/`FK` (delegate to `LegKinematics`), `LegMovementAreaResolver` |
| `sketch.kinematics.gait` | `IGait` implementations: `FreeGait` (default), `ManualControlGait`, unfinished `TripodGait`/`QuadGait` |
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
Left stick: body velocity. Right stick X: yaw rate. Right stick Y: body height. On-screen joysticks work
without a gamepad. Gamepad needs the `input` group (`/dev/input/event*`).

## Tests
`mvn test` - 73 tests: kinematics, frames, geometry, DI, STL validation, gait scenarios and a randomized
driving test (10 x 60 s) asserting all gait invariants every tick and < 5 % blocked time.

## Dev tooling notes

- **Screenshot check of rendering changes** (Hyprland): run the app, find the window with
  `hyprctl clients -j`, capture with `grim -g "x,y wxh"`. For motion without a joystick, temporarily force
  `hexModel.setMoveDirection(...)` in `Hex.draw()` (never commit it). Rendering was verified pixel-identical
  after the mm refactor this way.
- **Gait diagnostics**: small throwaway Java mains against `target/classes` (scenario speed, random stress,
  explaining blocks via `describeLegs()`/`describeBlock()`) were the main tuning tool.
- Maven is not on PATH: `/usr/share/idea/plugins/maven-plugin/lib/maven3/bin/mvn`.

## Environment gotchas (history)
- Old run configs pointed `java.library.path` at `D:\...` - jinput natives are now extracted at runtime
  by `JInputNatives`.
- Microsoft OpenJDK 11 (`~/.jdks/ms-11...`) lacks the `SUNWprivate_1.1` symbol in `libjawt.so` that old
  JOGL needed; irrelevant since Processing 4 / JOGL 2.6, but use a regular OpenJDK.
- XStream bumped to 1.4.21 (security fixes).
- `DebugOverlay` OOM from the old TODO was already fixed by caching the buffer (measured: no growth over
  46k frames); remaining leak when disabled fixed.

## Legacy / leftovers
- `TripodGait` only moves the first leg (`break`), `MovementService.advance()` returns the current target,
  `QuadGait` empty - superseded by `FreeGait`.
- Unused classes outside uiLib: `Oscilator`, `Cone2D`, `StartPositionNotSet`, `ITargetUpdated`.
- `Element.clone()` always failed (not `Cloneable`), now throws explicitly; `@AutoCollectionPopulate` unimplemented.
