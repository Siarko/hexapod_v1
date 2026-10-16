# Hexapod

Six-legged robot: simulator/controller, firmware and PCB files.

| Directory   | Contents |
|-------------|----------|
| `sim/`      | Simulator and controller (Java 17+, Processing 4, Maven) |
| `firmware/` | Arduino sketch driving servos through a Pololu Mini Maestro |
| `hardware/` | PCB fabrication files (Gerber, NC drill) and board photos |

## Simulator

Requirements: JDK 17 or newer, Maven.

```sh
cd sim
mvn compile exec:java
```

All dependencies (including JOGL and jinput native libraries) come from
Maven Central; no extra JVM options or working directory are needed.

In IntelliJ, open `sim/pom.xml` as a project and run `pl.siarko.Main`.

### Gamepad

jinput reads `/dev/input/event*`. To use a gamepad, add yourself to the
`input` group and log in again:

```sh
sudo usermod -aG input "$USER"
```
