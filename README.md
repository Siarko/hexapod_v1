# Hexapod

Six-legged robot: simulator/controller, firmware and PCB files.

| Directory   | Contents |
|-------------|----------|
| `sim/`      | Simulator and controller (Java 17+, Processing 4, Maven) |
| `firmware/` | Control board firmware (ESP32, Arduino framework, PlatformIO) |
| `hardware/` | PCB fabrication files (Gerber, NC drill) and the schematic |
| `docs/`     | [Free gait](docs/gait.md), [firmware](docs/firmware.md), [simulator](docs/simulator.md) |

## Simulator

Requirements: JDK 17 or newer, Maven.

```sh
cd sim
mvn compile exec:java
```

All dependencies (including JOGL and jinput native libraries) come from
Maven Central; no extra JVM options or working directory are needed.

In IntelliJ, open `sim/pom.xml` as a project and run `pl.siarko.Main`.

Tests: `mvn test`.

### Gamepad

jinput reads `/dev/input/event*`. To use a gamepad, add yourself to the
`input` group and log in again:

```sh
sudo usermod -aG input "$USER"
```

## Firmware

Requirements: PlatformIO (`platformio-core`, `platformio-core-udev` on Arch).

```sh
cd firmware
pio run -t upload                 # build and flash
pio test -e native                # unit tests on this computer
pio run -e servo-test -t upload   # servo test firmware
```

See [docs/firmware.md](docs/firmware.md).

## License

MIT, see [LICENSE](LICENSE). The code, PCB files and 3D models are covered.
