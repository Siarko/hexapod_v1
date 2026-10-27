"""PlatformIO pre-script for the native env: U8g2's C core (src/clib - not the Arduino U8g2lib.cpp, which needs Arduino)
built for the host, so the OLED UI tests draw with the robot's own fonts into the SH1106's buffer (test/ui_test_canvas.h).
The library itself is in the env's lib_deps (downloaded, lib_ignore'd: not built whole)."""
import os

Import("env")

src = os.path.join(env.subst("$PROJECT_LIBDEPS_DIR"), env.subst("$PIOENV"), "U8g2", "src")
if not os.path.isdir(src):
    # a fresh checkout: a pre-script runs before the lib_deps are installed
    env.Execute('"$PYTHONEXE" -m platformio pkg install -e $PIOENV')
env.Append(CPPPATH=[src])
env.BuildSources(os.path.join("$BUILD_DIR", "u8g2"), os.path.join(src, "clib"))

# C as gnu11: the host's GCC defaults to C23, where bool is a keyword - QRCode's qrcode.h typedefs it for C
env.Append(CFLAGS=["-std=gnu11"])
