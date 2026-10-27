"""PlatformIO pre-script for the robot's builds: FIRMWARE_REV (git describe, "-dirty" with local changes) and
FIRMWARE_BUILT (the build's date) in a generated header, firmwareRev.h - the OLED's Info screen shows them. Written only
when it changes, so only the file that includes it is compiled again."""
import datetime
import os
import subprocess

Import("env")

out_dir = os.path.join(env.subst("$BUILD_DIR"), "generated")
os.makedirs(out_dir, exist_ok=True)
try:
    rev = subprocess.check_output(["git", "describe", "--always", "--dirty", "--abbrev=7"],
                                  cwd=env.subst("$PROJECT_DIR"), text=True, stderr=subprocess.DEVNULL).strip()
except (OSError, subprocess.CalledProcessError):
    rev = "unknown"
content = ('#define FIRMWARE_REV "%s"\n#define FIRMWARE_BUILT "%s"\n'
           % (rev, datetime.date.today().isoformat()))
path = os.path.join(out_dir, "firmwareRev.h")
if not os.path.exists(path) or open(path).read() != content:
    with open(path, "w") as f:
        f.write(content)
env.Append(CPPPATH=[out_dir])
