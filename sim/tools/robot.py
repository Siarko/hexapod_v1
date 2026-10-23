#!/usr/bin/env python3
"""The robot from the command line - the simulator's CLI (sim/src/main/java/pl/siarko/cli, docs/simulator.md
"Robot CLI"): `robot.py -h` for the commands. Compiles the simulator first when a source changed (mvn), then runs
pl.siarko.cli.RobotCli with its classpath (cached in target/cli.classpath, redone when pom.xml changes)."""
import os
import shutil
import subprocess
import sys

SIM_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CLASSES = os.path.join(SIM_DIR, "target", "classes")
CLASSPATH_FILE = os.path.join(SIM_DIR, "target", "cli.classpath")
STAMP = os.path.join(SIM_DIR, "target", "cli.compiled")
POM = os.path.join(SIM_DIR, "pom.xml")
IDEA_MVN = "/usr/share/idea/plugins/maven-plugin/lib/maven3/bin/mvn"


def mvn():
    return shutil.which("mvn") or IDEA_MVN


def newest_source():
    newest = os.path.getmtime(POM)
    for root, _, names in os.walk(os.path.join(SIM_DIR, "src", "main")):
        for n in names:
            newest = max(newest, os.path.getmtime(os.path.join(root, n)))
    return newest


def run_mvn(*args):
    result = subprocess.run([mvn(), "-q", *args], cwd=SIM_DIR, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True)
    if result.returncode != 0:
        sys.stderr.write(result.stdout)
        sys.exit(f"mvn {' '.join(args)} failed")


def main():
    if not os.path.exists(STAMP) or os.path.getmtime(STAMP) < newest_source():
        print("compiling the simulator...", file=sys.stderr)
        run_mvn("compile")
        open(STAMP, "w").close()
    if not os.path.exists(CLASSPATH_FILE) or os.path.getmtime(CLASSPATH_FILE) < os.path.getmtime(POM):
        run_mvn("dependency:build-classpath", "-Dmdep.outputFile=" + CLASSPATH_FILE)
    with open(CLASSPATH_FILE) as f:
        classpath = CLASSES + os.pathsep + f.read().strip()
    java = shutil.which("java") or "java"
    # jSerialComm loads its native library: allowed without the JDK's warning (the flag exists since JDK 17)
    blackbox = os.path.join(os.path.dirname(SIM_DIR), "firmware", "blackbox")   # where blackbox pull puts them
    tty = "-Dhexapod.tty=" + str(sys.stderr.isatty()).lower()   # progress lines only on a terminal
    os.execv(java, [java, "--enable-native-access=ALL-UNNAMED", "-Dhexapod.blackbox=" + blackbox, tty, "-cp", classpath,
                     "pl.siarko.cli.RobotCli", *sys.argv[1:]])


if __name__ == "__main__":
    main()
