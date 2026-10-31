#!/usr/bin/env python3
"""The robot from the command line - the simulator's CLI (sim/src/main/java/pl/siarko/cli, docs/simulator.md
"Robot CLI"): `robot.py -h` for the commands. Runs pl.siarko.cli.RobotCli (simjava.py: compiled when a source changed)."""
import os
import sys

from simjava import SIM_DIR, exec_java


def main():
    # jSerialComm loads its native library: allowed without the JDK's warning (the flag exists since JDK 17)
    blackbox = os.path.join(os.path.dirname(SIM_DIR), "firmware", "blackbox")   # where blackbox pull puts them
    tty = "-Dhexapod.tty=" + str(sys.stderr.isatty()).lower()   # progress lines only on a terminal
    memtest = os.path.join(SIM_DIR, "memtest")   # memtest: limits.json, results/
    exec_java("pl.siarko.cli.RobotCli", sys.argv[1:],
              ["--enable-native-access=ALL-UNNAMED", "-Dhexapod.blackbox=" + blackbox, "-Dhexapod.memtest=" + memtest, tty])


if __name__ == "__main__":
    main()
