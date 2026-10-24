#!/usr/bin/env python3
"""The gait planner without a window - a scenario of commands, a summary per segment, optionally CSV per tick
(pl.siarko.cli.GaitRun, docs/simulator.md "Gait runs"): `gaitrun.py -h`."""
import sys

from simjava import exec_java

if __name__ == "__main__":
    exec_java("pl.siarko.cli.GaitRun", sys.argv[1:])
