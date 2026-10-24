#!/usr/bin/env python3
"""The four legs harness - the planner without a window driven every way on four legs: jams, unsettled feet
(pl.siarko.cli.QuadSweep, docs/quadruped-plan.md step 2): `quadsweep.py -h`."""
import sys

from simjava import exec_java

if __name__ == "__main__":
    exec_java("pl.siarko.cli.QuadSweep", sys.argv[1:])
