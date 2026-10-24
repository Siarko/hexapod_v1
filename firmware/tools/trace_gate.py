#!/usr/bin/env python3
"""
The six legs regression gate for planner changes (docs/quadruped-plan.md step 1): the parity traces
(test/test_gait/trace.csv, written by sim/.../GaitTraceExport.java) before and after a change, scenario by scenario.

  tools/trace_gate.py [OLD] [NEW]     default: OLD = the committed trace (git HEAD), NEW = the file in the work tree
  tools/trace_gate.py --sweep         also the six legs stall sweep (tools/gait_sweep.cpp, robot limits, ~40 s) against
                                      its baseline test/test_gait/sweep_six.txt (save a new one with --sweep-save)

A scenario starts at a planner reset (R, Z, r, z). Six legs scenarios (no Q,1 in them) must be identical row for
row; in a four legs scenario the rows before its first Q,1 too (the six legs part) - only what follows may change.
Exit 1 if the six legs part changed (or the scenarios themselves differ: a scenario was added / changed in the
export - check those by hand). Python standard library only.
"""
import os
import subprocess
import sys
import tempfile

FIRMWARE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TRACE = os.path.join(FIRMWARE, "test", "test_gait", "trace.csv")
SWEEP_BASELINE = os.path.join(FIRMWARE, "test", "test_gait", "sweep_six.txt")


def sweep():
    """The six legs sweep's table (gait_sweep.cpp built from the work tree's planner)"""
    with tempfile.TemporaryDirectory() as scratch:
        binary = os.path.join(scratch, "gait_sweep")
        sources = [os.path.join("src", "gait", f) for f in sorted(os.listdir(os.path.join(FIRMWARE, "src", "gait")))
                   if f.endswith(".cpp")]
        subprocess.run(["g++", "-O2", "-Isrc", "-o", binary, "tools/gait_sweep.cpp", *sources], cwd=FIRMWARE, check=True)
        return subprocess.run([binary], cwd=scratch, capture_output=True, text=True, check=True).stdout


def sweep_gate(save):
    table = sweep()
    if save:
        with open(SWEEP_BASELINE, "w") as f:
            f.write(table)
        print(f"sweep baseline saved: {SWEEP_BASELINE}")
        return True
    same = table == open(SWEEP_BASELINE).read()
    print("six legs sweep: " + ("the same as its baseline" if same else "CHANGED:\n" + table))
    return same


def scenarios(text):
    """-> [(first row, [rows])] split at the planner resets; the comment lines dropped"""
    found = []
    for row in text.splitlines():
        if not row or row.startswith("#"):
            continue
        if row[0] in "RZrz" or not found:
            found.append([])
        found[-1].append(row)
    return found


def six_legs_part(rows):
    """The rows before the first Q,1 (all of them in a six legs scenario)"""
    for k, row in enumerate(rows):
        if row == "Q,1":
            return rows[:k], True
    return rows, False


def commands(rows):
    """What the scenario asks for (everything but the ticks' output)"""
    return [row for row in rows if not row.startswith("T,")]


def main(argv):
    if len(argv) > 1 and argv[1] in ("-h", "--help"):
        print(__doc__.strip())
        return 0
    with_sweep = "--sweep" in argv or "--sweep-save" in argv
    save = "--sweep-save" in argv
    argv = [a for a in argv if not a.startswith("--sweep")]
    if len(argv) > 1:
        old = open(argv[1]).read()
    else:
        root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        old = subprocess.run(["git", "-C", root, "show", "HEAD:firmware/test/test_gait/trace.csv"],
                             capture_output=True, text=True, check=True).stdout
    new = open(argv[2] if len(argv) > 2 else TRACE).read()
    a, b = scenarios(old), scenarios(new)
    failed = False
    if len(a) != len(b):
        print(f"scenario count {len(a)} -> {len(b)}: the export changed - compare by hand")
        return 1
    six_same, four_changed = 0, []
    for k, (x, y) in enumerate(zip(a, b), 1):
        if commands(x) != commands(y):
            print(f"scenario {k} ({x[0]}): its commands differ - the export changed, compare by hand")
            failed = True
            continue
        xs, quad = six_legs_part(x)
        ys, _ = six_legs_part(y)
        if xs != ys:
            first = next(i for i, (p, q) in enumerate(zip(xs, ys)) if p != q) if len(xs) == len(ys) else min(len(xs), len(ys))
            print(f"SIX LEGS CHANGED: scenario {k} ({x[0]}{', before its Q,1' if quad else ''}), from row {first + 1}")
            failed = True
        else:
            six_same += 1
        if quad and x != y:
            changed = sum(1 for p, q in zip(x, y) if p != q) + abs(len(x) - len(y))
            four_changed.append(f"{k} ({changed} rows)")
    print(f"{len(a)} scenarios: the six legs part identical in {six_same}"
          + (f"; four legs changed: scenarios {', '.join(four_changed)}" if four_changed else "; nothing on four legs changed"))
    if with_sweep and not sweep_gate(save):
        failed = True
    print("gate: " + ("FAILED" if failed else "passed"))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
