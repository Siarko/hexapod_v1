# Four legs: continuous walking without jams - plan

Agreed with the user 2026-10-24. Working list, updated with every step (like `cleanup.md`).

## Goal and rules

- **Goal**: walking on four legs that keeps going whatever the remote commands - no jam, like the six legs gait.
- **Accepted**: limits in every dimension (speed, turn rate, height range, tilt, step height) - the robot was not
  designed for four legs. The limits are enforced by the planner (commands clamped on four legs), so the robot
  cannot be driven out of the safe range.
- **No six legs regression** (the six legs gait has priority): the four legs code runs only while a leg is `RAISED`
  (`Crawl`, `Settler.settleShifting`, `quad*` config); shared code (`SwingLegs`, `Stability`, `shiftBody`, governor)
  is not changed for four legs - a four legs variant is added instead. The gate for every change: the six legs
  trace scenarios bit-identical, the six legs sweep unchanged, `mvn test` / native tests green.
- **Measure, don't guess**: no change to the crawl without the sweep showing it helps and breaks nothing.
- Motion changes reach the robot only after the user's OK (as always).

## Steps

1. **Regression gate for the six legs** - a check that compares the trace scenarios before / after a change and
   reports which changed (six legs scenarios must be identical; only the four legs ones may change), plus a saved
   six legs sweep baseline (`gait_sweep`).
2. **Four legs test harness** (Java, `gaitrun` based, no window), defining "continuous":
   - jam = commanded motion and no progress (< 5 mm and < 2 deg) for > 2 s; at idle the feet must get back
     within the settle tolerance of their neutral points within a time limit.
   - Scenarios: every direction (every 22.5 deg) x turn rates x heights x speed limits x step heights, tilt;
     long random stick sequences (direction changes, reversals, stop / go, turning while walking - like a person
     drives); the robot's black box commands as regression cases (00032, 00038).
   - Output: jam count, worst stall, mean speed, min stability margin, idle settling - per cell of the grid.
   - First run = the baseline of today's crawl (where and how often it jams).
3. **Deep analysis of today's crawl** - how it works and every failure mode, each with a reproducing case from
   step 2. Known so far (B28):
   - the shift for the next leg swings to and fro without progress, the "impossible -> next leg" fallback never
     fires;
   - a step lands where the foot already is (foothold = neutral point + step ahead; a foot already ahead stays) -
     no room made for the leg ahead of it on that side;
   - the leg order from the translation only (turning: the outer legs fall behind sooner);
   - idle settling tries only the furthest leg;
   - feet drifting into a bunched configuration with no correction (the root of the above).
   Questions for the analysis: which foot configurations keep every lift possible (each three-foot triangle with a
   reachable stable body pose) - and can each foot be kept in a region around its neutral point that guarantees it;
   the look-ahead (command vs real speed); the comfort radius vs the real reach on four legs; the real centre of
   mass with the front legs up (`quadStabilityMargin` 5 mm is a guess).
4. **Fixes / redesign of the crawl**, one at a time, each through the step 2 harness and the step 1 gate:
   - footholds that keep the feet in their safe regions (incl. stepping back to make room);
   - the order from each foot's real motion (translation + turn);
   - no-progress detection, settling that tries other legs;
   - a recovery as the safety net: a jam detected -> the body stops, the feet step back to their neutral points one
     by one, walking resumes - so whatever is missed, the robot never stays stuck.
5. **The envelope**: the harness over heights x speeds x turn rates x step heights x tilts -> the region with zero
   jams and a margin; the four legs limits set from it (max speed, max turn rate, height range, tilt) and enforced in
   the planner; shown in the web app / simulator.
6. **Port to C++** (bit-identical traces, only the four legs scenarios regenerated), the tick time on the ESP32
   (the new checks must fit the 20 ms tick).
7. **Verification**: the simulator, the board in Control robot mode with the servo power off, then the user's tests
   on the robot (a list of maneuvers) and the black box analysis.
8. **Docs**: `docs/gait.md` Quadruped mode rewritten to the final design; B28 closed in `cleanup.md`.

## Progress

| Date | Step | Commit | Note |
|---|---|---|---|
| 2026-10-24 | 0 | | B28 diagnosed from the robot's black box 00038 (`cleanup.md` B28) |
| 2026-10-24 | 1 | this commit | `firmware/tools/trace_gate.py [--sweep]`: the trace scenarios split at the planner resets, the six legs ones (and the rows before a scenario's first Q,1) must be identical; the six legs sweep against `test/test_gait/sweep_six.txt` (0 stuck of 6400). Plus `mvn test` / `pio test -e native`. The sweep tool was broken since F-BOARD (hardware.h) - fixed |
| 2026-10-24 | 2 | this commit | `sim/tools/quadsweep.py` (QuadSweep, docs/simulator.md): **baseline of today's crawl** (simulator limits) - grid: 364 of 1710 cases jam, 651 unsettled (the feet never get back - 6, 15 or 30 s idle the same: a lasting block, not slowness); worst at 100 mm (jams 13-26 of 49 per turn rate) and 40 mm; mean distance ratio 0.27-0.45; random: 19 of 20 jam, 14 unsettled; replays 00032 (jam 9.9 s) and 00038 (jam 20 s, unsettled - as on the robot) |
