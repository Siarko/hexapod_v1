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

## Step 3: analysis of today's crawl (2026-10-24)

Every jam of the grid (641 episodes in 1710 cases) classified at its start (a scratch tool: the next leg, whether any
reachable body pose - shifts up to 40 mm, isFeasible - keeps the centre of mass in a leg's triangle now and at the
look-ahead, the steps of the 2 s before):
- **No dead end anywhere**: in every jam some leg could be lifted. A recovery that lifts a liftable leg always exists.
- **F1 - stepping on the spot, 375 (59 %)**: the crawl keeps lifting the legs that already stand at their forward
  footholds (steps of 0-10 mm), the trailing legs are out of room (urgency 0) and can't be lifted - the centre of mass
  can't get into their triangle because the body can't move on: the same trailing legs hold it at their reach.
  Example (h 40, 40 mm/s, 112.5 deg): the middle legs at their targets (-32, -13 mm from neutral), the rear legs 43 mm
  behind, the body swaying 10 mm to and fro for good. Root: the stance stretched along the motion - the leading legs
  step a full offset ahead while the trailing ones fall far behind before their turn comes.
- **F2 - the order, 139 (22 %)**: the next leg can't be lifted from any reachable pose while another could; the
  fallback "next leg" fires only when no shift is possible at all, the sway swings between two triangle edges (B28).
- **F3 - the next leg liftable but jammed anyway, 112 (17 %)**: the sway too slow / to and fro, or the lift's
  foothold refused.
- **F4 - idle**: 651 of 1710 cases end with the feet away from their neutral points for good (6, 15, 30 s the same):
  `settleShifting` tries only the furthest leg, whose shift is blocked; no other leg tried (B28).
- By height: 100 and 40 mm the worst; turning makes F1 / F2 more likely (the outer legs fall behind faster).

Design options for step 4 (the user's decision):
- **(a) Fix the reactive crawl**: progress detection, a liftable leg instead of a stuck next one (trailing legs first),
  leading legs' footholds limited so the trailing ones never fall too far, the settler trying other legs, a recovery.
  Keeps today's behaviour where it works; each fix one more rule in a design that jammed after every change so far.
- **(b) A periodic crawl** (the classic statically stable crawl): a fixed leg sequence with a fixed timing (duty factor
  0.75), each leg's foothold from the commanded velocity (neutral point + half a stroke ahead), the body's sway
  planned with it, a new command taking effect at the next step; the envelope (step 5) keeps every planned pose
  reachable and stable - no jam by construction, plus the recovery as the safety net. Predictable, simpler to verify
  (the harness: zero jams in the envelope); less adaptive (a fixed rhythm, a command change waits for the next step).

## Progress

| Date | Step | Commit | Note |
|---|---|---|---|
| 2026-10-24 | 0 | | B28 diagnosed from the robot's black box 00038 (`cleanup.md` B28) |
| 2026-10-24 | 1 | this commit | `firmware/tools/trace_gate.py [--sweep]`: the trace scenarios split at the planner resets, the six legs ones (and the rows before a scenario's first Q,1) must be identical; the six legs sweep against `test/test_gait/sweep_six.txt` (0 stuck of 6400). Plus `mvn test` / `pio test -e native`. The sweep tool was broken since F-BOARD (hardware.h) - fixed |
| 2026-10-24 | 2 | this commit | `sim/tools/quadsweep.py` (QuadSweep, docs/simulator.md): **baseline of today's crawl** (simulator limits) - grid: 364 of 1710 cases jam, 651 unsettled (the feet never get back - 6, 15 or 30 s idle the same: a lasting block, not slowness); worst at 100 mm (jams 13-26 of 49 per turn rate) and 40 mm; mean distance ratio 0.27-0.45; random: 19 of 20 jam, 14 unsettled; replays 00032 (jam 9.9 s) and 00038 (jam 20 s, unsettled - as on the robot) |
| 2026-10-24 | 3 | this commit | the analysis above: F1 stepping on the spot 59 %, F2 order 22 %, F3 17 %, F4 idle; no dead end; options (a) / (b) for the user |
| 2026-10-24 | 4 (Java, in progress) | branch quad-periodic-crawl | user chose (b) - "the four legs gait need not be reactive; (a) only if (b) keeps jamming after many iterations". `Crawl` rewritten: a periodic discontinuous crawl (shift with four feet down, then one leg swings, the body still); footholds two steps ahead of the neutral point along each foot's own motion; the command's share keeps every foot within `quadStride` of its neutral point until its own step; the body's shift = the nominal pose projected into the other three feet's triangle shrunk by the margin; the nominal pose (no sway) for footholds, offsets and the return standing still; a leg whose triangle can't be reached is passed over; a new direction (> 45 deg) restarts the cycle from the leg furthest behind. Measured (harness, jam = < 5 mm in 3 s, pause = in 2 s): stride 45 jammed more than the old crawl (the shift for the lifted leg took it out of reach) -> `quadStride` 25; long jams only from 90 mm up -> `quadMaxHeight` 100 -> 85 (step 5 to confirm). Now: straight 18-20 mm/s every direction 40-85 mm (old: 21-37, jamming); grid 32 / 1710 short jams (3-4 s, at 40 / 85 mm), 0 at 55-70; random 10 / 20 short; replays 00032 / 00038 fine; idle settles. Turning in place slow (0.07 of 0.4 rad/s). Six legs gate: identical except scenario 15 (a six legs walk on the same planner after a four legs one): the old crawl ran the governor on four legs and its cached limit leaked into the next six legs walk (0.57 for a few ticks) - the new crawl doesn't run it; accepted (an old leak). Next: the remaining short jams at the height ends, turning, transitions; then C++ |
| 2026-10-24 | 4 | 73589c8, 741bd7f | the cycle goes on (no restart each cycle: a leg stepped twice in a row, turning halved), aim 0.5 mm in, `quadSwayExtra` 3 -> 0 (the extra sway jammed more), no settling steps while the stick tilts the body; C++ port bit-identical (traces); the gait bench on the ESP32: worst 7.0 ms, mean 1.5 ms (all scenarios); the board (servos unpowered): forward 17 mm/s, sideways, turning, reversal, settling, 0 overruns, worst tick 9-13 ms |
| 2026-10-24 | 5 | 7788587 | the envelope (harness, every height x tilt): 40-75 mm (`quadMaxHeight` 75 - jams from 90 up, at 80 tilted 5 deg), the tilt while walking at most 5 deg as a whole (`quadWalkTilt`; standing / dancing the full 20); grid 0 jams, random only ~3 s pauses when the direction changes every 1-2 s; `limits` sends `quadHeight` [40,75] and `quadTilt` 5 |
| 2026-10-24 | 6-8 | this commit | C++ with step 4; the board: walking on four tilted - the tilt held at 5 deg, back to 16.8 deg standing, 9.5 ms ticks; `docs/gait.md` Quadruped mode rewritten; B28 closed. To try on the powered robot (user) |
| 2026-10-26 | A (rocking) | b1d668a, bdb2d98, 97aec07 | user: "przy każdym kroku robot mocno się kołysze" (00072). `blackbox.py summary` "four legs": the IMU's tilt per swing - LM 8.4, RB 5.5, RM 4.5, LB 1.5 deg, 20.5 mm/s at 119 commanded. Causes: the lift the tick the shift ended (servo lag), a 5 mm margin, LEVEL chasing the rocking, the centre of mass forward (middle legs' lifts tipped forward). `quadLiftDelay` 0.15 s, `quadStabilityMargin` 10 (grid 40-75 mm: no pause over 3.7 s, 18 / 1368 unsettled), LEVEL `hold` while a leg swings on four; `legMassShare` built but 0 (0.03 already 74 grid jams - the stance moved forward runs out of reach). The board (servos unpowered): 0 new overruns, ticks <= 10 ms, the margin 10.5 mm through every swing. Next: the user's walk on four -> the same numbers; then stage B (speed: shift during the swing, stride) |
