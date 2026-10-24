package pl.siarko.cli;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.JointLimits;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.RobotGeometry;
import pl.siarko.robot.gait.GaitPlanner;
import pl.siarko.robot.gait.StickCommand;
import pl.siarko.sketch.io.BlackboxFile;

import java.io.IOException;
import java.io.PrintStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import java.util.stream.IntStream;

/**
 * The four legs harness (docs/quadruped-plan.md step 2): the planner without a window, on four legs, driven every way;
 * what "continuous" walking means measured: no jam (motion commanded, < JAM_MM and < JAM_DEG moved in JAM_SECONDS)
 * and the feet back at their neutral points after IDLE_SECONDS standing (within SETTLED_MM).
 *   - grid: heights x speeds x 16 directions x turn rates (+ turning in place), each RUN_SECONDS, then the idle;
 *   - random: stick sequences like a person drives (direction / speed / turn changes, stops, height changes);
 *   - replays: the robot's own commands from black box recordings (their four legs parts).
 * Deterministic (fixed seeds); runs in parallel (one planner per case).
 */
public final class QuadSweep {

    static final String USAGE = """
            sim/tools/quadsweep.py [--grid] [--random N] [--replay FILE.hbb ...] [--list] [--limits sim|FILE] [--seconds S]

            The four legs harness (no window). Without a part chosen: the grid, 20 random sequences and the replays of
            firmware/blackbox/00032.hbb, 00038.hbb (when there). Jam: motion commanded and < 5 mm and < 2 deg in 3 s
            (a pause: the same in 2 s - re-placing the feet after a new command).
            Settled: after 6 s idle every foot within 10 mm of its neutral point.
              --grid           heights 40..100 x speeds 40, 80, 160 mm/s x 16 directions x turn 0, +-0.15, +-0.3,
                               +-0.6 rad/s (+ turning in place), --seconds each (default 10)
              --random N       N sequences of 60 s (seeds 1..N)
              --replay F...    black box recordings: their four legs parts' commands through StickCommand
              --list           every jammed / unsettled case
              --limits         the servo travel: the simulator's model (default) or a servoLimits JSON file
              --idle S         standing still after each case before the feet are judged (default 6 s)
              --config K=V     a GaitConfig value for every planner (e.g. quadStride=30), repeatable
              --heights A,B..  the grid's heights, mm (default 40,55,70,85,100)
              --tilt R,P       the body tilted (stick mode TILT) by roll, pitch degrees in every case
            """;

    static final float TICK = GaitPlanner.TICK;
    /**
     * Jam: motion commanded and < JAM_MM / JAM_DEG in JAM_SECONDS. 3 s: a crawl that changes direction re-places its
     * feet first - one cycle of four steps, ~2.4 s of little progress (a pause, counted apart: PAUSE_SECONDS)
     */
    static final float JAM_SECONDS = 3, PAUSE_SECONDS = 2, JAM_MM = 5, JAM_DEG = 2;
    static float IDLE_SECONDS = 6;
    /** --tilt: the body's roll / pitch in every case, rad */
    static float TILT_ROLL = 0, TILT_PITCH = 0;
    /** GaitConfig values set on every planner (--config) */
    static final java.util.Map<String, Float> CONFIG = new java.util.LinkedHashMap<>();
    static final float SETTLED_MM = 10;
    static float[] HEIGHTS = {40, 55, 70, 85, 100};
    static final float[] SPEEDS = {40, 80, 160};
    static final float[] YAWS = {0, 0.15f, -0.15f, 0.3f, -0.3f, 0.6f, -0.6f};
    static final int DIRECTIONS = 16;

    /** One case's result */
    static final class Result {
        String name;
        /** Seconds jammed, the longest jam, when the first began (s from the start; -1 = none) */
        float jamSeconds, longestJam, firstJam = -1;
        /** Distance / commanded distance, turn / commanded turn (NaN: nothing commanded) */
        float distanceRatio = Float.NaN, turnRatio = Float.NaN;
        float minMargin = Float.POSITIVE_INFINITY;
        /** Pauses: no progress for PAUSE_SECONDS (shorter than a jam - re-placing the feet after a new command) */
        int pauses;
        /** After the idle: the furthest foot from its neutral point, mm */
        float settleOffset;
        boolean started = true;

        boolean jammed() {
            return jamSeconds > 0;
        }

        boolean unsettled() {
            return settleOffset > SETTLED_MM;
        }

        String line() {
            return String.format(Locale.ROOT, "%-44s jam %5.1f s (longest %4.1f, first at %5.1f s)  pauses %d  dist %4.2f  turn %4.2f  margin %5.1f  settle %5.1f mm%s",
                    name, jamSeconds, longestJam, firstJam, pauses, distanceRatio, turnRatio, minMargin, settleOffset,
                    started ? "" : "  NOT ON FOUR LEGS");
        }
    }

    /** A planner on four legs at a height, measured while driven */
    static final class Run {
        final GaitPlanner planner;
        final Result result = new Result();
        private final int window = Math.round(JAM_SECONDS / TICK);
        private final float[] xs = new float[window], ys = new float[window], yaws = new float[window];
        private final boolean[] commanded = new boolean[window];
        private int tick = 0;
        private float jamRun = 0;
        private boolean inPause = false;
        private double distance, commandedDistance, turn, commandedTurn;
        private float lastX, lastY, lastYaw;

        Run(JointLimits[] limits, float height, String name) {
            result.name = name;
            planner = new GaitPlanner(LegKinematics.DEFAULT, RobotGeometry.LEGS, limits);
            for (var e : CONFIG.entrySet()) {
                try {
                    pl.siarko.robot.gait.GaitConfig.class.getField(e.getKey()).setFloat(planner.getConfig(), e.getValue());
                } catch (ReflectiveOperationException x) {
                    throw new IllegalArgumentException("no GaitConfig float " + e.getKey());
                }
            }
            planner.reset(Math.max(height, planner.getConfig().quadMinHeight));
            planner.setQuadruped(true);
            for (int k = 0; k < 3000 && (!planner.isQuadruped() || planner.getPosture() != GaitPlanner.Posture.STANDING); k++) {
                planner.tick(TICK, 0, 0, 0, 0);
            }
            result.started = planner.isQuadruped() && planner.getPosture() == GaitPlanner.Posture.STANDING;
            planner.setBodyTilt(TILT_ROLL, TILT_PITCH);
            // to the height on four legs
            for (int k = 0; k < 2000 && Math.abs(planner.getPose().z - height) > 0.5f; k++) {
                planner.tick(TICK, 0, 0, Math.signum(height - planner.getPose().z) * Math.min(20, Math.abs(height - planner.getPose().z) / TICK), 0);
            }
            BodyPose p = planner.getPose();
            lastX = p.x;
            lastY = p.y;
            lastYaw = p.yaw;
        }

        /** One tick with this command; measured (vz alone does not count as motion for the jam) */
        void tick(float vx, float vy, float vz, float yawRate) {
            planner.tick(TICK, vx, vy, vz, yawRate);
            BodyPose p = planner.getPose();
            int k = tick % window;
            boolean moving = vx != 0 || vy != 0 || yawRate != 0;
            if (tick >= window && allCommanded() && moving) {
                float moved = (float) Math.hypot(p.x - xs[k], p.y - ys[k]);
                float turned = (float) Math.toDegrees(Math.abs(p.yaw - yaws[k]));
                if (moved < JAM_MM && turned < JAM_DEG) {
                    if (result.firstJam < 0) {
                        result.firstJam = tick * TICK - JAM_SECONDS;
                    }
                    result.jamSeconds += TICK;
                    jamRun += TICK;
                    result.longestJam = Math.max(result.longestJam, jamRun + JAM_SECONDS);
                } else {
                    jamRun = 0;
                }
            } else if (!moving) {
                jamRun = 0;
            }
            // a pause: the same over PAUSE_SECONDS (a new episode once it ends)
            int pauseWindow = Math.round(PAUSE_SECONDS / TICK), q = (tick - pauseWindow + window) % window;
            boolean paused = tick >= window && moving && allCommanded(pauseWindow)
                    && Math.hypot(p.x - xs[q], p.y - ys[q]) < JAM_MM && Math.toDegrees(Math.abs(p.yaw - yaws[q])) < JAM_DEG;
            if (paused && !inPause) {
                result.pauses++;
            }
            inPause = paused;
            xs[k] = p.x;
            ys[k] = p.y;
            yaws[k] = p.yaw;
            commanded[k] = moving;
            if (moving) {
                distance += Math.hypot(p.x - lastX, p.y - lastY);
                commandedDistance += Math.hypot(vx, vy) * TICK;
                turn += Math.abs(p.yaw - lastYaw);
                commandedTurn += Math.abs(yawRate) * TICK;
            }
            lastX = p.x;
            lastY = p.y;
            lastYaw = p.yaw;
            result.minMargin = Math.min(result.minMargin, planner.getStabilityMargin());
            tick++;
        }

        private boolean allCommanded() {
            return allCommanded(window);
        }

        /** Motion commanded in each of the last `ticks` ticks */
        private boolean allCommanded(int ticks) {
            for (int j = 1; j <= ticks; j++) {
                if (!commanded[((tick - j) % window + window) % window]) {
                    return false;
                }
            }
            return true;
        }

        /** Stand still IDLE_SECONDS, then the furthest foot from its neutral point; the ratios */
        Result finish() {
            for (int k = 0; k < Math.round(IDLE_SECONDS / TICK); k++) {
                tick(0, 0, 0, 0);
            }
            float worst = 0;
            for (int i = 0; i < planner.getLegCount(); i++) {
                if (planner.getPhase(i) == GaitPlanner.Phase.RAISED) {
                    continue;
                }
                float[] foot = planner.getFootInBodyFrame(i), neutral = planner.getNeutralPoint(i);
                worst = Math.max(worst, (float) Math.hypot(foot[0] - neutral[0], foot[1] - neutral[1]));
            }
            result.settleOffset = worst;
            result.distanceRatio = commandedDistance > 1 ? (float) (distance / commandedDistance) : Float.NaN;
            result.turnRatio = commandedTurn > 0.01 ? (float) (turn / commandedTurn) : Float.NaN;
            return result;
        }
    }

    // ---------------------------------------------------------------- the parts

    static Result gridCase(JointLimits[] limits, float height, float speed, int direction, float yaw, float seconds) {
        double angle = 2 * Math.PI * direction / DIRECTIONS;   // 0 = forward, counter-clockwise
        float vx = speed == 0 ? 0 : (float) (-Math.sin(angle) * speed), vy = speed == 0 ? 0 : (float) (Math.cos(angle) * speed);
        Run run = new Run(limits, height, String.format(Locale.ROOT, "grid h%3.0f v%3.0f dir%5.1f yaw%+5.2f",
                height, speed, Math.toDegrees(angle), yaw));
        for (int k = 0; k < Math.round(seconds / TICK); k++) {
            run.tick(vx, vy, 0, yaw);
        }
        return run.finish();
    }

    static List<float[]> gridCases() {
        List<float[]> cases = new ArrayList<>();
        for (float h : HEIGHTS) {
            for (float yaw : YAWS) {
                if (yaw != 0) {
                    cases.add(new float[]{h, 0, 0, yaw});   // turning in place
                }
                for (float v : SPEEDS) {
                    for (int d = 0; d < DIRECTIONS; d++) {
                        cases.add(new float[]{h, v, d, yaw});
                    }
                }
            }
        }
        return cases;
    }

    /** 60 s of segments 0.5..4 s: stops, any direction / speed / turn, now and then a height change */
    static Result randomCase(JointLimits[] limits, int seed) {
        Random random = new Random(seed);
        float height = 50 + random.nextInt(4) * 10;
        Run run = new Run(limits, height, "random seed " + seed + " from h" + (int) height);
        float t = 0;
        while (t < 60) {
            float length = 0.5f + random.nextFloat() * 3.5f;
            float vx = 0, vy = 0, vz = 0, yaw = 0;
            float kind = random.nextFloat();
            if (kind < 0.15f) {
                // a stop
            } else if (kind < 0.25f) {
                vz = random.nextBoolean() ? 15 : -15;
            } else {
                double angle = random.nextDouble() * 2 * Math.PI;
                float speed = 20 + random.nextFloat() * 140;
                vx = (float) (-Math.sin(angle) * speed);
                vy = (float) (Math.cos(angle) * speed);
                if (random.nextBoolean()) {
                    yaw = (random.nextFloat() * 2 - 1) * StickCommand.MAX_YAW_RATE;
                }
                if (random.nextFloat() < 0.15f) {
                    vx = vy = 0;   // turning in place
                    yaw = random.nextBoolean() ? 0.4f : -0.4f;
                }
            }
            for (int k = 0; k < Math.round(length / TICK); k++) {
                run.tick(vx, vy, vz, yaw);
            }
            t += length;
        }
        return run.finish();
    }

    /** A recording's four legs parts: their sticks through StickCommand, every recorded tick (20 ms) */
    static List<Result> replay(JointLimits[] limits, Path path) throws IOException {
        BlackboxFile file = new BlackboxFile(path);
        List<Result> results = new ArrayList<>();
        List<BlackboxFile.Tick> ticks = file.getTicks();
        StickCommand stick = new StickCommand();
        int k = 0;
        while (k < ticks.size()) {
            BlackboxFile.Tick t = ticks.get(k);
            if (!(t.mode == BlackboxFile.MODE_WALK && (t.flags & BlackboxFile.FLAG_QUADRUPED) != 0)) {
                k++;
                continue;
            }
            Run run = new Run(limits, t.pose[2], String.format(Locale.ROOT, "replay %s at %.1f s", path.getFileName(),
                    (t.ms - file.getStartMs()) / 1000.0));
            for (; k < ticks.size() && ticks.get(k).mode == BlackboxFile.MODE_WALK
                    && (ticks.get(k).flags & BlackboxFile.FLAG_QUADRUPED) != 0; k++) {
                BlackboxFile.Tick r = ticks.get(k);
                boolean fresh = (r.flags & BlackboxFile.FLAG_FRESH) != 0;
                boolean tilt = (r.flags2 & BlackboxFile.FLAG2_TILT) != 0, dance = (r.flags & BlackboxFile.FLAG_DANCE) != 0;
                if (fresh) {
                    stick.set(r.sticks[0], r.sticks[1], r.sticks[2], r.sticks[3], r.maxSpeed, tilt, dance);
                } else {
                    stick.set(0, 0, 0, 0, r.maxSpeed, false, false);
                }
                run.tick(stick.vx, stick.vy, stick.vz, stick.yawRate);
            }
            results.add(run.finish());
        }
        return results;
    }

    // ---------------------------------------------------------------- report

    static void report(PrintStream out, String title, List<Result> results, boolean list) {
        int jammed = 0, unsettled = 0, notStarted = 0, pauses = 0;
        for (Result r : results) {
            jammed += r.jammed() ? 1 : 0;
            pauses += r.pauses;
            unsettled += r.unsettled() ? 1 : 0;
            notStarted += r.started ? 0 : 1;
        }
        out.printf(Locale.ROOT, "%s: %d cases, jammed %d, unsettled %d, pauses %d%s%n", title, results.size(), jammed, unsettled, pauses,
                notStarted > 0 ? ", NOT ON FOUR LEGS " + notStarted : "");
        if (list) {
            for (Result r : results) {
                if (r.jammed() || r.unsettled() || !r.started) {
                    out.println("  " + r.line());
                }
            }
        }
    }

    /** The grid as a table: height x turn rate, each cell jammed / cases, the mean distance ratio, unsettled */
    static void gridTable(PrintStream out, List<float[]> cases, List<Result> results) {
        out.print("height  |");
        for (float yaw : YAWS) {
            out.printf(Locale.ROOT, " yaw %+5.2f          |", yaw);
        }
        out.println();
        for (float h : HEIGHTS) {
            out.printf(Locale.ROOT, "%4.0f mm |", h);
            for (float yaw : YAWS) {
                int n = 0, jam = 0, unsettled = 0;
                double ratio = 0;
                int ratios = 0;
                for (int k = 0; k < cases.size(); k++) {
                    float[] c = cases.get(k);
                    if (c[0] == h && c[3] == yaw) {
                        Result r = results.get(k);
                        n++;
                        jam += r.jammed() ? 1 : 0;
                        unsettled += r.unsettled() ? 1 : 0;
                        float q = Float.isNaN(r.distanceRatio) ? r.turnRatio : r.distanceRatio;
                        if (!Float.isNaN(q)) {
                            ratio += q;
                            ratios++;
                        }
                    }
                }
                out.printf(Locale.ROOT, " %3d/%-3d %4.2f u%-3d |", jam, n, ratios > 0 ? ratio / ratios : 0, unsettled);
            }
            out.println();
        }
        out.println("cell: jammed / cases, mean distance (turn in place: turn) ratio, u = unsettled after the idle");
    }

    public static void main(String[] args) {
        System.exit(run(args, System.out, System.err));
    }

    static int run(String[] args, PrintStream out, PrintStream err) {
        boolean grid = false, list = false;
        int random = 0;
        float seconds = 10;
        String limitsArg = "sim";
        List<Path> replays = new ArrayList<>();
        try {
            for (int k = 0; k < args.length; k++) {
                switch (args[k]) {
                    case "-h", "--help" -> {
                        out.print(USAGE);
                        return 0;
                    }
                    case "--grid" -> grid = true;
                    case "--random" -> random = Integer.parseInt(args[++k]);
                    case "--list" -> list = true;
                    case "--seconds" -> seconds = Float.parseFloat(args[++k]);
                    case "--limits" -> limitsArg = args[++k];
                    case "--idle" -> IDLE_SECONDS = Float.parseFloat(args[++k]);
                    case "--heights" -> {
                        String[] values = args[++k].split(",");
                        HEIGHTS = new float[values.length];
                        for (int h = 0; h < values.length; h++) {
                            HEIGHTS[h] = Float.parseFloat(values[h]);
                        }
                    }
                    case "--tilt" -> {
                        String[] rp = args[++k].split(",");
                        TILT_ROLL = (float) Math.toRadians(Float.parseFloat(rp[0]));
                        TILT_PITCH = (float) Math.toRadians(Float.parseFloat(rp[1]));
                    }
                    case "--config" -> {
                        String[] kv = args[++k].split("=", 2);
                        CONFIG.put(kv[0], Float.parseFloat(kv[1]));
                    }
                    case "--replay" -> {
                        while (k + 1 < args.length && !args[k + 1].startsWith("--")) {
                            replays.add(Path.of(args[++k]));
                        }
                    }
                    default -> throw new IllegalArgumentException("unknown option " + args[k]);
                }
            }
        } catch (RuntimeException e) {
            err.println("quadsweep: " + e.getMessage() + " (-h for help)");
            return 1;
        }
        if (!grid && random == 0 && replays.isEmpty()) {
            grid = true;
            random = 20;
            for (String name : new String[]{"00032.hbb", "00038.hbb"}) {
                Path p = BlackboxFile.defaultDirectory().resolve(name);
                if (Files.exists(p)) {
                    replays.add(p);
                }
            }
        }
        JointLimits[] limits;
        try {
            limits = limitsArg.equals("sim") ? JointLimits.simulator(RobotGeometry.LEGS) : GaitRun.limitsFrom(Files.readString(Path.of(limitsArg)));
        } catch (IOException | RuntimeException e) {
            err.println("quadsweep: --limits " + limitsArg + ": " + e.getMessage());
            return 1;
        }
        if (grid) {
            List<float[]> cases = gridCases();
            float s = seconds;
            List<Result> results = IntStream.range(0, cases.size()).parallel()
                    .mapToObj(k -> gridCase(limits, cases.get(k)[0], cases.get(k)[1], (int) cases.get(k)[2], cases.get(k)[3], s))
                    .toList();
            gridTable(out, cases, results);
            report(out, "grid", results, list);
        }
        if (random > 0) {
            List<Result> results = IntStream.rangeClosed(1, random).parallel().mapToObj(seed -> randomCase(limits, seed)).toList();
            report(out, "random (" + random + " x 60 s)", results, list);
        }
        for (Path p : replays) {
            try {
                report(out, "replay " + p.getFileName(), replay(limits, p), true);
            } catch (IOException e) {
                err.println("quadsweep: " + p + ": " + e.getMessage());
                return 1;
            }
        }
        return 0;
    }
}
