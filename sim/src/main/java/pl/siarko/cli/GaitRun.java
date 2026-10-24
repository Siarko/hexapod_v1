package pl.siarko.cli;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.JointLimits;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.RobotGeometry;
import pl.siarko.robot.gait.GaitPlanner;
import pl.siarko.sketch.io.RobotProtocol;
import processing.data.JSONArray;
import processing.data.JSONObject;

import java.io.IOException;
import java.io.PrintStream;
import java.io.PrintWriter;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The gait planner without a window (sim/tools/gaitrun.py): a scenario of commands, segment by segment, as fast as
 * the CPU goes; a summary per segment and optionally every tick as CSV. For testing the planner (stalls, reach,
 * postures) in seconds instead of watching the simulator in real time.
 */
public final class GaitRun {

    static final String USAGE = """
            sim/tools/gaitrun.py [--height MM] [--quad] [--resting] [--limits sim|FILE] [--csv FILE] SEGMENT...

            Starts standing at --height (default 80; --resting: lying on the floor), --quad: up on four legs first.
            --limits: the servo travel - the simulator's model (default) or a servoLimits JSON file
            (sim/tools/robot.py limits FILE - the robot's calibration).
            SEGMENT: comma separated key=value, t= seconds (default 5):
              vx= vy=   body velocity, mm/s (x right, y forward)      vz=  height rate, mm/s
              yaw=      turn rate, rad/s (+ = counter-clockwise, left)  roll= pitch= body tilt, deg
              stand=MM  stand up to MM at the start   lie   lie down   quad=on|off   four legs
            e.g.  gaitrun.py --quad vy=110,yaw=0.4,t=20      gaitrun.py --resting stand=80,t=8 vy=80,t=10 lie,t=8
            Prints per segment: distance, turn, seconds nearly still (< 5 mm and < 1.5 deg in that second), the
            lowest stability margin, the mean speed scale, the posture / height at the end.
            --csv: every tick - t, segment, pose, speed scale, governor, margin, posture, crawl next, phases, feet.
            """;

    static final float TICK = GaitPlanner.TICK;
    private static final float DEFAULT_HEIGHT = 80;

    /** One segment of the scenario */
    static final class Segment {
        String text;
        float t = 5, vx, vy, vz, yaw, roll, pitch;
        float stand = -1;
        boolean lie;
        Boolean quad;

        static Segment parse(String text) {
            Segment s = new Segment();
            s.text = text;
            for (String part : text.split(",")) {
                if (part.isEmpty()) {
                    continue;
                }
                String[] kv = part.split("=", 2);
                String key = kv[0];
                if (key.equals("lie")) {
                    s.lie = true;
                    continue;
                }
                if (kv.length != 2) {
                    throw new IllegalArgumentException("'" + part + "': key=value expected");
                }
                switch (key) {
                    case "t" -> s.t = Float.parseFloat(kv[1]);
                    case "vx" -> s.vx = Float.parseFloat(kv[1]);
                    case "vy" -> s.vy = Float.parseFloat(kv[1]);
                    case "vz" -> s.vz = Float.parseFloat(kv[1]);
                    case "yaw" -> s.yaw = Float.parseFloat(kv[1]);
                    case "roll" -> s.roll = (float) Math.toRadians(Float.parseFloat(kv[1]));
                    case "pitch" -> s.pitch = (float) Math.toRadians(Float.parseFloat(kv[1]));
                    case "stand" -> s.stand = Float.parseFloat(kv[1]);
                    case "quad" -> s.quad = kv[1].equals("on");
                    default -> throw new IllegalArgumentException("unknown key '" + key + "'");
                }
            }
            return s;
        }
    }

    /** What one segment did */
    record Result(String segment, float seconds, float distance, float turnDeg, int stillSeconds, float minMargin,
                  float meanScale, String posture, float height) {
        String line() {
            return String.format(Locale.ROOT, "%-28s %5.1f s  dist %6.0f mm  turn %+7.1f deg  still %3d s  margin >= %5.1f  scale %.2f  -> %s %.0f mm",
                    segment, seconds, distance, turnDeg, stillSeconds, minMargin, meanScale, posture, height);
        }
    }

    private final GaitPlanner planner;
    private PrintWriter csv;
    private long tick = 0;

    GaitRun(JointLimits[] limits) {
        planner = new GaitPlanner(LegKinematics.DEFAULT, RobotGeometry.LEGS, limits);
    }

    GaitPlanner planner() {
        return planner;
    }

    /** Up on four legs (no motion) - at most 40 s */
    void raiseLegs() {
        planner.setQuadruped(true);
        for (int k = 0; k < 2000 && (!planner.isQuadruped() || planner.getPosture() != GaitPlanner.Posture.STANDING); k++) {
            step(-1, 0, 0, 0, 0);
        }
    }

    Result run(int index, Segment s) {
        if (s.quad != null) {
            planner.setQuadruped(s.quad);
        }
        if (s.stand > 0) {
            planner.standUp(s.stand);
        }
        if (s.lie) {
            planner.lieDown();
        }
        planner.setBodyTilt(s.roll, s.pitch);
        BodyPose p = planner.getPose();
        float x0 = p.x, y0 = p.y, yaw0 = p.yaw;
        float secX = p.x, secY = p.y, secYaw = p.yaw;
        int ticks = Math.round(s.t / TICK), perSecond = Math.round(1 / TICK), still = 0;
        float minMargin = Float.POSITIVE_INFINITY, scaleSum = 0;
        for (int k = 1; k <= ticks; k++) {
            step(index, s.vx, s.vy, s.vz, s.yaw);
            minMargin = Math.min(minMargin, planner.getStabilityMargin());
            scaleSum += planner.getSpeedScale();
            if (k % perSecond == 0) {
                if (Math.hypot(p.x - secX, p.y - secY) < 5 && Math.abs(p.yaw - secYaw) < Math.toRadians(1.5)) {
                    still++;
                }
                secX = p.x;
                secY = p.y;
                secYaw = p.yaw;
            }
        }
        return new Result(s.text, ticks * TICK, (float) Math.hypot(p.x - x0, p.y - y0), (float) Math.toDegrees(p.yaw - yaw0),
                still, minMargin, ticks > 0 ? scaleSum / ticks : 1, planner.getPosture().name(), p.z);
    }

    private void step(int segment, float vx, float vy, float vz, float yaw) {
        planner.tick(TICK, vx, vy, vz, yaw);
        tick++;
        if (csv != null) {
            writeCsv(segment);
        }
    }

    void csvTo(PrintWriter out) {
        csv = out;
        StringBuilder h = new StringBuilder("t,segment,x,y,z,yaw,roll,pitch,speedScale,governor,margin,posture,quadruped,crawlNext,phases");
        for (int i = 0; i < planner.getLegCount(); i++) {
            h.append(",foot").append(i).append("x,foot").append(i).append("y,foot").append(i).append('z');
        }
        csv.println(h);
    }

    private void writeCsv(int segment) {
        BodyPose p = planner.getPose();
        StringBuilder s = new StringBuilder();
        s.append(String.format(Locale.ROOT, "%.2f,%d,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.3f,%.3f,%.2f,%s,%b,%d,", tick * TICK, segment,
                p.x, p.y, p.z, p.yaw, p.roll, p.pitch, planner.getSpeedScale(), planner.getGovernorScale(),
                planner.getStabilityMargin(), planner.getPosture().name(), planner.isQuadruped(), planner.getCrawlNext()));
        for (int i = 0; i < planner.getLegCount(); i++) {
            s.append(planner.getPhase(i).name().charAt(0));
        }
        for (int i = 0; i < planner.getLegCount(); i++) {
            float[] f = planner.getFootWorld(i);
            s.append(String.format(Locale.ROOT, ",%.2f,%.2f,%.2f", f[0], f[1], f[2]));
        }
        csv.println(s);
    }

    /** --limits FILE: a servoLimits message (robot.py limits) or just its data */
    static JointLimits[] limitsFrom(String text) {
        JSONObject json = JSONObject.parse(text);
        JSONObject data = json.hasKey("data") ? json.getJSONObject("data") : json;
        JSONArray legs = data.getJSONArray("legs");
        float[][] values = RobotProtocol.servoLimits(legs);
        if (values.length != RobotGeometry.LEG_COUNT) {
            throw new IllegalArgumentException("servoLimits for " + values.length + " legs, " + RobotGeometry.LEG_COUNT + " expected");
        }
        JointLimits[] limits = new JointLimits[values.length];
        for (int i = 0; i < values.length; i++) {
            float[] v = values[i];
            limits[i] = new JointLimits().set(v[0], v[1], v[2], v[3], v[4], v[5]);
        }
        return limits;
    }

    public static void main(String[] args) {
        System.exit(run(args, System.out, System.err));
    }

    static int run(String[] args, PrintStream out, PrintStream err) {
        float height = DEFAULT_HEIGHT;
        boolean quad = false, resting = false;
        String limitsArg = "sim", csvPath = null;
        List<Segment> segments = new ArrayList<>();
        try {
            for (int k = 0; k < args.length; k++) {
                String a = args[k];
                switch (a) {
                    case "-h", "--help" -> {
                        out.print(USAGE);
                        return 0;
                    }
                    case "--height" -> height = Float.parseFloat(args[++k]);
                    case "--quad" -> quad = true;
                    case "--resting" -> resting = true;
                    case "--limits" -> limitsArg = args[++k];
                    case "--csv" -> csvPath = args[++k];
                    default -> {
                        if (a.startsWith("--")) {
                            throw new IllegalArgumentException("unknown option " + a);
                        }
                        segments.add(Segment.parse(a));
                    }
                }
            }
        } catch (RuntimeException e) {
            err.println("gaitrun: " + e.getMessage() + " (-h for help)");
            return 1;
        }
        if (segments.isEmpty()) {
            err.print(USAGE);
            return 1;
        }
        JointLimits[] limits;
        try {
            limits = limitsArg.equals("sim") ? JointLimits.simulator(RobotGeometry.LEGS) : limitsFrom(Files.readString(Path.of(limitsArg)));
        } catch (IOException | RuntimeException e) {
            err.println("gaitrun: --limits " + limitsArg + ": " + e.getMessage());
            return 1;
        }
        GaitRun run = new GaitRun(limits);
        try {
            if (resting) {
                run.planner.resetResting();
            } else {
                run.planner.reset(height);
            }
        } catch (RuntimeException e) {
            err.println("gaitrun: no start pose at " + (resting ? "rest" : height + " mm") + " with these limits: " + e.getMessage());
            return 1;
        }
        try (PrintWriter csv = csvPath == null ? null : new PrintWriter(Files.newBufferedWriter(Path.of(csvPath)))) {
            if (csv != null) {
                run.csvTo(csv);
            }
            if (quad) {
                run.raiseLegs();
                if (!run.planner.isQuadruped()) {
                    err.println("gaitrun: did not get up on four legs");
                    return 1;
                }
            }
            for (int i = 0; i < segments.size(); i++) {
                out.println(run.run(i, segments.get(i)).line());
            }
        } catch (IOException e) {
            err.println("gaitrun: --csv " + csvPath + ": " + e.getMessage());
            return 1;
        }
        return 0;
    }
}
