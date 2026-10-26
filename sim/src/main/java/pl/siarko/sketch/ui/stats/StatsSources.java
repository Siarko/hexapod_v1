package pl.siarko.sketch.ui.stats;

import pl.siarko.robot.gait.GaitPlanner;
import pl.siarko.sketch.io.BlackboxFile;
import pl.siarko.sketch.io.ImuUp;
import pl.siarko.sketch.io.RobotLink;
import pl.siarko.sketch.kinematics.gait.FreeGait;
import pl.siarko.sketch.kinematics.gait.ReplayGait;
import pl.siarko.sketch.kinematics.gait.RobotGait;
import processing.data.JSONArray;
import processing.data.JSONObject;

/** Fill a StatsSnapshot from each source the 3D view can show */
public final class StatsSources {

    private StatsSources() {
    }

    /**
     * The robot live: its robotState (5 Hz) and what the simulator derives from the telemetry (speed, margin, the
     * servo model). @param state robotState's data (null: none fresh - only the link's own warnings)
     */
    public static void robot(StatsSnapshot s, RobotLink link, JSONObject state, RobotGait gait, long nowMs) {
        s.reset();
        s.source = StatsSnapshot.Source.ROBOT;
        s.timeMs = nowMs;
        if (!link.getProtocolMismatch().isEmpty()) {
            s.warnings.add(link.getProtocolMismatch());
        }
        if (state == null) {
            s.warnings.add("no state from the robot");
            return;
        }
        JSONObject off = obj(state, "servosOff");
        if (off != null) {
            s.warnings.add("SERVOS OFF: " + (off.getString("reason", "?").equals("tipped") ? "tipped over" : "tilt not held")
                    + " (" + off.getInt("angle", 0) + " deg)");
        }
        JSONArray problems = state.hasKey("problems") && !state.isNull("problems") ? state.getJSONArray("problems") : null;
        for (int i = 0; problems != null && i < problems.size(); i++) {
            s.warnings.add("ROBOT: " + problemText(problems.getString(i)));
        }
        s.controller = state.getString("controller", null);
        if (link.isControlling()) {
            if (!link.hasControl()) {
                s.warnings.add("NO CONTROL: " + (s.controller != null ? s.controller : "another remote") + " controls");
            } else {
                // in the mode the simulator asks for (walk / manual, or starting it) - else it went elsewhere by itself
                String wanted = link.isManual() ? "manual" : "walk", mode = state.getString("mode", "?");
                if (!mode.startsWith(wanted)) {
                    s.warnings.add("the robot is in " + mode + ", not " + wanted);
                }
            }
        }
        s.batteryV = num(state, "battery");
        s.batteryMinV = num(state, "batteryMin");
        s.tickMs = num(state, "loopMs");
        s.overruns = state.hasKey("overruns") ? state.getLong("overruns") : -1;
        JSONArray cpu = state.hasKey("cpu") && !state.isNull("cpu") ? state.getJSONArray("cpu") : null;
        if (cpu != null && cpu.size() >= 2) {
            s.cpu0 = cpu.getInt(0);
            s.cpu1 = cpu.getInt(1);
        }
        s.heapKb = state.getInt("heapKb", -1);
        s.heapLargestKb = state.getInt("heapLargestKb", -1);
        s.linkLateMs = link.getLinkLagMs();
        s.samplesLost = link.getDropped();
        JSONObject box = obj(state, "blackbox");
        if (box != null && box.getString("state", "").equals("recording")) {
            int marks = box.getInt("marks", 0);
            s.blackbox = "REC" + (box.hasKey("file") ? " " + box.get("file") : "") + (marks > 0 ? " #" + marks : "");
        }
        s.mode = state.getString("mode", null);
        s.posture = state.getString("posture", null);
        s.heightMm = num(state, "height");
        s.governor = num(state, "governor");
        s.tiltRollDeg = num(state, "roll");
        s.tiltPitchDeg = num(state, "pitch");
        if (gait != null) {
            s.speed = gait.getSpeed();
            s.margin = gait.getStabilityMargin();
            s.servos = gait.getServos().stats();
        }
        robotImu(s, state);
    }

    private static void robotImu(StatsSnapshot s, JSONObject state) {
        JSONObject cal = obj(state, "imuCalibration");
        String which = cal != null && cal.getBoolean("auto", false) ? " (auto)" : "";
        JSONObject imu = obj(state, "imu");
        if (imu != null) {
            float[] up = {0, 0, 1};
            if (imu.hasKey("up")) {
                JSONArray a = imu.getJSONArray("up");
                for (int i = 0; i < 3; i++) {
                    up[i] = a.getFloat(i);
                }
            }
            imu(s, up);
            s.imuLevel = !imu.getBoolean("level", false) ? "NOT levelled"
                    : imu.getBoolean("levelAuto", false) ? "levelled (auto)" : "levelled";
        }
        if (cal != null && cal.getString("state", "").equals("measuring")) {
            s.imuLevel = "levelling" + which + ", keep still";
        } else if (cal != null && cal.getString("state", "").equals("failed")) {
            s.imuLevel = "level failed" + which + ": " + cal.getString("reason", "?");
        }
        JSONObject level = obj(state, "levelling");
        if (level != null) {
            s.levelOn = true;
            s.levelRollDeg = level.getFloat("roll", 0);
            s.levelPitchDeg = level.getFloat("pitch", 0);
            s.levelLimited = level.getBoolean("limited", false);
            s.levelFrozen = level.getBoolean("frozen", false);
            s.floorRollDeg = num(level, "slopeRoll");
            s.floorPitchDeg = num(level, "slopePitch");
        }
    }

    /** A black box recording at the playhead: its tick, the system record of that second, the servo model */
    public static void recording(StatsSnapshot s, ReplayGait replay) {
        s.reset();
        s.source = StatsSnapshot.Source.RECORDING;
        BlackboxFile file = replay.getFile();
        BlackboxFile.Tick t = replay.currentTick();
        if (file == null || t == null) {
            s.noRecording = true;
            return;
        }
        s.timeMs = t.ms;
        if ((t.flags & BlackboxFile.FLAG_BATTERY_VALID) != 0) {
            s.batteryV = t.batteryV;
            s.batteryMinV = t.batteryMinV;
        }
        s.tickMs = t.workUs / 1000f;
        BlackboxFile.SystemRecord sys = systemAt(file, t.ms);
        if (sys != null) {
            s.overruns = sys.overruns;
            s.cpu0 = Math.round(100 - sys.idle[0] * 100);
            s.cpu1 = Math.round(100 - sys.idle[1] * 100);
            s.heapKb = (int) (sys.heapFree / 1024);
            s.heapLargestKb = (int) (sys.heapLargest / 1024);
            s.controller = sys.controllerName();
        }
        s.mode = t.modeName();
        if (BlackboxFile.isGaitMode(t.mode)) {
            s.posture = t.postureName();
            s.heightMm = t.pose[2];
            s.speed = replay.actualSpeed();
            if (t.hasVelocity) {
                s.speedCommanded = (float) Math.hypot(t.velocity[0], t.velocity[1]);
            }
            s.governor = t.governor;
            s.margin = t.margin;
            s.tiltRollDeg = (float) Math.toDegrees(t.roll);
            s.tiltPitchDeg = (float) Math.toDegrees(t.pitch);
        }
        if (t.hasImu) {
            imu(s, t.imuUp);
        }
        s.levelOn = (t.flags2 & BlackboxFile.FLAG2_LEVEL) != 0;
        if (replay.getServos() != null) {
            s.servos = replay.getServos().stats();
        }
    }

    /** The local simulation: the planner and the servo model (no board, no IMU) */
    public static void local(StatsSnapshot s, FreeGait gait, long nowMs) {
        s.reset();
        s.source = StatsSnapshot.Source.LOCAL;
        s.timeMs = nowMs;
        GaitPlanner p = gait.getPlanner();
        s.posture = p.getPosture().name().toLowerCase(java.util.Locale.ROOT);
        s.heightMm = p.getPose().z;
        s.speedCommanded = (float) Math.hypot(p.getCommandVx(), p.getCommandVy());
        s.speed = s.speedCommanded * p.getSpeedScale();
        s.governor = p.getGovernorScale();
        s.margin = p.getStabilityMargin();
        s.marginRequired = p.getMinStabilityMargin();
        s.tiltRollDeg = (float) Math.toDegrees(p.getPose().roll);
        s.tiltPitchDeg = (float) Math.toDegrees(p.getPose().pitch);
        s.servos = gait.getServos().stats();
    }

    /** The local Manual puppet: no gait, only its servo model (if it has one) */
    public static void localManual(StatsSnapshot s, pl.siarko.sketch.kinematics.gait.IGait gait, long nowMs) {
        s.reset();
        s.source = StatsSnapshot.Source.LOCAL;
        s.timeMs = nowMs;
        if (gait.getServos() != null) {
            s.servos = gait.getServos().stats();
        }
    }

    private static void imu(StatsSnapshot s, float[] up) {
        s.hasImu = true;
        s.imuTiltDeg = (float) Math.toDegrees(ImuUp.tilt(up));
        if (ImuUp.usable(up)) {
            s.imuRollDeg = (float) Math.toDegrees(ImuUp.roll(up));
            s.imuPitchDeg = (float) Math.toDegrees(ImuUp.pitch(up));
        }
        s.imuState = s.imuTiltDeg > 90 ? "upside down" : s.imuTiltDeg > 45 ? "tipped" : "upright";
        if (s.imuTiltDeg > 45) {
            s.warnings.add(s.imuTiltDeg > 90 ? "UPSIDE DOWN" : "TIPPED OVER");
        }
    }

    /** The system record of the second at ms (the last one not after it), null if none */
    private static BlackboxFile.SystemRecord systemAt(BlackboxFile file, long ms) {
        BlackboxFile.SystemRecord found = null;
        for (BlackboxFile.SystemRecord r : file.getSystem()) {
            if (r.ms > ms) {
                break;
            }
            found = r;
        }
        return found;
    }

    /** A robotState problem (firmware diagnostics/health.h), readable */
    public static String problemText(String code) {
        return switch (code) {
            case "lowMemory" -> "low memory";
            case "wifiStarved" -> "Wi-Fi starved of memory";
            case "wifiDown" -> "Wi-Fi access point down";
            case "sdMissing" -> "no SD card";
            case "sdErrors" -> "SD write errors";
            case "blackboxDropping" -> "black box dropping records";
            case "imu" -> "IMU missing / not levelled";
            case "batteryLow" -> "battery low";
            case "overruns" -> "slow ticks (overruns)";
            case "controllerLost" -> "controller lost";
            case "servosOff" -> "servos off";
            case "restarted" -> "it restarted (crash / power / memory)";
            default -> code;
        };
    }

    private static JSONObject obj(JSONObject o, String key) {
        return o.hasKey(key) && !o.isNull(key) ? o.getJSONObject(key) : null;
    }

    private static float num(JSONObject o, String key) {
        return o.hasKey(key) && !o.isNull(key) ? o.getFloat(key) : Float.NaN;
    }
}
