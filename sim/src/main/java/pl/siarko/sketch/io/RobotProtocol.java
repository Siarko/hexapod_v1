package pl.siarko.sketch.io;

import pl.siarko.robot.RobotGeometry;
import pl.siarko.robot.gait.Dance;
import pl.siarko.robot.gait.GaitConfig;
import pl.siarko.robot.gait.StickCommand;
import processing.data.JSONArray;
import processing.data.JSONObject;

/**
 * The firmware's remote protocol (docs/firmware.md Protocol): the messages the simulator sends, built as JSON objects,
 * and the robot's messages it reads. Pure functions - RobotProtocolTest pins them with the firmware's own examples
 * (firmware/test/test_control).
 */
public final class RobotProtocol {

    private RobotProtocol() {
    }

    // --- message types ---
    /** The robot's black box events as they happen (firmware since 2026-10-25) */
    public static final String EVENT = "event";
    public static final String HELLO = "hello", TELEMETRY = "telemetry", TAKE_CONTROL = "takeControl",
            TOKEN_FREE = "tokenFree", TOKEN_INFO = "tokenInfo", SET_MODE = "setMode", MARK = "mark",
            CONTROL_UPDATE = "controlUpdate", MANUAL_POSE = "manualPose", ROBOT_STATE = "robotState",
            SERVO_LIMITS = "servoLimits", LIMITS = "limits",
            IMU_LEVEL = "imuLevel", IMU = "imu";
    /** The robot's settings (firmware since 2026-10-27, docs/firmware.md Protocol settings*; RobotSettings) */
    public static final String SETTINGS_GET = "settingsGet", SETTINGS = "settings", SETTINGS_SET = "settingsSet",
            SETTINGS_RESULT = "settingsResult", WIFI_SCAN = "wifiScan";

    /** robotState posture names (firmware control/robotState.h) */
    public static final String RESTING = "resting", STANDING_UP = "standingUp", STANDING = "standing",
            LYING_DOWN = "lyingDown", RAISING_LEGS = "raisingLegs", LOWERING_LEGS = "loweringLegs";

    /**
     * telemetry sample: [ms, swinging, driven, x, y, z, yaw, j0..j17, roll, pitch] - x, y, z in 0.1 mm, yaw / roll /
     * pitch in 0.001 rad, joints in 0.1 deg (firmware control/telemetry.h)
     */
    static final int SAMPLE_JOINTS = 7, SAMPLE_JOINT_COUNT = RobotGeometry.LEG_COUNT * 3,
            SAMPLE_ROLL = SAMPLE_JOINTS + SAMPLE_JOINT_COUNT, SAMPLE_PITCH = SAMPLE_ROLL + 1,
            SAMPLE_IMU = SAMPLE_PITCH + 1;

    /** The robot's posture counts as up (on its legs or getting there) - taking control over must not lay it down */
    public static boolean isUp(String posture) {
        return posture.equals(STANDING) || posture.equals(STANDING_UP) || posture.equals(RAISING_LEGS)
                || posture.equals(LOWERING_LEGS);
    }

    private static String message(String type, JSONObject data) {
        JSONObject json = new JSONObject().setString("type", type);
        if (data != null) {
            json.setJSONObject("data", data);
        }
        return json.format(-1);
    }

    /** Over Wi-Fi: the simulator's control priority (serial link > simulator > other remotes) */
    public static String hello() {
        return message(HELLO, new JSONObject().setString("client", "simulator"));
    }

    public static String telemetry(boolean on) {
        return message(TELEMETRY, new JSONObject().setBoolean("on", on));
    }

    public static String takeControl() {
        return message(TAKE_CONTROL, null);
    }

    public static String tokenFree() {
        return message(TOKEN_FREE, null);
    }

    /** @param mode "walk", "manual" or "menu" */
    public static String setMode(String mode) {
        return message(SET_MODE, new JSONObject().setString("mode", mode));
    }

    /** The IMU's level calibration (the robot lying still on a level floor; robotState imuCalibration says how it went) */
    public static String imuLevel() {
        return message(IMU_LEVEL, new JSONObject());
    }

    /** The settings (the passwords too when we hold the control token) - the answer: settings */
    public static String settingsGet() {
        return message(SETTINGS_GET, new JSONObject());
    }

    /** A change (any subset, RobotSettings.changes; takes a free control token) - the answer: settingsResult, settings */
    public static String settingsSet(JSONObject values) {
        return message(SETTINGS_SET, new JSONObject().setJSONObject("values", values));
    }

    /** Scan the Wi-Fi networks around (~8 s; takes a free control token) - the answer: wifiScan */
    public static String wifiScan() {
        return message(WIFI_SCAN, new JSONObject());
    }

    /** "Mark in log": an event in the robot's black box */
    public static String mark(String text) {
        return message(MARK, new JSONObject().setString("text", text));
    }

    /** What a remote sends every 50 ms while it controls the robot in walk mode */
    public static final class ControlUpdate {
        /** Sticks -100..100: left x = turn, left y = forward, right x = sideways, right y = height */
        public int leftX, leftY, rightX, rightY;
        /** mm/s at full stick (20..160), foot lift mm (10..40) */
        public int maxSpeed = 80, stepHeight = 15;
        /** STAND UP (true) / LIE DOWN */
        public boolean active;
        public boolean tilt, quadruped, dance;
        /** DANCE tempo, beats per minute */
        public int tempo = 120;
        /** LEVEL: the robot's IMU keeps the body level (relative to gravity; the TILT stick tilts from level) */
        public boolean level;
    }

    public static String controlUpdate(ControlUpdate c, long timeMs) {
        JSONObject data = new JSONObject()
                .setJSONObject("joyLeft", new JSONObject().setInt("x", c.leftX).setInt("y", c.leftY))
                .setJSONObject("joyRight", new JSONObject().setInt("x", c.rightX).setInt("y", c.rightY))
                .setInt("maxSpeed", c.maxSpeed).setInt("stepHeight", c.stepHeight)
                .setBoolean("active", c.active).setBoolean("tilt", c.tilt).setBoolean("quadruped", c.quadruped)
                .setBoolean("dance", c.dance).setInt("tempo", c.tempo).setBoolean("level", c.level).setLong("time", timeMs);
        return message(CONTROL_UPDATE, data);
    }

    /** Manual mode: geometric joint angles of the planner legs (rad) -> 0.1 deg integers */
    public static String manualPose(float[] joints) {
        JSONArray list = new JSONArray();
        for (float j : joints) {
            list.append(Math.round(Math.toDegrees(j) * 10));
        }
        return message(MANUAL_POSE, new JSONObject().setJSONArray("joints", list));
    }

    /** One control tick of the robot (telemetry) */
    public static final class Sample {
        /** Robot millis() */
        public long ms;
        /** Bit i = planner leg i in the air / commanded this tick */
        public int swinging, driven;
        /** Body pose in the world, mm and rad */
        public float x, y, z, yaw;
        /** Body tilt, rad (firmware since 2026-10-19 - 0 from older ones) */
        public float roll, pitch;
        /** The IMU's up vector in the body frame (ImuUp; firmware since 2026-10-25, when it has a reading) */
        public final float[] imuUp = {0, 0, 1};
        public boolean hasImu;
        /** Planned geometric joint angles, planner legs in order, coxa / femur / tibia, rad */
        public final float[] joints = new float[SAMPLE_JOINT_COUNT];
    }

    public static Sample sample(JSONArray a) {
        Sample s = new Sample();
        s.ms = a.getLong(0);
        s.swinging = a.getInt(1);
        s.driven = a.getInt(2);
        s.x = a.getInt(3) / 10f;
        s.y = a.getInt(4) / 10f;
        s.z = a.getInt(5) / 10f;
        s.yaw = a.getInt(6) / 1000f;
        for (int j = 0; j < SAMPLE_JOINT_COUNT; j++) {
            s.joints[j] = (float) Math.toRadians(a.getInt(SAMPLE_JOINTS + j) / 10.0);
        }
        if (a.size() > SAMPLE_PITCH) {
            s.roll = a.getInt(SAMPLE_ROLL) / 1000f;
            s.pitch = a.getInt(SAMPLE_PITCH) / 1000f;
        }
        if (a.size() >= SAMPLE_IMU + 3) {   // the up vector, x 10000
            s.hasImu = true;
            for (int i = 0; i < 3; i++) {
                s.imuUp[i] = a.getInt(SAMPLE_IMU + i) / 10000f;
            }
        } else if (a.size() == SAMPLE_IMU + 2) {   // the firmware of 2026-10-25 morning: roll, pitch (0.001 rad)
            s.hasImu = true;
            ImuUp.fromRollPitch(a.getInt(SAMPLE_IMU) / 1000f, a.getInt(SAMPLE_IMU + 1) / 1000f, s.imuUp);
        }
        return s;
    }

    /**
     * limits (the robot's ranges, sent on connecting / on hello - firmware web/remoteMessages.h) against the simulator's
     * own copies of them (StickCommand, Dance, GaitConfig - the same portable code): what differs, "" if nothing
     */
    /**
     * The messages' format this simulator reads (firmware Remote::PROTOCOL_VERSION, sent in limits; none = 1). Raise it
     * with the firmware's: a robot with another one is warned about instead of misread (2026-10-25: a simulator built
     * before the IMU's up vector drew a 10 deg tilt as 90, the roll reversed)
     */
    public static final int PROTOCOL_VERSION = 2;

    /** limits' protocol against PROTOCOL_VERSION: "" if the same, else what to do */
    public static String protocolMismatch(JSONObject limits) {
        int robot = limits.getInt("protocol", 1);
        if (robot == PROTOCOL_VERSION) {
            return "";
        }
        return "PROTOCOL: robot " + robot + ", simulator " + PROTOCOL_VERSION
                + (robot > PROTOCOL_VERSION ? " - rebuild the simulator" : " - flash the robot's firmware");
    }

    public static String limitsDiffer(JSONObject limits) {
        GaitConfig config = new GaitConfig();
        StringBuilder diff = new StringBuilder();
        compare(diff, "axis", limits.getFloat("axis", Float.NaN), StickCommand.AXIS_MAX);
        compare(diff, "deadzone", limits.getFloat("deadzone", Float.NaN), StickCommand.DEADZONE);
        compare(diff, "speed min", at(limits, "speed", 0), StickCommand.MIN_SPEED_LIMIT);
        compare(diff, "speed max", at(limits, "speed", 1), StickCommand.MAX_SPEED);
        compare(diff, "tempo min", at(limits, "tempo", 0), Dance.MIN_BPM);
        compare(diff, "tempo max", at(limits, "tempo", 1), Dance.MAX_BPM);
        compare(diff, "yawRate", limits.getFloat("yawRate", Float.NaN), StickCommand.MAX_YAW_RATE);
        compare(diff, "heightRate", limits.getFloat("heightRate", Float.NaN), StickCommand.MAX_HEIGHT_RATE);
        compare(diff, "tilt", limits.getFloat("tilt", Float.NaN), Math.round(Math.toDegrees(StickCommand.MAX_TILT)));
        compare(diff, "height min", at(limits, "height", 0), config.restHeight);
        compare(diff, "height max", at(limits, "height", 1), config.maxBodyHeight);
        compare(diff, "quadHeight min", at(limits, "quadHeight", 0), config.quadMinHeight);
        compare(diff, "quadHeight max", at(limits, "quadHeight", 1), config.quadMaxHeight);
        compare(diff, "quadTilt", limits.getFloat("quadTilt", Float.NaN), Math.round(Math.toDegrees(config.quadWalkTilt)));
        return diff.toString();
    }

    private static float at(JSONObject json, String key, int index) {
        JSONArray list = json.getJSONArray(key);
        return list != null && index < list.size() ? list.getFloat(index) : Float.NaN;
    }

    private static void compare(StringBuilder diff, String name, float robot, float simulator) {
        if (!(Math.abs(robot - simulator) <= 1e-4f * Math.max(1, Math.abs(simulator)))) {
            diff.append(diff.length() > 0 ? ", " : "").append(name).append(' ').append(robot).append(" (simulator ")
                    .append(simulator).append(')');
        }
    }

    /** servoLimits legs: [leg][centre x3, half x3] in 0.1 deg -> rad */
    public static float[][] servoLimits(JSONArray legs) {
        float[][] out = new float[legs.size()][6];
        for (int i = 0; i < legs.size(); i++) {
            JSONArray v = legs.getJSONArray(i);
            for (int k = 0; k < 6; k++) {
                out[i][k] = (float) Math.toRadians(v.getInt(k) / 10.0);
            }
        }
        return out;
    }

    /** An event message's data as the recording's Event (the same codes, the same words) */
    public static BlackboxFile.Event event(processing.data.JSONObject data) {
        BlackboxFile.Event e = new BlackboxFile.Event();
        e.ms = data.getLong("ms", 0);
        e.code = data.getInt("code", 0);
        e.a = data.getInt("a", 0);
        e.b = data.getInt("b", 0);
        e.text = data.getString("text", "");
        return e;
    }
}
