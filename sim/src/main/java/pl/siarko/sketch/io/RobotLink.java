package pl.siarko.sketch.io;

import processing.data.JSONArray;
import processing.data.JSONObject;

import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

/**
 * The robot over the WebSocket (firmware protocol: docs/firmware.md). Always an observer: asks for the
 * telemetry (does not take the control token) and keeps the latest robotState. Optionally the controller:
 * takes the control token (the robot ignores the other remotes' commands then - the phone too) and sends
 * controlUpdate every 50 ms like the web app - only while the robot accepts it (walk mode, gait started)
 * and its state is fresh; the robot stops by itself when the commands stop for 500 ms. Giving up control
 * frees the token - the next remote to send takes it.
 * Manual (the simulator's Manual gait): the robot in its manual mode, sent the leg angles (manualPose)
 * instead of the sticks - only once the robot holds its legs and the simulator took its pose over
 * (setManualReady), never angles the simulator made up.
 * Messages arrive on the WebSocket thread, the sketch reads on its own.
 */
public class RobotLink {

    public static final int LEG_COUNT = 6;
    /** controlUpdate period, ms (the web app's) */
    private static final long CONTROL_PERIOD_MS = 50;
    /** No robotState for this long: the robot is gone (it sends every 200 ms), ms */
    private static final long STATE_TIMEOUT_MS = 1000;
    /** Telemetry samples kept until played: 10 s at the robot's 50 Hz */
    static final int MAX_QUEUED_SAMPLES = 500;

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
        /** Planned geometric joint angles, planner legs in order, coxa / femur / tibia, rad */
        public final float[] joints = new float[LEG_COUNT * 3];
    }

    private final ConnectionManager connection;
    /**
     * Telemetry not played yet - at most MAX_QUEUED_SAMPLES (the oldest dropped): nothing plays them while the robot
     * is not shown (Blackbox mode), they piled up and the model lagged by that time afterwards
     */
    private final LinkedBlockingQueue<Sample> samples = new LinkedBlockingQueue<>(MAX_QUEUED_SAMPLES);
    private volatile JSONObject state;
    /** The robot's servo travel (servoLimits) - see getServoLimits */
    private volatile float[][] servoLimits;
    private volatile long stateReceivedMs;
    private volatile long dropped;
    private volatile long samplesReceived;

    private volatile boolean controlling = false;
    /** tokenInfo: 1 = we hold the control token, 0 = another remote, -1 = nobody */
    private volatile int token = -1;
    private volatile boolean active = false;
    private volatile int leftX, leftY, rightX, rightY;
    private volatile int maxSpeed = 80, stepHeight = 15;
    /** Stick mode TILT: the right stick tilts the body (the firmware maps it) */
    private volatile boolean tilt = false;
    /** 4 LEGS: the front legs up, walking on four (firmware since 2026-10-22) */
    private volatile boolean quadruped = false;
    /** DANCE on four legs and its tempo, beats per minute (firmware since 2026-10-22) */
    private volatile boolean dance = false;
    private volatile int tempo = 120;
    /** The simulator's Manual gait is selected: the robot should be in its manual mode */
    private volatile boolean manual = false;
    /** The robot follows the simulator's mode (walk / manual) - not while the simulator shows recordings */
    private volatile boolean followMode = true;
    /** The manual angles started from the robot's own - they may be sent */
    private volatile boolean manualReady = false;
    private final float[] manualJoints = new float[LEG_COUNT * 3];
    /** Sends controlUpdate / manualPose every CONTROL_PERIOD_MS */
    private final ScheduledExecutorService timer;

    public RobotLink(ConnectionManager connection) {
        this.connection = connection;
        timer = Executors.newSingleThreadScheduledExecutor(runnable -> {
            Thread thread = new Thread(runnable, "robot-control");
            thread.setDaemon(true);
            return thread;
        });
        timer.scheduleAtFixedRate(this::sendControl, CONTROL_PERIOD_MS, CONTROL_PERIOD_MS, TimeUnit.MILLISECONDS);
    }

    /** Stops the control timer (the GUI's link lives as long as the app; a CLI session ends) */
    public void close() {
        timer.shutdownNow();
    }

    /** Just connected: ask for the telemetry */
    public void onConnected() {
        state = null;
        token = -1;
        samples.clear();
        // first: over Wi-Fi the simulator's control priority (serial link > simulator > other remotes)
        connection.sendText("{\"type\":\"hello\",\"data\":{\"client\":\"simulator\"}}");
        connection.sendText("{\"type\":\"telemetry\",\"data\":{\"on\":true}}");
        manualReady = false;
        if (controlling) {
            connection.sendText("{\"type\":\"takeControl\"}");
            if (followMode) {
                sendMode();   // after takeControl: only the token holder may switch it
            }
        }
    }

    /** The connection went away: nothing of the robot's is current (the checkboxes - controlling, active - stay) */
    public void onDisconnected() {
        state = null;
        servoLimits = null;
        token = -1;
        samples.clear();
        manualReady = false;
    }

    /** A JSON message from the robot */
    public void handle(JSONObject json) {
        String type = json.getString("type", "");
        // tokenInfo / robotState / telemetry carry an object; others (blackboxList: an array) are not ours
        Object raw = json.hasKey("data") ? json.get("data") : null;
        if (!(raw instanceof JSONObject data)) {
            return;
        }
        if (type.equals("tokenInfo")) {
            token = data.getInt("token", -1);
        } else if (type.equals("robotState")) {
            // time first: a reader seeing the new state (volatile) sees its time too
            stateReceivedMs = System.currentTimeMillis();
            state = data;
        } else if (type.equals("servoLimits")) {
            servoLimits = parseServoLimits(data.getJSONArray("legs"));
        } else if (type.equals("telemetry")) {
            dropped = data.getLong("dropped", 0);
            JSONArray list = data.getJSONArray("samples");
            for (int k = 0; k < list.size(); k++) {
                Sample sample = parseSample(list.getJSONArray(k));
                while (!samples.offer(sample)) {
                    samples.poll();
                }
                samplesReceived++;
            }
        }
    }

    /** servoLimits: [leg][centre x3, half x3] in 0.1 deg -> rad */
    static float[][] parseServoLimits(JSONArray legs) {
        float[][] out = new float[legs.size()][6];
        for (int i = 0; i < legs.size(); i++) {
            JSONArray v = legs.getJSONArray(i);
            for (int k = 0; k < 6; k++) {
                out[i][k] = (float) Math.toRadians(v.getInt(k) / 10.0);
            }
        }
        return out;
    }

    /** The robot's servo travel (servoLimits, planner legs: centre x3, half x3, rad), null if unknown / disconnected */
    public float[][] getServoLimits() {
        return servoLimits;
    }

    static Sample parseSample(JSONArray a) {
        Sample s = new Sample();
        s.ms = a.getLong(0);
        s.swinging = a.getInt(1);
        s.driven = a.getInt(2);
        s.x = a.getInt(3) / 10f;
        s.y = a.getInt(4) / 10f;
        s.z = a.getInt(5) / 10f;
        s.yaw = a.getInt(6) / 1000f;
        for (int j = 0; j < s.joints.length; j++) {
            s.joints[j] = (float) Math.toRadians(a.getInt(7 + j) / 10.0);
        }
        if (a.size() >= 7 + s.joints.length + 2) {
            s.roll = a.getInt(7 + s.joints.length) / 1000f;
            s.pitch = a.getInt(8 + s.joints.length) / 1000f;
        }
        return s;
    }

    /** The next telemetry sample in order, null if none */
    public Sample pollSample() {
        return samples.poll();
    }

    /** Drop the samples not played yet - while the robot is not shown nothing plays them */
    public void discardSamples() {
        samples.clear();
    }

    public boolean isConnected() {
        return connection.isConnected();
    }

    /**
     * The last robotState if it arrived recently, else null - one read of `state` (another thread sets it: reading it
     * twice could give null the second time... or not null after a null check)
     */
    private JSONObject freshState() {
        JSONObject s = state;
        return s != null && System.currentTimeMillis() - stateReceivedMs < STATE_TIMEOUT_MS ? s : null;
    }

    /** robotState arrived recently */
    public boolean isStateFresh() {
        return freshState() != null;
    }

    /** The robot takes the sticks and STAND UP / LIE DOWN (walk mode, gait started) */
    public boolean accepts() {
        JSONObject s = freshState();
        return isConnected() && s != null && s.getBoolean("accepts", false);
    }

    private boolean isUp(JSONObject s) {
        String posture = s.getString("posture", "");
        return posture.equals("standing") || posture.equals("standingUp") || posture.equals("raisingLegs")
                || posture.equals("loweringLegs");
    }

    /**
     * Become the controller (or not). Starts with the robot's posture as it is - taking over a standing
     * robot must not make it lie down.
     */
    public void setControlling(boolean on) {
        JSONObject s = state;
        active = s != null && isUp(s);
        quadruped = s != null && s.getBoolean("quadruped", false);
        controlling = on;
        if (!isConnected()) {
            return;
        }
        if (on) {
            connection.sendText("{\"type\":\"takeControl\"}");
            // the robot goes into the simulator's mode, also from its menu (walk / manual start after 1 s,
            // like picked on the board; user 2026-10-19: ticking Control robot left it in the menu before)
            if (followMode) {
                sendMode();
            }
        } else if (token == 1) {
            connection.sendText("{\"type\":\"tokenFree\"}");
        }
    }

    /**
     * The simulator's gait choice: Manual = the robot's manual mode, else walk. Switches the robot when
     * controlling it (also from its menu - an explicit choice).
     */
    public void setManual(boolean manual) {
        this.manual = manual;
        manualReady = false;
        if (controlling && isConnected() && followMode) {
            sendMode();
        }
    }

    /** false while the simulator shows recordings (mode Blackbox): the robot's mode is left alone */
    public void setFollowMode(boolean followMode) {
        this.followMode = followMode;
    }

    public boolean isManual() {
        return manual;
    }

    private void sendMode() {
        connection.sendText("{\"type\":\"setMode\",\"data\":{\"mode\":\"" + (manual ? "manual" : "walk") + "\"}}");
    }

    /** The robot's mode (robotState), "" if unknown */
    public String getMode() {
        JSONObject s = freshState();
        return s == null ? "" : s.getString("mode", "");
    }

    /** The robot is in manual mode and holds its legs (posed) - its pose can be taken over */
    public boolean isRobotHolding() {
        JSONObject s = freshState();
        return s != null && s.getString("mode", "").equals("manual") && s.getBoolean("holding", false);
    }

    public boolean isManualReady() {
        return manualReady;
    }

    /** The manual angles were taken over from the robot - send them from now on */
    public void setManualReady(boolean ready) {
        manualReady = ready;
    }

    /** The simulator's manual angles (planner legs, coxa / femur / tibia, rad) - sent every 50 ms */
    public void setManualPose(float[] joints) {
        synchronized (manualJoints) {
            System.arraycopy(joints, 0, manualJoints, 0, manualJoints.length);
        }
    }

    public void copyManualPose(float[] out) {
        synchronized (manualJoints) {
            System.arraycopy(manualJoints, 0, out, 0, manualJoints.length);
        }
    }

    /** "Mark in log": an event in the robot's black box (anyone may) */
    public void markInLog() {
        markInLog("simulator");
    }

    public void markInLog(String text) {
        if (isConnected()) {
            JSONObject data = new JSONObject().setString("text", text);
            connection.sendText(new JSONObject().setString("type", "mark").setJSONObject("data", data).format(-1));
        }
    }

    /** Take the control token (refused if a client of a higher priority holds it - the answer is a tokenInfo) */
    public void takeControl() {
        connection.sendText("{\"type\":\"takeControl\"}");
    }

    /** Give the control token up (only the holder can) */
    public void freeControl() {
        connection.sendText("{\"type\":\"tokenFree\"}");
    }

    /** Switch the robot: "walk", "manual" or "menu" (the token holder only) */
    public void requestMode(String mode) {
        JSONObject data = new JSONObject().setString("mode", mode);
        connection.sendText(new JSONObject().setString("type", "setMode").setJSONObject("data", data).format(-1));
    }

    /** The last robotState if it arrived recently, else null */
    public JSONObject getState() {
        return freshState();
    }

    /** tokenInfo: 1 = we hold the control token, 0 = another client, -1 = nobody */
    public int getToken() {
        return token;
    }

    /** The black box: "REC 42 #3" (recording file 42, 3 marks), "" if not recording */
    public String describeBlackbox() {
        JSONObject s = freshState();
        if (s == null || !s.hasKey("blackbox")) {
            return "";
        }
        JSONObject b = s.getJSONObject("blackbox");
        if (!b.getString("state", "").equals("recording")) {
            return "";
        }
        int marks = b.getInt("marks", 0);
        return " REC" + (marks > 0 ? " #" + marks : "");
    }

    /** The robot listens to our commands (we hold the control token) */
    public boolean hasControl() {
        return token == 1;
    }

    public boolean isControlling() {
        return controlling;
    }

    /** STAND UP / LIE DOWN */
    public void toggleActive() {
        active = !active;
    }

    public boolean isActive() {
        return active;
    }

    /** Sticks -100..100 like the web app: left x = turn, left y = forward, right x = sideways, right y = height */
    public void setSticks(float leftX, float leftY, float rightX, float rightY) {
        this.leftX = Math.round(leftX);
        this.leftY = Math.round(leftY);
        this.rightX = Math.round(rightX);
        this.rightY = Math.round(rightY);
    }

    public void setTilt(boolean tilt) {
        this.tilt = tilt;
    }

    public void setDance(boolean dance) {
        this.dance = dance;
    }

    public void setTempo(float tempo) {
        this.tempo = Math.round(tempo);
    }

    public void setQuadruped(boolean quadruped) {
        this.quadruped = quadruped;
    }

    /** What is sent: 4 LEGS on (taken over from the robot when control starts) */
    public boolean isQuadruped() {
        return quadruped;
    }

    public void setMaxSpeed(float maxSpeed) {
        this.maxSpeed = Math.round(maxSpeed);
    }

    public void setStepHeight(float stepHeight) {
        this.stepHeight = Math.round(stepHeight);
    }

    private void sendControl() {
        try {
            if (!controlling || !isConnected() || !isStateFresh()) {
                return;
            }
            if (manual) {
                if (manualReady && isRobotHolding()) {
                    StringBuilder sb = new StringBuilder("{\"type\":\"manualPose\",\"data\":{\"joints\":[");
                    synchronized (manualJoints) {
                        for (int j = 0; j < manualJoints.length; j++) {
                            sb.append(j > 0 ? "," : "").append(Math.round(Math.toDegrees(manualJoints[j]) * 10));
                        }
                    }
                    connection.sendText(sb.append("]}}").toString());
                }
                return;
            }
            // nothing while the robot can't take it - no stale stand up / lie down when it gets there
            if (!accepts()) {
                return;
            }
            connection.sendText(String.format(
                    "{\"type\":\"controlUpdate\",\"data\":{\"joyLeft\":{\"x\":%d,\"y\":%d},\"joyRight\":{\"x\":%d,\"y\":%d},"
                            + "\"maxSpeed\":%d,\"stepHeight\":%d,\"active\":%b,\"tilt\":%b,\"quadruped\":%b,\"dance\":%b,\"tempo\":%d,\"time\":%d}}",
                    leftX, leftY, rightX, rightY, maxSpeed, stepHeight, active, tilt, quadruped, dance, tempo,
                    System.currentTimeMillis()));
        } catch (RuntimeException e) {
            // the timer thread must survive a failed send
            System.err.println("controlUpdate not sent: " + e);
        }
    }

    /** One line about the robot for the panel */
    public String describe() {
        if (!isConnected()) {
            return "Robot: not connected";
        }
        JSONObject s = freshState();
        if (s == null) {
            return "Robot: no state";
        }
        StringBuilder sb = new StringBuilder(s.getString("mode", "?"));
        if (s.hasKey("posture")) {
            sb.append(' ').append(s.getString("posture")).append(" h").append(Math.round(s.getFloat("height", 0)));
        }
        if (!s.isNull("battery")) {
            sb.append(String.format(" %.2fV", s.getFloat("battery", 0)));
        }
        sb.append(String.format(" %.0fms", s.getFloat("loopMs", 0)));
        if (s.hasKey("governor") && s.getFloat("governor", 1) < 0.97f) {
            sb.append(String.format(" gov %.0f%%", s.getFloat("governor", 1) * 100));
        }
        if (dropped > 0) {
            sb.append(" lost ").append(dropped);
        }
        // Control robot ticked but refused: a client of a higher priority (or the same, it took it later) controls
        if (controlling && token != 1) {
            sb.append(" | ").append(s.getString("controller", "?")).append(" controls");
        }
        return sb.toString();
    }

    /** Telemetry samples waiting to be played */
    public int getSamplesQueued() {
        return samples.size();
    }

    public long getSamplesReceived() {
        return samplesReceived;
    }
}
