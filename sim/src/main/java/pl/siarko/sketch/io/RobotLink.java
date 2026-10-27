package pl.siarko.sketch.io;

import pl.siarko.sketch.Config;
import processing.data.JSONArray;
import processing.data.JSONObject;

import java.util.concurrent.LinkedBlockingQueue;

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
 * Messages arrive on the WebSocket thread, the sketch reads on its own. The messages themselves: RobotProtocol; the
 * sending every 50 ms: ControlSender (its thread starts with the first control).
 */
public class RobotLink {

    /** No robotState for this long: the robot is gone (it sends every 200 ms), ms */
    private static final long STATE_TIMEOUT_MS = 1000;
    /** Telemetry samples kept until played: 10 s at the robot's 50 Hz */
    static final int MAX_QUEUED_SAMPLES = 500;
    /** The link lag is shown from this much, ms - below it is the normal Wi-Fi jitter (the playback waits 150 ms) */
    static final long LINK_LAG_SHOWN_MS = 100;

    private final ConnectionManager connection;
    /**
     * Telemetry not played yet - at most MAX_QUEUED_SAMPLES (the oldest dropped): nothing plays them while the robot
     * is not shown (Blackbox mode), they piled up and the model lagged by that time afterwards
     */
    private final LinkedBlockingQueue<RobotProtocol.Sample> samples = new LinkedBlockingQueue<>(MAX_QUEUED_SAMPLES);
    private volatile JSONObject state;
    /** The robot's servo travel (servoLimits) - see getServoLimits */
    private volatile float[][] servoLimits;
    /** The robot's ranges (limits: speed, step height, tempo, heights...) - see getLimits */
    private volatile JSONObject limits;
    /** RobotProtocol.protocolMismatch of the robot's limits, "" = the same (or not known yet) */
    private volatile String protocolMismatch = "";
    private volatile long stateReceivedMs;
    private volatile long dropped;
    private volatile long samplesReceived;
    /** How late the telemetry arrives (link lag) */
    private final LinkLag linkLag = new LinkLag();
    private volatile long linkLagMs;

    /** The robot's settings (settings), null = not asked yet / disconnected */
    private volatile RobotSettings settings;
    /** The last settingsResult and when it came, ms */
    private volatile JSONObject settingsResult;
    private volatile long settingsResultMs;
    /** The last wifiScan's networks [{name, rssi, secured}] (null = none yet) and whether it failed */
    private volatile JSONArray wifiNetworks;
    private volatile boolean wifiScanFailed;
    private volatile long wifiScanMs;

    private volatile boolean controlling = false;
    /** tokenInfo: 1 = we hold the control token, 0 = another remote, -1 = nobody */
    private volatile int token = -1;
    /** The simulator's Manual gait is selected: the robot should be in its manual mode */
    private volatile boolean manual = false;
    /** The robot follows the simulator's mode (walk / manual) - not while the simulator shows recordings */
    private volatile boolean followMode = true;
    /** The manual angles started from the robot's own - they may be sent */
    private volatile boolean manualReady = false;
    /** Sends controlUpdate / manualPose every 50 ms while controlling (sticks, buttons, manual angles) */
    private final ControlSender sender;

    public RobotLink(ConnectionManager connection) {
        this.connection = connection;
        this.sender = new ControlSender(this, connection);
    }

    /** Stops the control timer (the GUI's link lives as long as the app; a CLI session ends) */
    public void close() {
        sender.close();
    }

    /** The log panel's lines (LogControls drains them on the draw thread; the link's thread adds), at most LOG_KEPT */
    private final java.util.concurrent.ConcurrentLinkedQueue<LogEntry> log = new java.util.concurrent.ConcurrentLinkedQueue<>();
    private static final int LOG_KEPT = 500;

    /** A line for the log panel (the simulator's own: the link, errors) */
    public void note(String text, LogEntry.Level level) {
        log.offer(new LogEntry(System.currentTimeMillis(), -1, text, level));
        while (log.size() > LOG_KEPT) {
            log.poll();
        }
    }

    /** The next log line, null if none */
    public LogEntry pollLog() {
        return log.poll();
    }

    /** Just connected: ask for the telemetry */
    public void onConnected() {
        note("connected", LogEntry.Level.GOOD);
        state = null;
        token = -1;
        samples.clear();
        linkLag.reset();
        linkLagMs = 0;
        // first: over Wi-Fi the simulator's control priority (serial link > simulator > other remotes)
        connection.sendText(RobotProtocol.hello());
        connection.sendText(RobotProtocol.telemetry(true));
        manualReady = false;
        if (controlling) {
            connection.sendText(RobotProtocol.takeControl());
            if (followMode) {
                sendMode();   // after takeControl: only the token holder may switch it
            }
        }
    }

    /** The telemetry on / off (off while a black box recording downloads: only one of them at a time - user) */
    public void setTelemetry(boolean on) {
        connection.sendText(RobotProtocol.telemetry(on));
    }

    /** The connection went away: nothing of the robot's is current (the checkboxes - controlling, active - stay) */
    public void onDisconnected() {
        if (state != null || token != -1) {
            note("disconnected", LogEntry.Level.WARN);
        }
        state = null;
        settings = null;
        settingsResult = null;
        wifiNetworks = null;
        servoLimits = null;
        limits = null;
        protocolMismatch = "";
        token = -1;
        samples.clear();
        linkLag.reset();
        linkLagMs = 0;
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
        if (type.equals(RobotProtocol.TOKEN_INFO)) {
            int was = token;
            token = data.getInt("token", -1);
            if (token != was) {
                note(token == 1 ? "control: this simulator" : token == 0 ? "control: another remote" : "control: nobody",
                        LogEntry.Level.INFO);
            }
        } else if (type.equals(RobotProtocol.EVENT)) {
            BlackboxFile.Event e = RobotProtocol.event(data);
            if (!LogEntry.hidden(e)) {
                log.offer(LogEntry.of(e, System.currentTimeMillis()));
                while (log.size() > LOG_KEPT) {
                    log.poll();
                }
            }
        } else if (type.equals(RobotProtocol.ROBOT_STATE)) {
            // time first: a reader seeing the new state (volatile) sees its time too
            stateReceivedMs = System.currentTimeMillis();
            state = data;
        } else if (type.equals(RobotProtocol.SERVO_LIMITS)) {
            servoLimits = RobotProtocol.servoLimits(data.getJSONArray("legs"));
        } else if (type.equals(RobotProtocol.LIMITS)) {
            limits = data;
            protocolMismatch = RobotProtocol.protocolMismatch(data);
            if (!protocolMismatch.isEmpty()) {
                System.err.println("The robot speaks another protocol: " + protocolMismatch);
                note(protocolMismatch, LogEntry.Level.ERROR);
            }
            String diff = RobotProtocol.limitsDiffer(data);
            if (!diff.isEmpty()) {
                System.err.println("The robot's limits differ from the simulator's (another firmware?): " + diff);
            }
        } else if (type.equals(RobotProtocol.SETTINGS)) {
            settings = RobotSettings.of(data);
        } else if (type.equals(RobotProtocol.SETTINGS_RESULT)) {
            settingsResultMs = System.currentTimeMillis();
            settingsResult = data;
            if (!data.getBoolean("ok", false)) {
                String key = data.getString("key", "");
                note("settings refused: " + (key.isEmpty() ? "" : key + ": ") + data.getString("error", ""), LogEntry.Level.WARN);
            } else {
                note(data.getBoolean("wifiRestart", false) ? "settings saved, the robot's Wi-Fi restarts" : "settings saved",
                        LogEntry.Level.INFO);
            }
        } else if (type.equals(RobotProtocol.WIFI_SCAN)) {
            wifiScanFailed = !data.getString("state", "").equals("done");
            wifiScanMs = System.currentTimeMillis();
            wifiNetworks = data.getJSONArray("networks");
        } else if (type.equals(RobotProtocol.IMU)) {
            addImuSamples(data.getJSONArray("samples"));
        } else if (type.equals(RobotProtocol.TELEMETRY)) {
            dropped = data.getLong("dropped", 0);
            JSONArray list = data.getJSONArray("samples");
            RobotProtocol.Sample sample = null;
            for (int k = 0; k < list.size(); k++) {
                sample = RobotProtocol.sample(list.getJSONArray(k));
                while (!samples.offer(sample)) {
                    samples.poll();
                }
                samplesReceived++;
            }
            if (sample != null) {
                linkLag.onSample(System.currentTimeMillis(), sample.ms);
                linkLagMs = linkLag.getLagMs();
            }
        }
    }

    /** The robot's ranges (limits message, docs/firmware.md Protocol), null if not received / disconnected */
    /** "" if the robot speaks this simulator's protocol (or it is not known yet), else the warning */
    public String getProtocolMismatch() {
        return isConnected() ? protocolMismatch : "";
    }

    public JSONObject getLimits() {
        return limits;
    }

    /** The robot's servo travel (servoLimits, planner legs: centre x3, half x3, rad), null if unknown / disconnected */
    public float[][] getServoLimits() {
        return servoLimits;
    }

    /** How much later than at its best the last telemetry arrived, ms (see LinkLag) */
    public long getLinkLagMs() {
        return linkLagMs;
    }

    /** The next telemetry sample in order, null if none */
    public RobotProtocol.Sample pollSample() {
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

    /**
     * Become the controller (or not). Starts with the robot's posture as it is - taking over a standing
     * robot must not make it lie down.
     */
    public void setControlling(boolean on) {
        JSONObject s = state;
        sender.update(c -> {
            c.active = s != null && RobotProtocol.isUp(s.getString("posture", ""));
            c.quadruped = s != null && s.getBoolean("quadruped", false);
        });
        controlling = on;
        if (on) {
            sender.start();
        }
        if (!isConnected()) {
            return;
        }
        if (on) {
            connection.sendText(RobotProtocol.takeControl());
            // the robot goes into the simulator's mode, also from its menu (walk / manual start after 1 s,
            // like picked on the board; user 2026-10-19: ticking Control robot left it in the menu before)
            if (followMode) {
                sendMode();
            }
        } else if (token == 1) {
            connection.sendText(RobotProtocol.tokenFree());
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
        connection.sendText(RobotProtocol.setMode(manual ? "manual" : "walk"));
    }

    /** The robot's mode (robotState), "" if unknown */
    public String getMode() {
        JSONObject s = freshState();
        return s == null ? "" : s.getString("mode", "");
    }

    /** The robot drives its servos (walk / manual, their start delay too) - it sends the telemetry */
    public boolean isRobotDriving() {
        String mode = getMode();
        return mode.equals("walk") || mode.equals("manual") || mode.equals("walkStarting") || mode.equals("manualStarting");
    }

    /**
     * Controlling, the robot left walk / manual by itself (the tip guard cut its servos, PRESS held, the controller
     * lost): only a click takes it back (resume) - never automatically, the servos would come on unasked
     */
    public boolean canResume() {
        return controlling && isConnected() && getMode().equals("menu");
    }

    /** Back to walk / manual (as the mode list says) - the robot refuses it while it lies tipped over */
    public void resume() {
        if (canResume()) {
            sendMode();
        }
    }

    /**
     * What the robot does when it does not drive its servos, for the view's label: "robot in the MENU - SERVOS OFF:
     * tipped over (55 deg)"; "" while it walks / poses (or no state)
     */
    public String describeIdle() {
        JSONObject s = freshState();
        if (s == null || isRobotDriving()) {
            return "";
        }
        String text = "robot in the " + s.getString("mode", "?").toUpperCase(java.util.Locale.ROOT);
        JSONObject off = s.hasKey("servosOff") ? s.getJSONObject("servosOff") : null;
        if (off != null) {
            text += " - SERVOS OFF: " + (off.getString("reason", "").equals("tipped") ? "tipped over" : "tilt not held")
                    + " (" + off.getInt("angle", 0) + " deg)";
        }
        return text;
    }

    /**
     * The robot's imu messages (firmware: the servos not driven - no telemetry then): its up vector a control tick,
     * played back IMU_PLAYBACK_MS late (a batch comes every 100 ms) - smooth, unlike robotState's 5 a second
     */
    private static final int IMU_RING = 64;
    private static final long IMU_PLAYBACK_MS = 150;
    /** No imu message for this long: none (robotState's then) */
    private static final long IMU_STALE_MS = 500;
    private final long[] imuMs = new long[IMU_RING];
    private final float[][] imuUps = new float[IMU_RING][3];
    private int imuCount = 0, imuNext = 0;
    private long imuNewestMs = 0, imuArrivedAt = 0;

    private synchronized void addImuSamples(JSONArray samples) {
        for (int k = 0; k < samples.size(); k++) {
            JSONArray a = samples.getJSONArray(k);
            imuMs[imuNext] = a.getLong(0);
            for (int i = 0; i < 3; i++) {
                imuUps[imuNext][i] = a.getInt(1 + i) / 10000f;
            }
            imuNewestMs = imuMs[imuNext];
            imuNext = (imuNext + 1) % IMU_RING;
            imuCount = Math.min(imuCount + 1, IMU_RING);
        }
        imuArrivedAt = System.currentTimeMillis();
    }

    /**
     * The IMU's up vector played back: the sample of the robot's time IMU_PLAYBACK_MS behind its newest (moved on by
     * the local clock since it came), into out; false without a recent imu message
     */
    public synchronized boolean liveImuUp(long nowMs, float[] out) {
        if (imuCount == 0 || nowMs - imuArrivedAt > IMU_STALE_MS) {
            return false;
        }
        long target = imuNewestMs + (nowMs - imuArrivedAt) - IMU_PLAYBACK_MS;
        int best = -1;
        for (int k = 0; k < imuCount; k++) {
            int at = Math.floorMod(imuNext - 1 - k, IMU_RING);   // newest first
            best = at;
            if (imuMs[at] <= target) {
                break;
            }
        }
        System.arraycopy(imuUps[best], 0, out, 0, 3);
        return true;
    }

    /** The IMU's up vector from robotState (live also in the menu, where no telemetry comes), null without one */
    public float[] getStateImuUp() {
        JSONObject s = freshState();
        JSONObject imu = s != null && s.hasKey("imu") && !s.isNull("imu") ? s.getJSONObject("imu") : null;
        return imu != null ? imuUp(imu) : null;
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
        sender.setManualPose(joints);
    }

    public void copyManualPose(float[] out) {
        sender.copyManualPose(out);
    }

    /** "Mark in log": an event in the robot's black box (anyone may) */
    public void markInLog() {
        markInLog("simulator");
    }

    public void markInLog(String text) {
        if (isConnected()) {
            connection.sendText(RobotProtocol.mark(text));
        }
    }

    /** Take the control token (refused if a client of a higher priority holds it - the answer is a tokenInfo) */
    public void takeControl() {
        connection.sendText(RobotProtocol.takeControl());
    }

    /** Give the control token up (only the holder can) */
    public void freeControl() {
        connection.sendText(RobotProtocol.tokenFree());
    }

    /** Switch the robot: "walk", "manual" or "menu" (the token holder only) */
    public void requestMode(String mode) {
        connection.sendText(RobotProtocol.setMode(mode));
    }

    /** Ask for the robot's settings (the answer: getSettings) */
    public void requestSettings() {
        if (isConnected()) {
            connection.sendText(RobotProtocol.settingsGet());
        }
    }

    /** Change settings (RobotSettings.changes) - the answer: getSettingsResult, then fresh getSettings */
    public void changeSettings(JSONObject changes) {
        if (isConnected()) {
            connection.sendText(RobotProtocol.settingsSet(changes));
        }
    }

    /** Scan the Wi-Fi networks around the robot (the answer after ~8 s: getWifiNetworks) */
    public void scanWifi() {
        if (isConnected()) {
            connection.sendText(RobotProtocol.wifiScan());
        }
    }

    public RobotSettings getSettings() {
        return settings;
    }

    /** {ok, key, error, wifiRestart} of the last change, null = none */
    public JSONObject getSettingsResult() {
        return settingsResult;
    }

    public long getSettingsResultMs() {
        return settingsResultMs;
    }

    /** The last scan's networks [{name, rssi, secured}], strongest first; null = no scan yet */
    public JSONArray getWifiNetworks() {
        return wifiNetworks;
    }

    public boolean isWifiScanFailed() {
        return wifiScanFailed;
    }

    /** When the last scan's answer came, ms (0 = none) */
    public long getWifiScanMs() {
        return wifiScanMs;
    }

    /** The IMU's level calibration (the robot lying still on a level floor) */
    public void calibrateImu() {
        connection.sendText(RobotProtocol.imuLevel());
    }

    /** robotState imu.up (firmware since 2026-10-25 afternoon; that morning: roll / pitch only) */
    private static float[] imuUp(JSONObject imu) {
        float[] up = {0, 0, 1};
        if (imu.hasKey("up")) {
            processing.data.JSONArray a = imu.getJSONArray("up");
            for (int i = 0; i < 3; i++) {
                up[i] = a.getFloat(i);
            }
        } else {
            ImuUp.fromRollPitch((float) Math.toRadians(imu.getFloat("roll", 0)), (float) Math.toRadians(imu.getFloat("pitch", 0)), up);
        }
        return up;
    }

    /** The last robotState if it arrived recently, else null */
    public JSONObject getState() {
        return freshState();
    }

    /** tokenInfo: 1 = we hold the control token, 0 = another client, -1 = nobody */
    public int getToken() {
        return token;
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
        sender.update(c -> c.active = !c.active);
    }

    public boolean isActive() {
        return sender.read(c -> c.active);
    }

    /** Sticks -100..100 like the web app: left x = turn, left y = forward, right x = sideways, right y = height */
    public void setSticks(float leftX, float leftY, float rightX, float rightY) {
        sender.update(c -> {
            c.leftX = Math.round(leftX);
            c.leftY = Math.round(leftY);
            c.rightX = Math.round(rightX);
            c.rightY = Math.round(rightY);
        });
    }

    /** Stick mode TILT: the right stick tilts the body (the firmware maps it) */
    public void setTilt(boolean tilt) {
        sender.update(c -> c.tilt = tilt);
    }

    /** DANCE on four legs (firmware since 2026-10-22) */
    public void setDance(boolean dance) {
        sender.update(c -> c.dance = dance);
    }

    /** @param tempo the dance's beats per minute */
    public void setTempo(float tempo) {
        sender.update(c -> c.tempo = Math.round(tempo));
    }

    /** 4 LEGS: the front legs up, walking on four (firmware since 2026-10-22) */
    /** LEVEL: the robot's IMU keeps the body level (sent with every controlUpdate) */
    public void setLevel(boolean level) {
        sender.update(c -> c.level = level);
    }

    public void setQuadruped(boolean quadruped) {
        sender.update(c -> c.quadruped = quadruped);
    }

    /** What is sent: 4 LEGS on (taken over from the robot when control starts) */
    public boolean isQuadruped() {
        return sender.read(c -> c.quadruped);
    }

    public void setMaxSpeed(float maxSpeed) {
        sender.update(c -> c.maxSpeed = Math.round(maxSpeed));
    }

    public void setStepHeight(float stepHeight) {
        sender.update(c -> c.stepHeight = Math.round(stepHeight));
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
        StringBuilder sb = new StringBuilder(protocolMismatch.isEmpty() ? "" : protocolMismatch + " | ");
        JSONObject off = s.hasKey("servosOff") ? s.getJSONObject("servosOff") : null;
        if (off != null) {   // cut by the robot's tip guard: until walk / manual is picked again
            sb.append("SERVOS OFF: ").append(off.getString("reason", "?").equals("tipped") ? "tipped over" : "tilt not held")
                    .append(" (").append(off.getInt("angle", 0)).append(" deg) | ");
        }
        sb.append(s.getString("mode", "?"));
        if (s.hasKey("posture")) {
            sb.append(' ').append(s.getString("posture")).append(" h").append(Math.round(s.getFloat("height", 0)));
        }
        if (!s.isNull("battery")) {
            sb.append(String.format(" %.2fV", s.getFloat("battery", 0)));
        }
        sb.append(String.format(" %.0fms", s.getFloat("loopMs", 0)));
        // the IMU's measured tilt (firmware since 2026-10-25): roll > 0 = the right side down, pitch > 0 = the front up
        JSONObject imu = s.hasKey("imu") && !s.isNull("imu") ? s.getJSONObject("imu") : null;
        if (imu != null) {
            float[] up = imuUp(imu);
            sb.append(String.format(java.util.Locale.ROOT, " imu %.0f", Math.toDegrees(ImuUp.tilt(up))));
        }
        if (s.hasKey("governor") && s.getFloat("governor", 1) < Config.GOVERNOR_SHOWN_BELOW) {
            sb.append(String.format(" gov %.0f%%", s.getFloat("governor", 1) * 100));
        }
        if (dropped > 0) {
            sb.append(" lost ").append(dropped);
        }
        // the telemetry later than at its best: the robot seconds behind once (cleanup B25)
        if (linkLagMs >= LINK_LAG_SHOWN_MS) {
            sb.append(" late ").append(linkLagMs).append("ms");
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

    /** Telemetry samples the robot lost since its boot (its queue was full) */
    public long getDropped() {
        return dropped;
    }

    public long getSamplesReceived() {
        return samplesReceived;
    }
}
