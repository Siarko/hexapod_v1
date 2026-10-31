package pl.siarko.cli.memtest;

import pl.siarko.cli.OledText;
import pl.siarko.cli.RobotSession;
import pl.siarko.sketch.io.RobotProtocol;
import pl.siarko.sketch.io.RobotSettings;
import processing.data.JSONObject;

import java.util.List;

/**
 * The board over the serial link for the memory tests: settings, restarts, modes and the OLED's screens driven with the
 * on-board joystick (the button command) and read as text (the ui message).
 */
final class Board {
    private static final long ANSWER_MS = 2000;
    /** Between two buttons (the robot takes one a tick from a queue of 8) and before reading the screen, ms */
    private static final long BUTTON_GAP_MS = 60, SETTLE_MS = 200;
    /** A restart: the robot back with a robotState, ms */
    private static final long BOOT_MS = 25_000;
    /** After a restart the scenario starts at this uptime, s */
    private static final long SETTLED_S = 5;

    private final RobotSession session;
    private static final boolean DEBUG = System.getenv("MEMTEST_DEBUG") != null;

    Board(RobotSession session) {
        this.session = session;
    }

    RobotSession session() {
        return session;
    }

    /** The last robotState's data */
    JSONObject state() {
        return session.robot().getState();
    }

    String mode() {
        JSONObject s = state();
        return s == null ? "?" : s.getString("mode", "?");
    }

    /**
     * The serial link up: the USB hub sometimes re-enumerates the board's CP2102 at a board restart (the kernel's "USB
     * disconnect"; jSerialComm then reports the port gone) - connected again, the robot keeps running meanwhile
     */
    void link() throws MemTestException {
        if (session.isConnected()) {
            return;
        }
        System.err.println("memtest: the serial link dropped (USB) - connecting again");
        try {
            session.reopen(20_000);
        } catch (pl.siarko.cli.CliException e) {
            throw new MemTestException("the serial link is gone: " + e.getMessage());
        }
    }

    /** The control token (passwords in settings, settingsSet) */
    void take() throws MemTestException {
        link();
        for (int attempt = 0; attempt < 3; attempt++) {
            session.clearReceived();
            session.send(RobotProtocol.takeControl());
            java.util.concurrent.atomic.AtomicInteger seen = new java.util.concurrent.atomic.AtomicInteger();
            JSONObject m = session.awaitMessage(x -> {
                seen.incrementAndGet();
                if (DEBUG && !x.getString("type", "").equals("robotState")) {
                    System.err.println("DEBUG take got: " + x.toString().replace("\n", " "));
                }
                return x.getString("type", "").equals("tokenInfo") && x.getJSONObject("data").getInt("token", 0) == 1;
            }, ANSWER_MS);
            if (DEBUG && m == null) {
                System.err.println("DEBUG take: no token in " + ANSWER_MS + " ms, " + seen.get() + " messages seen, connected "
                        + session.isConnected());
            }
            if (m != null) {
                return;
            }
        }
        if (!recovering && mode().equals("menu")) {
            // stuck (seen in the memory tests: no answers once the heap ran out) - a restart, then once more
            recovering = true;
            try {
                long before = uptime();
                session.send("{\"type\":\"testReset\"}");
                waitRestart(before);
                take();
                return;
            } finally {
                recovering = false;
            }
        }
        throw new MemTestException("the robot did not give the control token");
    }

    private boolean recovering = false;

    void free() {
        session.send(RobotProtocol.tokenFree());
    }

    RobotSettings settings() throws MemTestException {
        link();
        session.clearReceived();
        session.send(RobotProtocol.settingsGet());
        JSONObject m = session.awaitMessage(x -> x.getString("type", "").equals("settings"), ANSWER_MS);
        if (m == null) {
            throw new MemTestException("no settings from the robot");
        }
        return RobotSettings.of(m.getJSONObject("data"));
    }

    /** settingsSet (the token taken). @return the result's data (ok, wifiRestart, boardRestart) */
    JSONObject set(JSONObject values) throws MemTestException {
        take();
        session.clearReceived();
        session.send(RobotProtocol.settingsSet(values));
        JSONObject m = session.awaitMessage(x -> x.getString("type", "").equals("settingsResult"), ANSWER_MS);
        if (m == null) {
            throw new MemTestException("no answer to settingsSet");
        }
        JSONObject r = m.getJSONObject("data");
        if (!r.getBoolean("ok", false)) {
            throw new MemTestException("settings refused: " + r.getString("key", "") + " " + r.getString("error", ""));
        }
        return r;
    }

    /** settingsExport: the settings to the SD card's /config/NAME.json. @throws MemTestException not exported */
    void exportSettings(String name) throws MemTestException {
        take();
        session.clearReceived();
        session.send("{\"type\":\"settingsExport\",\"data\":{\"name\":\"" + name + "\"}}");
        JSONObject m = session.awaitMessage(x -> x.getString("type", "").equals("settingsExportResult")
                || x.getString("type", "").equals("settingsResult"), 2 * ANSWER_MS);
        if (m == null || !m.getJSONObject("data").getBoolean("ok", false)) {
            throw new MemTestException("settings not exported to the SD card: "
                    + (m == null ? "no answer" : m.getJSONObject("data").getString("error", "")));
        }
    }

    /** settingsImport (the robot restarts by itself if Bluetooth changes - waited for). @throws MemTestException not imported */
    void importSettings(String name) throws MemTestException {
        take();
        long before = uptime();
        session.clearReceived();
        session.send("{\"type\":\"settingsImport\",\"data\":{\"name\":\"" + name + "\"}}");
        JSONObject m = session.awaitMessage(x -> x.getString("type", "").equals("settingsResult"), 2 * ANSWER_MS);
        if (m == null || !m.getJSONObject("data").getBoolean("ok", false)) {
            throw new MemTestException("settings not imported from the SD card: "
                    + (m == null ? "no answer" : m.getJSONObject("data").getString("error", "")));
        }
        if (m.getJSONObject("data").getBoolean("boardRestart", false)) {
            waitRestart(before);
        }
    }

    /** The exports on the SD card */
    List<String> exports() throws MemTestException {
        link();
        session.clearReceived();
        session.send("{\"type\":\"settingsExports\"}");
        JSONObject m = session.awaitMessage(x -> x.getString("type", "").equals("settingsExports"), 2 * ANSWER_MS);
        if (m == null) {
            throw new MemTestException("no list of the exports");
        }
        List<String> names = new java.util.ArrayList<>();
        processing.data.JSONArray a = m.getJSONObject("data").getJSONArray("names");
        for (int i = 0; a != null && i < a.size(); i++) {
            names.add(a.getString(i));
        }
        return names;
    }

    /** The robot in the menu (it takes a restart only there) */
    void toMenu() throws MemTestException {
        if (mode().equals("settings")) {
            // the settings screens: LEFT back to their first screen, then out
            for (int i = 0; i < 10 && mode().equals("settings"); i++) {
                press("left");
                sleep(SETTLE_MS);
                waitState(500);
            }
        }
        if (!mode().equals("menu")) {
            take();
            session.send(RobotProtocol.setMode("menu"));
            awaitState(s -> s.getString("mode", "").equals("menu"), 5000, "the menu");
        }
    }

    /** testReset from the menu; back when it sends robotState again (the serial link waits for a first message) */
    void restart() throws MemTestException {
        toMenu();
        long before = uptime();
        session.send("{\"type\":\"testReset\"}");
        waitRestart(before);
    }

    /** The robot restarting by itself (a change to / from bluetooth): back with a smaller uptime */
    void waitRestart(long uptimeBefore) throws MemTestException {
        long end = System.currentTimeMillis() + BOOT_MS;
        sleep(1500);
        while (System.currentTimeMillis() < end) {
            link();
            session.clearReceived();
            session.send(RobotProtocol.hello());   // the robot's serial link speaks after a first message
            JSONObject m = session.awaitMessage(x -> x.getString("type", "").equals("robotState"), 1000);
            if (m != null && m.getJSONObject("data").getLong("uptimeS", Long.MAX_VALUE) < uptimeBefore) {
                // settled: the set-up's last steps, the first second's measurements (the largest block)
                awaitState(s -> s.getLong("uptimeS", 0) >= SETTLED_S, BOOT_MS, "uptime " + SETTLED_S + " s");
                return;
            }
        }
        throw new MemTestException("the robot did not come back after a restart in " + BOOT_MS / 1000 + " s");
    }

    long uptime() {
        JSONObject s = state();
        return s == null ? Long.MAX_VALUE : s.getLong("uptimeS", Long.MAX_VALUE);
    }

    /**
     * The robot's Wi-Fi mode (hotspot / wifi / bluetooth / disabled) set (a restart when Bluetooth changes), the screen
     * saver off, and a fresh restart after - every scenario starts from a clean heap
     */
    void bootInto(String wifiMode, JSONObject extra) throws MemTestException {
        toMenu();
        RobotSettings s = settings();
        JSONObject values = extra == null ? new JSONObject() : extra;
        if (!"0".equals(s.get(RobotSettings.Field.SLEEP_MIN))) {
            // no screen saver: its first button only wakes the display - the scenarios' presses would get lost
            values.setInt(RobotSettings.Field.SLEEP_MIN.key, 0);
        }
        if (!wifiMode.equals(s.get(RobotSettings.Field.WIFI_MODE))) {
            values.setString(RobotSettings.Field.WIFI_MODE.key, wifiMode);
        }
        if (values.size() > 0) {
            long before = uptime();
            JSONObject r = set(values);
            free();
            if (r.getBoolean("boardRestart", false)) {
                waitRestart(before);
            }
        }
        restart();
    }

    /** Waits for the robot's link: hotspot up / a network joined (wifi). @return its IP */
    String waitLink(String wifiMode, long timeoutMs) throws MemTestException {
        String wanted = wifiMode.equals("hotspot") ? "hotspot" : "connected";
        long end = System.currentTimeMillis() + timeoutMs;
        RobotSettings s = null;
        while (System.currentTimeMillis() < end) {
            s = settings();
            if (s.linkState.equals(wanted) && !s.linkIp.isEmpty() && !s.linkIp.equals("0.0.0.0")) {
                return s.linkIp;
            }
            sleep(1000);
        }
        throw new MemTestException("the robot's link not " + wanted + " in " + timeoutMs / 1000 + " s (it is "
                + (s == null ? "?" : s.linkState + " " + s.linkName) + ")");
    }

    // --- the OLED ---

    void press(String... buttons) {
        for (String b : buttons) {
            session.send("{\"type\":\"button\",\"data\":{\"button\":\"" + b + "\"}}");
            sleep(BUTTON_GAP_MS);
        }
    }

    JSONObject ui() throws MemTestException {
        link();
        JSONObject u = OledText.read(session);
        if (u == null) {
            throw new MemTestException("no ui answer from the robot");
        }
        return u;
    }

    /** The row with this label selected on the list shown (UP / DOWN pressed) */
    void select(String label) throws MemTestException {
        JSONObject u = ui();
        List<String> labels = OledText.labels(u);
        int target = labels.indexOf(label);
        if (target < 0) {
            throw new MemTestException("no row \"" + label + "\" on " + u.getString("title", "?") + " " + labels);
        }
        int delta = target - u.getInt("selected", 0);
        for (int i = 0; i < Math.abs(delta); i++) {
            press(delta > 0 ? "down" : "up");
        }
        sleep(SETTLE_MS);
        u = ui();
        if (u.getInt("selected", -1) != target) {
            throw new MemTestException("could not select \"" + label + "\" on " + u.getString("title", "?"));
        }
    }

    /** select + RIGHT (a submenu) / PRESS (an action); @return the screen then */
    JSONObject open(String label, boolean action) throws MemTestException {
        select(label);
        press(action ? "press" : "right");
        sleep(SETTLE_MS);
        return ui();
    }

    /** LEFT: back one screen; @return the screen then */
    JSONObject back() throws MemTestException {
        press("left");
        sleep(SETTLE_MS);
        return ui();
    }

    /** From the menu into the settings' first screen */
    void openSettings() throws MemTestException {
        toMenu();
        open("Settings", false);
        if (!mode().equals("settings") && !ui().getString("mode", "").equals("settings")) {
            throw new MemTestException("the settings did not open");
        }
    }

    // --- waiting ---

    private void waitState(long ms) {
        session.awaitMessage(x -> x.getString("type", "").equals("robotState"), ms);
    }

    private void awaitState(java.util.function.Predicate<JSONObject> ok, long timeoutMs, String what) throws MemTestException {
        long end = System.currentTimeMillis() + timeoutMs;
        while (System.currentTimeMillis() < end) {
            JSONObject s = state();
            if (s != null && ok.test(s)) {
                return;
            }
            sleep(100);
        }
        throw new MemTestException("the robot not in " + what + " in " + timeoutMs / 1000 + " s (mode " + mode() + ")");
    }

    static void sleep(long ms) {
        try {
            Thread.sleep(ms);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }
}
