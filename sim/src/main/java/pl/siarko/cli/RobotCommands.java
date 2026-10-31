package pl.siarko.cli;

import pl.siarko.sketch.io.RobotLink;
import processing.data.JSONObject;

import java.util.List;
import java.util.Set;

/** The robot commands of the CLI (RobotCli.USAGE) - through RobotLink, each waits for the robot's answer */
class RobotCommands {

    private static final Set<String> MODES = Set.of("walk", "manual", "menu");
    /** How long the robot may take to answer a request, ms */
    private static final long ANSWER_MS = 2000;
    /** Walk / manual start 1 s after the request (the robot's start delay), ms */
    private static final long MODE_MS = 5000;

    private final RobotSession session;
    private final RobotLink robot;
    private final boolean keep;

    RobotCommands(RobotSession session, boolean keep) {
        this.session = session;
        this.robot = session.robot();
        this.keep = keep;
    }

    void run(String command, List<String> args) throws CliException {
        switch (command) {
            case "state" -> RobotCli.OUT.println(robot.getState().format(2));
            case "mode" -> mode(args);
            case "take" -> {
                take();
                RobotCli.OUT.println("control token: ours");
            }
            case "free" -> {
                free();
                RobotCli.OUT.println("control token: given up");
            }
            case "mark" -> {
                robot.markInLog(args.isEmpty() ? "cli" : String.join(" ", args));
                RobotCli.OUT.println("marked");
            }
            case "reset" -> reset();
            case "watch" -> watch(args.isEmpty() ? Long.MAX_VALUE : seconds(args.get(0)));
            case "send" -> send(args);
            case "limits" -> limits(args);
            case "screen" -> screen(args.isEmpty() ? null : args.get(0));
            case "ui" -> ui();
            case "memreport" -> memReport();
            case "settings" -> settings(args);
            case "press" -> press(args);
            default -> throw new CliException(1, "unknown command: " + command + " (-h for the list)");
        }
    }

    private void mode(List<String> args) throws CliException {
        if (args.size() != 1 || !MODES.contains(args.get(0))) {
            throw new CliException(1, "mode walk|manual|menu");
        }
        String mode = args.get(0);
        boolean took = take();
        try {
            robot.requestMode(mode);
            JSONObject state = session.awaitMessage(m -> m.getString("type", "").equals("robotState")
                    && m.getJSONObject("data").getString("mode", "").equals(mode), MODE_MS);
            if (state == null) {
                JSONObject now = robot.getState();
                throw new CliException(1, "the robot did not switch to " + mode + " (it is in "
                        + (now == null ? "?" : now.getString("mode", "?")) + " - calibration / servo test refuse it)");
            }
            RobotCli.OUT.println(RobotCli.describe(state.getJSONObject("data")));
        } finally {
            if (took && !keep) {
                robot.freeControl();
            }
        }
    }

    /** takeControl and its tokenInfo. @return true if we did not hold it before */
    private boolean take() throws CliException {
        if (robot.getToken() == 1) {
            return false;
        }
        session.clearReceived();
        robot.takeControl();
        JSONObject info = session.awaitMessage(m -> m.getString("type", "").equals("tokenInfo"), ANSWER_MS);
        if (info == null || info.getJSONObject("data").getInt("token", -1) != 1) {
            JSONObject s = robot.getState();
            throw new CliException(1, "control refused - " + (s == null ? "another client" : s.getString("controller", "another client"))
                    + " controls the robot" + (session.isOverWifi() ? " (the serial link has the priority)" : ""));
        }
        return true;
    }

    private void free() throws CliException {
        session.clearReceived();
        robot.freeControl();
        // only the holder can give it up: then everyone gets a tokenInfo; otherwise nothing comes back
        JSONObject info = session.awaitMessage(m -> m.getString("type", "").equals("tokenInfo"), ANSWER_MS);
        if (info == null) {
            JSONObject s = robot.getState();
            throw new CliException(1, "we did not hold the control token (controller: "
                    + (s == null ? "?" : s.getString("controller", "?")) + ")");
        }
    }

    private void reset() throws CliException {
        JSONObject s = robot.getState();
        if (s == null || !s.getString("mode", "").equals("menu")) {
            throw new CliException(1, "the robot restarts only from the menu (now: " + (s == null ? "?" : s.getString("mode", "?"))
                    + ") - mode menu first");
        }
        session.send("{\"type\":\"testReset\"}");
        RobotCli.OUT.println("restarting");
    }

    /** A Wi-Fi scan takes ~8 s with the hotspot running, ms */
    private static final long SCAN_MS = 20000;

    /**
     * settings [--show] | settings set KEY=VALUE... | settings scan: the robot's settings (docs/firmware.md Settings) -
     * the passwords only with the control token (taken for --show, set and scan)
     */
    private void settings(List<String> args) throws CliException {
        String sub = args.isEmpty() || args.get(0).equals("--show") ? "get" : args.get(0);
        boolean show = args.contains("--show");
        boolean needToken = show || !sub.equals("get") && !sub.equals("exports");
        boolean took = needToken && take();
        try {
            switch (sub) {
                case "get" -> printSettings(fetchSettings(), show);
                case "set" -> setSettings(args.subList(1, args.size()));
                case "scan" -> scan();
                case "export" -> exportSettings(args);
                case "import" -> importSettings(args);
                case "exports" -> listExports();
                default -> throw new CliException(1, "settings [--show] | set KEY=VALUE... | scan | export NAME | import NAME | exports");
            }
        } finally {
            if (took && !keep) {
                robot.freeControl();
            }
        }
    }

    private pl.siarko.sketch.io.RobotSettings fetchSettings() throws CliException {
        session.clearReceived();
        session.send(pl.siarko.sketch.io.RobotProtocol.settingsGet());
        JSONObject m = session.awaitMessage(x -> x.getString("type", "").equals("settings"), ANSWER_MS);
        if (m == null) {
            throw new CliException(1, "no settings from the robot (firmware before 2026-10-27?)");
        }
        return pl.siarko.sketch.io.RobotSettings.of(m.getJSONObject("data"));
    }

    private static void printSettings(pl.siarko.sketch.io.RobotSettings s, boolean show) {
        for (pl.siarko.sketch.io.RobotSettings.Field f : pl.siarko.sketch.io.RobotSettings.Field.values()) {
            String v = s.get(f);
            String shown = v == null ? "(needs the control token: --show)" : f.secret && !show ? "*".repeat(v.length()) : v;
            RobotCli.OUT.printf("%-10s %s%n", f.key, shown);
        }
        RobotCli.OUT.println("link       " + s.linkState + " " + s.linkName + " " + s.linkIp
                + (s.linkHost.isEmpty() ? "" : " (" + s.linkHost + ")") + (s.linkState.equals("connected") ? " " + s.linkRssi + " dBm" : ""));
        RobotCli.OUT.println("changes    " + (s.editable ? "accepted now" : "refused now: " + s.reason));
    }

    private void setSettings(List<String> pairs) throws CliException {
        if (pairs.isEmpty()) {
            throw new CliException(1, "settings set KEY=VALUE... (keys: robot.py settings)");
        }
        JSONObject values = new JSONObject();
        for (String pair : pairs) {
            int eq = pair.indexOf('=');
            if (eq <= 0) {
                throw new CliException(1, "not KEY=VALUE: " + pair);
            }
            String key = pair.substring(0, eq), value = pair.substring(eq + 1);
            pl.siarko.sketch.io.RobotSettings.Field field = null;
            for (pl.siarko.sketch.io.RobotSettings.Field f : pl.siarko.sketch.io.RobotSettings.Field.values()) {
                if (f.key.equals(key)) {
                    field = f;
                }
            }
            if (field == null) {
                throw new CliException(1, "unknown setting: " + key + " (keys: robot.py settings)");
            }
            String problem = pl.siarko.sketch.io.RobotSettings.check(field, value);
            if (problem != null) {
                throw new CliException(1, key + ": " + problem);
            }
            if (field.text) {
                values.setString(key, value);
            } else {
                values.setInt(key, Integer.parseInt(value));
            }
        }
        session.clearReceived();
        session.send(pl.siarko.sketch.io.RobotProtocol.settingsSet(values));
        JSONObject m = session.awaitMessage(x -> x.getString("type", "").equals("settingsResult"), ANSWER_MS);
        if (m == null) {
            throw new CliException(1, "no answer from the robot");
        }
        JSONObject r = m.getJSONObject("data");
        if (!r.getBoolean("ok", false)) {
            String key = r.getString("key", "");
            throw new CliException(1, "refused: " + (key.isEmpty() ? "" : key + ": ") + r.getString("error", ""));
        }
        RobotCli.OUT.println(r.getBoolean("boardRestart", false) ? "saved - the robot restarts (Bluetooth is set up at boot)"
                : r.getBoolean("wifiRestart", false) ? "saved - the robot's Wi-Fi restarts" : "saved");
    }

    /** settings export NAME: the configuration (the settings with the passwords, servo offsets, pads) to the SD card, /config/NAME.json */
    private void exportSettings(List<String> args) throws CliException {
        if (args.size() != 2) {
            throw new CliException(1, "settings export NAME (1-24 of A-Z a-z 0-9 _ -)");
        }
        session.clearReceived();
        session.send("{\"type\":\"settingsExport\",\"data\":{\"name\":" + JSONObject.quote(args.get(1)) + "}}");
        JSONObject m = session.awaitMessage(x -> x.getString("type", "").equals("settingsExportResult")
                || x.getString("type", "").equals("settingsResult"), ANSWER_MS * 2);
        if (m == null) {
            throw new CliException(1, "no answer from the robot (firmware before 2026-10-31?)");
        }
        JSONObject r = m.getJSONObject("data");
        if (!r.getBoolean("ok", false)) {
            throw new CliException(1, "not exported: " + r.getString("error", ""));
        }
        RobotCli.OUT.println("exported to /config/" + args.get(1) + ".json (robot.py get /config/" + args.get(1)
                + ".json to edit it on this computer, put it back, then import)");
    }

    /** settings import NAME: /config/NAME.json back (the settings as settings set: restarts; offsets / pads: the menu only) */
    private void importSettings(List<String> args) throws CliException {
        if (args.size() != 2) {
            throw new CliException(1, "settings import NAME");
        }
        session.clearReceived();
        session.send("{\"type\":\"settingsImport\",\"data\":{\"name\":" + JSONObject.quote(args.get(1)) + "}}");
        JSONObject m = session.awaitMessage(x -> x.getString("type", "").equals("settingsResult"), ANSWER_MS * 2);
        if (m == null) {
            throw new CliException(1, "no answer from the robot (firmware before 2026-10-31?)");
        }
        JSONObject r = m.getJSONObject("data");
        if (!r.getBoolean("ok", false)) {
            String key = r.getString("key", "");
            throw new CliException(1, "not imported: " + (key.isEmpty() ? "" : key + ": ") + r.getString("error", ""));
        }
        RobotCli.OUT.println(r.getBoolean("boardRestart", false) ? "imported - the robot restarts (Bluetooth is set up at boot)"
                : r.getBoolean("wifiRestart", false) ? "imported - the robot's Wi-Fi restarts" : "imported");
    }

    private void listExports() throws CliException {
        session.clearReceived();
        session.send("{\"type\":\"settingsExports\"}");
        JSONObject m = session.awaitMessage(x -> x.getString("type", "").equals("settingsExports"), ANSWER_MS * 2);
        if (m == null) {
            throw new CliException(1, "no answer from the robot (firmware before 2026-10-31?)");
        }
        processing.data.JSONArray names = m.getJSONObject("data").getJSONArray("names");
        for (int i = 0; i < names.size(); i++) {
            RobotCli.OUT.println(names.getString(i));
        }
        RobotCli.OUT.println(names.size() + " exports in /config");
    }

    private void scan() throws CliException {
        session.clearReceived();
        session.send(pl.siarko.sketch.io.RobotProtocol.wifiScan());
        JSONObject m = session.awaitMessage(x -> x.getString("type", "").equals("wifiScan")
                || x.getString("type", "").equals("settingsResult"), SCAN_MS);
        if (m == null) {
            throw new CliException(1, "no scan results");
        }
        JSONObject d = m.getJSONObject("data");
        if (m.getString("type").equals("settingsResult")) {
            throw new CliException(1, "refused: " + d.getString("error", ""));
        }
        if (!d.getString("state", "").equals("done")) {
            throw new CliException(1, "the scan failed");
        }
        processing.data.JSONArray networks = d.getJSONArray("networks");
        for (int i = 0; i < networks.size(); i++) {
            JSONObject n = networks.getJSONObject(i);
            RobotCli.OUT.printf("%4d dBm %s %s%n", n.getInt("rssi"), n.getBoolean("secured") ? "*" : " ", n.getString("name"));
        }
        RobotCli.OUT.println(networks.size() + " networks (* = secured)");
    }

    private static final Set<String> BUTTONS = Set.of("up", "down", "left", "right", "press", "longPress");
    /** Between two button commands, ms - the robot takes one a control tick (20 ms) from a queue of 8 */
    private static final long BUTTON_GAP_MS = 40;
    /** After the buttons, before the screen: the menu's screens draw a frame per 40 ms */
    private static final long SCREEN_SETTLE_MS = 150;

    /** press BUTTON... [--screen [PNG]]: the on-board joystick from here (takes the control token) */
    private void press(List<String> args) throws CliException {
        java.util.List<String> buttons = new java.util.ArrayList<>();
        boolean screen = false, ui = false;
        String png = null;
        for (int i = 0; i < args.size(); i++) {
            String a = args.get(i);
            if (a.equals("--ui")) {
                ui = true;
            } else if (a.equals("--screen")) {
                screen = true;
                if (i + 1 < args.size() && !BUTTONS.contains(args.get(i + 1))) {
                    png = args.get(++i);
                }
            } else if (BUTTONS.contains(a)) {
                buttons.add(a);
            } else {
                throw new CliException(1, "press up|down|left|right|press|longPress... [--screen [PNG]] [--ui] - not: " + a);
            }
        }
        boolean took = take();
        try {
            for (String b : buttons) {
                session.send("{\"type\":\"button\",\"data\":{\"button\":\"" + b + "\"}}");
                sleep(BUTTON_GAP_MS);
            }
        } finally {
            if (took && !keep) {
                robot.freeControl();
            }
        }
        RobotCli.OUT.println("pressed: " + String.join(" ", buttons));
        if (screen || ui) {
            sleep(SCREEN_SETTLE_MS);
        }
        if (screen) {
            screen(png);
        }
        if (ui) {
            ui();
        }
    }

    /** memreport: what each step of the robot's start took from the heap, the static data */
    private void memReport() throws CliException {
        session.clearReceived();
        session.send("{\"type\":\"memReport\"}");
        JSONObject m = session.awaitMessage(x -> x.getString("type", "").equals("memReport"), ANSWER_MS);
        if (m == null) {
            throw new CliException(1, "no memReport from the robot (firmware before 2026-10-31?)");
        }
        JSONObject d = m.getJSONObject("data");
        JSONObject st = d.getJSONObject("staticB");
        RobotCli.OUT.printf("static RAM: data %.1f KB, bss %.1f KB%n", st.getInt("data") / 1024.0, st.getInt("bss") / 1024.0);
        RobotCli.OUT.printf("%-18s %9s %9s%n", "after", "taken KB", "free KB");
        processing.data.JSONArray steps = d.getJSONArray("steps");
        for (int i = 0; i < steps.size(); i++) {
            JSONObject s = steps.getJSONObject(i);
            RobotCli.OUT.printf(java.util.Locale.ROOT, "%-18s %9.1f %9.1f%n", s.getString("name"), s.getInt("costB") / 1024.0,
                    s.getInt("freeB") / 1024.0);
        }
    }

    /** ui: the OLED's top screen as text (title, rows, the selected one, the toast) */
    private void ui() throws CliException {
        JSONObject data = OledText.read(session);
        if (data == null) {
            throw new CliException(1, "no ui answer from the robot (firmware before 2026-10-31?)");
        }
        RobotCli.OUT.println(OledText.format(data));
    }

    /** screen [PNG]: what the OLED shows - on the terminal (2 pixel rows per line) and optionally a PNG (4x) */
    private void screen(String png) throws CliException {
        session.clearReceived();
        session.send("{\"type\":\"screen\"}");
        JSONObject message = session.awaitMessage(m -> m.getString("type", "").equals("screen"), ANSWER_MS);
        if (message == null) {
            throw new CliException(1, "no screen from the robot (firmware before 2026-10-27?)");
        }
        JSONObject data = message.getJSONObject("data");
        int w = data.getInt("w"), h = data.getInt("h");
        byte[] bits = java.util.Base64.getDecoder().decode(data.getString("bits"));
        java.util.function.BiPredicate<Integer, Integer> lit = (x, y) -> ((bits[(y / 8) * w + x] >> (y % 8)) & 1) != 0;
        StringBuilder text = new StringBuilder();
        text.append('+').append("-".repeat(w)).append("+\n");
        for (int y = 0; y < h; y += 2) {
            text.append('|');
            for (int x = 0; x < w; x++) {
                boolean top = lit.test(x, y), bottom = y + 1 < h && lit.test(x, y + 1);
                text.append(top ? (bottom ? '\u2588' : '\u2580') : (bottom ? '\u2584' : ' '));
            }
            text.append("|\n");
        }
        text.append('+').append("-".repeat(w)).append('+');
        RobotCli.OUT.println(text);
        if (png == null) {
            return;
        }
        int scale = 4;
        java.awt.image.BufferedImage image = new java.awt.image.BufferedImage(w * scale, h * scale,
                java.awt.image.BufferedImage.TYPE_INT_RGB);
        for (int y = 0; y < h * scale; y++) {
            for (int x = 0; x < w * scale; x++) {
                image.setRGB(x, y, lit.test(x / scale, y / scale) ? 0x9fd8ff : 0x000000);
            }
        }
        try {
            javax.imageio.ImageIO.write(image, "png", new java.io.File(png));
        } catch (java.io.IOException e) {
            throw new CliException(1, "cannot write " + png + ": " + e.getMessage());
        }
        RobotCli.OUT.println("screen -> " + png);
    }

    private static void sleep(long ms) {
        try {
            Thread.sleep(ms);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /** The servo travel the robot plans with (servoLimits, from its calibration): printed or saved for gaitrun */
    private void limits(List<String> args) throws CliException {
        session.clearReceived();
        session.send("{\"type\":\"telemetry\",\"data\":{\"on\":true}}");
        JSONObject limits;
        try {
            limits = session.awaitMessage(m -> m.getString("type", "").equals("servoLimits"), ANSWER_MS);
        } finally {
            session.send("{\"type\":\"telemetry\",\"data\":{\"on\":false}}");
        }
        if (limits == null) {
            throw new CliException(1, "no servoLimits from the robot (firmware before 2026-10-24?)");
        }
        String text = limits.format(-1);
        if (args.isEmpty()) {
            RobotCli.OUT.println(text);
            return;
        }
        try {
            java.nio.file.Files.writeString(java.nio.file.Path.of(args.get(0)), text + "\n");
        } catch (java.io.IOException e) {
            throw new CliException(1, "cannot write " + args.get(0) + ": " + e.getMessage());
        }
        RobotCli.OUT.println("servo limits -> " + args.get(0));
    }

    private void watch(long ms) {
        session.onLog(line -> RobotCli.OUT.println("log: " + line));
        String last = "";
        long end = ms == Long.MAX_VALUE ? Long.MAX_VALUE : System.currentTimeMillis() + ms;
        while (System.currentTimeMillis() < end && session.isConnected()) {
            JSONObject m = session.awaitMessage(x -> true, Math.min(500, end - System.currentTimeMillis()));
            if (m == null) {
                continue;
            }
            String type = m.getString("type", "");
            if (type.equals("robotState")) {
                String line = RobotCli.describe(m.getJSONObject("data"));
                if (!line.equals(last)) {
                    RobotCli.OUT.println(line);
                    last = line;
                }
            } else {
                RobotCli.OUT.println(m.format(-1));
            }
        }
    }

    private void send(List<String> args) throws CliException {
        if (args.isEmpty()) {
            throw new CliException(1, "send JSON [SECONDS]");
        }
        try {
            JSONObject.parse(args.get(0));
        } catch (RuntimeException e) {
            throw new CliException(1, "not JSON: " + e.getMessage());
        }
        long ms = args.size() > 1 ? seconds(args.get(1)) : 1000;
        session.onLog(line -> RobotCli.OUT.println("log: " + line));
        session.clearReceived();
        session.send(args.get(0));
        long end = System.currentTimeMillis() + ms;
        while (System.currentTimeMillis() < end) {
            Object o = session.next(end - System.currentTimeMillis());
            if (o instanceof JSONObject m && !m.getString("type", "").equals("robotState")) {
                RobotCli.OUT.println(m.format(-1));
            } else if (o instanceof String line) {
                RobotCli.OUT.println(line);
            }
        }
    }

    private static long seconds(String text) throws CliException {
        try {
            return Math.round(Double.parseDouble(text) * 1000);
        } catch (NumberFormatException e) {
            throw new CliException(1, "not a number of seconds: " + text);
        }
    }
}
