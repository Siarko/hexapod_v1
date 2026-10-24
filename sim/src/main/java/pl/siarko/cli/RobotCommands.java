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
