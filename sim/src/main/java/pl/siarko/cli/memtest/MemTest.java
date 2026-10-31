package pl.siarko.cli.memtest;

import pl.siarko.cli.CliException;
import pl.siarko.cli.RobotSession;
import pl.siarko.sketch.io.RobotSettings;
import processing.data.JSONObject;

import java.io.File;
import java.io.PrintStream;
import java.util.ArrayList;
import java.util.List;

/**
 * robot.py memtest list | run [NAME...|all] [--strict] [--keep-going] [--repeat N]: the memory tests on the real board
 * (docs/simulator.md Memory tests). The board on USB with the servos unpowered; the serial link drives it and samples
 * every robotState; the Wi-Fi scenarios use the PC's Wi-Fi card (WifiHost) as the phone. The robot's settings (and
 * the PC's Wi-Fi) are put back at the end, also after an error or Ctrl+C.
 */
public final class MemTest {
    /** sim/memtest: limits.json, results/ (robot.py sets it) */
    private static final File DIR = new File(System.getProperty("hexapod.memtest", "memtest"));

    private final RobotSession session;
    private final PrintStream out;
    private final Board board;
    private final HeapMonitor monitor = new HeapMonitor();
    private RobotSettings saved;
    /** The settings' backup on the robot's SD card (Board.exportSettings) - left there when the restore fails, so the
     * next run puts them back first */
    static final String BACKUP = "memtest-backup";
    private boolean backedUp = false;
    private volatile boolean restored = false;
    private final java.util.Deque<String> log = new java.util.ArrayDeque<>();
    /** The PC's Wi-Fi, opened by the first pc scenario; put back with the settings */
    private WifiHost wifi;

    public MemTest(RobotSession session, PrintStream out) {
        this.session = session;
        this.out = out;
        this.board = new Board(session);
    }

    public void run(List<String> args) throws CliException {
        if (args.isEmpty() || args.get(0).equals("list")) {
            for (Scenario s : Scenarios.all()) {
                out.printf("%-16s %-9s %s%s%n", s.name(), s.wifiMode(), s.margin() ? "[margin] " : "", s.description());
            }
            return;
        }
        if (!args.get(0).equals("run")) {
            throw new CliException(1, "memtest list | run [NAME...|all] [--strict] [--keep-going] [--repeat N]");
        }
        boolean strict = false, keepGoing = false;
        int repeat = 1;
        List<String> names = new ArrayList<>();
        for (int i = 1; i < args.size(); i++) {
            String a = args.get(i);
            switch (a) {
                case "--strict" -> strict = true;
                case "--keep-going" -> keepGoing = true;
                case "--repeat" -> repeat = Integer.parseInt(args.get(++i));
                default -> names.add(a);
            }
        }
        List<Scenario> chosen = choose(names);
        guard();
        Limits limits = Limits.load(new File(DIR, "limits.json"));
        session.addListener(monitor);
        session.onLog(this::keepLog);
        Thread hook = new Thread(this::restore, "memtest-restore");
        Runtime.getRuntime().addShutdownHook(hook);
        List<Report.Result> results = new ArrayList<>();
        try {
            for (int round = 0; round < repeat; round++) {
                for (Scenario s : chosen) {
                    Report.Result r = runOne(s, limits);
                    results.add(r);
                    out.printf("%-16s %s%n", s.name(), r.passed() ? "ok" : "FAIL - " + String.join("; ", r.why()));
                    if (!r.passed() && !keepGoing && !(s.margin() && !strict)) {
                        out.println("stopped (--keep-going runs the rest)");
                        round = repeat;
                        break;
                    }
                }
            }
        } finally {
            restore();
            Runtime.getRuntime().removeShutdownHook(hook);
        }
        File resultsDir = new File(DIR, "results");
        JSONObject previous = Report.previous(resultsDir);
        Report.print(results, previous, strict, out);
        String git = git();
        resultsDir.mkdirs();
        File file = new File(resultsDir, java.time.LocalDateTime.now().withNano(0).toString().replace(':', '-')
                + "-" + git + ".json");
        Report.toJson(results, git).save(file, "indent=2");
        out.println("results: " + file);
        boolean strictly = strict;
        boolean failed = results.stream().anyMatch(r -> !r.passed() && (strictly || !r.scenario().margin()));
        if (failed) {
            throw new CliException(1, "memory tests failed");
        }
    }

    private List<Scenario> choose(List<String> names) throws CliException {
        List<Scenario> all = Scenarios.all();
        if (names.isEmpty() || names.contains("all")) {
            return all;
        }
        List<Scenario> chosen = new ArrayList<>();
        for (String n : names) {
            Scenario found = all.stream().filter(s -> s.name().equals(n)).findFirst().orElse(null);
            if (found == null) {
                throw new CliException(1, "no scenario " + n + " (memtest list)");
            }
            chosen.add(found);
        }
        return chosen;
    }

    /** The servos must be unpowered (walk scenarios drive their outputs); the settings saved to be put back */
    private void guard() throws CliException {
        JSONObject state = board.state();
        if (state == null || !state.hasKey("heap8Kb")) {
            throw new CliException(1, "the robot's firmware has no memory fields in robotState (before 2026-10-31) - flash it");
        }
        if (!state.isNull("battery")) {
            throw new CliException(1, "the servo battery is connected (" + state.getFloat("battery") + " V) - unplug it for the memory tests");
        }
        try {
            board.toMenu();
            if (board.exports().contains(BACKUP)) {
                // an earlier run could not put the settings back: first that
                out.println("the robot's settings from an unfinished run's backup (/config/" + BACKUP + ".json) put back");
                board.importSettings(BACKUP);
                board.toMenu();
            }
            board.take();
            saved = board.settings();
            board.exportSettings(BACKUP);
            backedUp = true;
            board.free();
        } catch (MemTestException e) {
            throw new CliException(1, "cannot read / back up the robot's settings: " + e.getMessage());
        }
        if (!saved.secrets) {
            throw new CliException(1, "the robot did not send its passwords (needed to put the settings back)");
        }
    }

    private Report.Result runOne(Scenario s, Limits limits) {
        long start = System.currentTimeMillis();
        Scenario.Context c = new Scenario.Context(board, monitor);
        synchronized (log) {
            log.clear();
        }
        out.printf("%-16s booting into %s...%n", s.name(), s.wifiMode());
        HeapMonitor.Summary summary;
        boolean ready = false;
        monitor.start();   // nothing from an earlier scenario, whatever fails below
        try {
            if (s.pc()) {
                bootWithPc(s, c);
            } else {
                board.bootInto(s.wifiMode(), null);
            }
            ready = true;
            monitor.start();
            s.body().run(c);
        } catch (MemTestException | RuntimeException e) {
            c.fail((ready ? "" : "setup: ") + (e.getMessage() == null ? e.toString() : e.getMessage()));
        } finally {
            summary = monitor.stop();
            if (!ready) {
                summary = HeapMonitor.Summary.EMPTY;
            }
            if (s.pc() && wifi != null) {
                wifi.leave();
                wifi.stopHotspot();
            }
        }
        try {
            board.toMenu();
        } catch (MemTestException e) {
            c.fail("back to the menu: " + e.getMessage());
        }
        List<String> why = ready ? limits.judge(s.name(), summary, c.failures()) : c.failures();
        if (!why.isEmpty()) {
            saveLog(s.name());
        }
        return new Report.Result(s, summary, why, System.currentTimeMillis() - start);
    }

    /**
     * hotspot: the robot booted, the PC joins its AP; wifi: the PC's own hotspot first, the robot set to join it and
     * booted. Context.robotIp set, the web server answering
     */
    private void bootWithPc(Scenario s, Scenario.Context c) throws MemTestException {
        if (wifi == null) {
            wifi = WifiHost.open();
            out.println("the PC's Wi-Fi: " + wifi.device() + " (only this device is switched; put back at the end)");
        }
        c.wifi = wifi;
        if (s.wifiMode().equals("hotspot")) {
            board.bootInto("hotspot", null);
            c.robotIp = board.waitLink("hotspot", 20_000);
            c.apName = saved.get(RobotSettings.Field.AP_NAME);
            c.apPass = saved.get(RobotSettings.Field.AP_PASS);
            wifi.join(c.apName, c.apPass);
        } else {
            String ssid = "hexapod-memtest", pass = "mt" + Long.toHexString(System.nanoTime() & 0xFFFFFFFFL) + "x";
            wifi.startHotspot(ssid, pass);
            JSONObject join = new JSONObject();
            join.setString(RobotSettings.Field.NET_NAME.key, ssid);
            join.setString(RobotSettings.Field.NET_PASS.key, pass);
            board.bootInto("wifi", join);
            c.robotIp = board.waitLink("wifi", 40_000);
        }
        PhoneScenarios.waitReachable(c.robotIp, 30_000);
    }

    /** The robot's settings as they were before the run (its Wi-Fi mode, network...) */
    private synchronized void restore() {
        if (restored || saved == null) {
            return;
        }
        restored = true;
        if (wifi != null) {
            String problem = wifi.restore();
            out.println("the PC's Wi-Fi put back (" + wifi.device() + ")" + (problem.isEmpty() ? "" : ": " + problem));
        }
        try {
            board.toMenu();
            if (backedUp) {
                board.importSettings(BACKUP);
                new pl.siarko.cli.files.SerialFiles(session).remove("/config/" + BACKUP + ".json");
                out.println("the robot's settings put back (from /config/" + BACKUP + ".json)");
                board.free();
                return;
            }
            board.take();
            RobotSettings now = board.settings();
            JSONObject values = new JSONObject();
            for (RobotSettings.Field f : RobotSettings.Field.values()) {
                String was = saved.get(f);
                if (was != null && !was.equals(now.get(f))) {
                    if (f.text) {
                        values.setString(f.key, was);
                    } else {
                        values.setInt(f.key, Integer.parseInt(was));
                    }
                }
            }
            if (values.size() > 0) {
                long before = board.uptime();
                JSONObject r = board.set(values);
                if (r.getBoolean("boardRestart", false)) {
                    board.waitRestart(before);
                }
                out.println("the robot's settings put back: " + String.join(", ", values.keys()));
            }
            board.free();
        } catch (MemTestException | java.io.IOException | RuntimeException e) {
            out.println("COULD NOT PUT THE ROBOT'S SETTINGS BACK: " + e.getMessage() + (backedUp
                    ? " - the backup stays on the SD card: the next memtest run (or robot.py settings import " + BACKUP
                      + ") puts them back" : " - check: robot.py settings"));
        }
    }

    private void keepLog(String line) {
        synchronized (log) {
            log.addLast(line);
            while (log.size() > 400) {
                log.removeFirst();
            }
        }
    }

    /** A failed scenario's serial log next to the results */
    private void saveLog(String name) {
        File dir = new File(DIR, "results");
        dir.mkdirs();
        File f = new File(dir, java.time.LocalDateTime.now().withNano(0).toString().replace(':', '-') + "-" + name + ".log");
        synchronized (log) {
            try {
                java.nio.file.Files.write(f.toPath(), log);
            } catch (java.io.IOException e) {
                out.println("cannot write " + f + ": " + e.getMessage());
            }
        }
    }

    /** The commit tested, "+dirty" with uncommitted firmware changes */
    private static String git() {
        String sha = command("git", "rev-parse", "--short", "HEAD");
        String dirty = command("git", "status", "--porcelain", "--", "../firmware/src");
        return (sha.isEmpty() ? "unknown" : sha) + (dirty.isEmpty() ? "" : "+dirty");
    }

    private static String command(String... cmd) {
        try {
            Process p = new ProcessBuilder(cmd).directory(DIR.getAbsoluteFile().getParentFile()).redirectErrorStream(true).start();
            String text = new String(p.getInputStream().readAllBytes()).trim();
            return p.waitFor() == 0 ? text : "";
        } catch (java.io.IOException | InterruptedException e) {
            return "";
        }
    }
}
