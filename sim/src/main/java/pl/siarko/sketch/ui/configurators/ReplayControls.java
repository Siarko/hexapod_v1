package pl.siarko.sketch.ui.configurators;

import pl.siarko.sketch.Config;
import pl.siarko.di.AutoDependency;
import pl.siarko.cli.files.RobotFiles;
import pl.siarko.sketch.io.BlackboxFile;
import pl.siarko.sketch.io.RobotLink;
import pl.siarko.sketch.io.RobotRecordings;
import pl.siarko.sketch.kinematics.gait.ReplayGait;
import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.element.Button;
import pl.siarko.sketch.uiLib.element.DropdownList;
import pl.siarko.sketch.uiLib.element.DropdownListOption;
import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.uiLib.element.Input;
import pl.siarko.sketch.uiLib.element.Label;
import pl.siarko.sketch.uiLib.element.Timeline;

import java.awt.Color;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * The replay panel at the bottom of the window (mode Blackbox): a black box recording -
 * path (a file or a directory: its newest recording), Newest, Load, Play / Pause, speed, jumps between the
 * events, From robot (the connected robot's complete recordings: picked = downloaded if not here, then loaded); a
 * status line; the time line with the events (click / drag to seek).
 */
public class ReplayControls extends AbstractUiConfigurator {

    private static final float[] SPEEDS = {0.1f, 0.25f, 0.5f, 1, 2};
    /** From robot lists the newest this many (the list opens upwards: more would leave the window) */
    private static final int MAX_LISTED = 30;

    private final GUI gui;
    @AutoDependency
    private ReplayGait replay;
    @AutoDependency
    private GaitControls gaitControls;
    @AutoDependency
    private RobotLink robotLink;
    @AutoDependency
    private ConnectionControls connectionControls;

    private Element view;
    /** Play, the speed, the event jumps, the time line: need a recording loaded */
    private List<Element> playing = List.of();
    private Input path;
    private Button play, speed;
    private Label status;
    private Timeline timeline;
    private final List<Long> eventTimes = new ArrayList<>();
    private boolean shown = true;
    private int speedIndex = 3;
    private int framesToStatus = 0;
    private volatile String message = "";
    /** From robot: the list and the downloads on a thread of their own, their results applied in update() */
    private DropdownList robotList;
    private final ExecutorService robotWorker = Executors.newSingleThreadExecutor(r -> {
        Thread t = new Thread(r, "robot-recordings");
        t.setDaemon(true);
        return t;
    });
    private volatile boolean robotBusy = false;
    private volatile List<RobotRecordings.Item> robotItems = null;
    private List<RobotRecordings.Item> shownItems = List.of();
    private volatile Path downloaded = null;

    public ReplayControls(GUI gui) {
        this.gui = gui;
    }

    @Override
    public void configure() {
        // the panel, not its view: the view also holds the log (shown in every mode - LogControls)
        view = gui.getById("replayPanel");
        path = gui.getById(Input.class, "replayPath");
        path.set(BlackboxFile.defaultDirectory().toString());
        play = gui.getById(Button.class, "replayPlay");
        speed = gui.getById(Button.class, "replaySpeed");
        status = gui.getById(Label.class, "replayStatus");
        timeline = gui.getById(Timeline.class, "replayTimeline");
        timeline.setSeekHandler(ms -> replay.seek(ms));

        gui.getById(Button.class, "replayNewest").setOnClick(event -> load(true));
        gui.getById(Button.class, "replayLoad").setOnClick(event -> load(false));
        play.setOnClick(event -> replay.setPlaying(!replay.isPlaying()));
        speed.setOnClick(event -> {
            speedIndex = (speedIndex + 1) % SPEEDS.length;
            replay.setSpeed(SPEEDS[speedIndex]);
        });
        gui.getById(Button.class, "replayPrev").setOnClick(event -> jump(-1));
        gui.getById(Button.class, "replayNext").setOnClick(event -> jump(1));
        robotList = gui.getById(DropdownList.class, "replayRobot");
        playing = List.of(play, speed, gui.getById("replayPrev"), gui.getById("replayNext"), timeline);
        robotList.setSetLabelOnSelect(false);
        robotList.setOnClick(event -> {
            if (robotList.isOpen()) {
                listRobot();
            }
        });
        robotList.onOptionSelect(event -> pickRobot(((DropdownListOption) event.getInitiator()).getValue()));
    }

    /** The robot's SD card for one job, null (and why in the status line) if it can't be done now */
    private RobotFiles openRobotFiles() {
        if (robotLink.isControlling()) {
            message = "From robot: uncheck Control robot first (a download stops the telemetry)";
            return null;
        }
        RobotFiles files = connectionControls.openFiles();
        if (files == null) {
            message = "From robot: connect to the robot first (Wi-Fi or serial)";
        }
        return files;
    }

    /** Opened: the list asked for in the background (the open list shows it when it comes) */
    private void listRobot() {
        if (robotBusy) {
            return;
        }
        showRobotOptions(List.of(), "listing...");
        robotBusy = true;
        robotWorker.execute(() -> {
            RobotFiles files = openRobotFiles();
            try {
                if (files != null) {
                    robotItems = RobotRecordings.list(files, BlackboxFile.defaultDirectory());
                    message = "";
                }
            } catch (IOException | RuntimeException e) {
                message = "From robot: " + e.getMessage();
            } finally {
                if (files != null) {
                    connectionControls.closeFiles();
                }
                robotBusy = false;
            }
        });
    }

    /** A recording picked: downloaded unless here, then loaded (in update()) */
    private void pickRobot(String name) {
        RobotRecordings.Item item = shownItems.stream().filter(i -> i.name().equals(name)).findFirst().orElse(null);
        if (item == null || robotBusy) {
            return;
        }
        robotBusy = true;
        robotWorker.execute(() -> {
            RobotFiles files = item.local() == null ? openRobotFiles() : null;
            try {
                if (item.local() != null || files != null) {
                    long started = System.currentTimeMillis();
                    downloaded = RobotRecordings.fetch(files, item, BlackboxFile.defaultDirectory(), (done, total) -> {
                        double seconds = (System.currentTimeMillis() - started) / 1000.0;
                        message = String.format(Locale.ROOT, "From robot: %s %d %% (%.0f of %.0f KB, %.0f KB/s)",
                                item.name(), total > 0 ? done * 100 / total : 0, done / 1024.0, total / 1024.0,
                                seconds > 0 ? done / 1024.0 / seconds : 0);
                    });
                }
            } catch (IOException | RuntimeException e) {
                message = "From robot: " + e.getMessage();
            } finally {
                if (files != null) {
                    connectionControls.closeFiles();
                }
                robotBusy = false;
            }
        });
    }

    /** The dropdown's options: the recordings, or one line saying why there are none */
    private void showRobotOptions(List<RobotRecordings.Item> items, String none) {
        shownItems = items;
        robotList.getOptions().clear();
        for (RobotRecordings.Item item : items.subList(0, Math.min(items.size(), MAX_LISTED))) {
            robotList.addOption(item.label(), item.name());
        }
        if (items.size() > MAX_LISTED) {
            robotList.addOption((items.size() - MAX_LISTED) + " older: tools/robot.py blackbox pull", "");
        }
        if (items.isEmpty()) {
            robotList.addOption(none, "");
        }
    }

    /** firmware/blackbox (tools/blackbox.py pull from firmware/) - from sim/ or the repository root */
    /** @param newest the newest recording in the path's directory (or the path itself if a directory) */
    private void load(boolean newest) {
        try {
            Path p = Path.of(path.get().trim());
            if (newest || Files.isDirectory(p)) {
                Path directory = Files.isDirectory(p) ? p : p.getParent();
                p = directory == null ? null : BlackboxFile.newestIn(directory);
                if (p == null) {
                    message = "no recordings in " + directory + " (tools/blackbox.py pull)";
                    return;
                }
                path.set(p.toString());
            }
            BlackboxFile file = new BlackboxFile(p);
            replay.load(file);
            timeline.setRange(file.getStartMs(), file.getEndMs()).setMarkers(markers(file));
            message = "";
        } catch (IOException | RuntimeException e) {
            message = "can't load: " + e.getMessage();
        }
    }

    /** Mode changes (from the ticks), marks, resets, mode requests */
    private List<Timeline.Marker> markers(BlackboxFile file) {
        List<Timeline.Marker> list = new ArrayList<>();
        eventTimes.clear();
        int lastMode = -1;
        for (BlackboxFile.Tick t : file.getTicks()) {
            if (t.mode != lastMode) {
                list.add(new Timeline.Marker(t.ms, new Color(90, 150, 230), t.modeName()));
                eventTimes.add(t.ms);
                lastMode = t.mode;
            }
        }
        for (BlackboxFile.Event e : file.getEvents()) {
            Color color;
            String label;
            switch (e.code) {
                case BlackboxFile.EV_MARK -> { color = new Color(240, 200, 40); label = "M" + e.a; }
                case BlackboxFile.EV_RESET -> { color = new Color(240, 60, 60); label = "RESET"; }
                case BlackboxFile.EV_INVALID_LEGS, BlackboxFile.EV_GAIT_START -> { color = new Color(240, 140, 40); label = null; }
                case BlackboxFile.EV_MANUAL_RETURN -> { color = new Color(160, 160, 160); label = null; }
                default -> { continue; }
            }
            list.add(new Timeline.Marker(e.ms, color, label));
            eventTimes.add(e.ms);
        }
        list.sort((a, b) -> Long.compare(a.getTime(), b.getTime()));
        eventTimes.sort(Long::compare);
        return list;
    }

    /** To the previous / next event or mode change */
    private void jump(int direction) {
        long now = replay.getTimeMs();
        Long target = null;
        for (long t : eventTimes) {
            if (direction > 0 && t > now + 20) {
                target = t;
                break;
            }
            if (direction < 0 && t < now - 20) {
                target = t;
            }
        }
        if (target != null) {
            replay.seek(target);
        }
    }

    /** Every frame */
    public void update() {
        if (view == null) {
            return;
        }
        // the Blackbox mode's own panel: hidden in the others (docs/simulator.md "What is shown")
        boolean show = gaitControls.getView().isReplay();
        if (show != shown) {
            shown = show;
            view.setActive(show);
            if (!show) {
                replay.setPlaying(false);
            }
        }
        // what it shows but can't do now: disabled with the reason
        String noFile = replay.getFile() == null ? "Load a recording first: Newest, Load, or From robot" : null;
        for (Element e : playing) {
            e.setDisabled(noFile);
        }
        robotList.setDisabled(robotLink.isConnected() ? null : "Connect to the robot first - its recordings are listed from it");
        if (!show) {
            return;
        }
        List<RobotRecordings.Item> items = robotItems;
        if (items != null) {
            robotItems = null;
            showRobotOptions(items, "no complete recordings on the robot");
        }
        Path file = downloaded;
        if (file != null) {
            downloaded = null;
            path.set(file.toString());
            load(false);
        }
        play.setText(replay.isPlaying() ? "Pause" : "Play");
        speed.setText(SPEEDS[speedIndex] + "x");
        timeline.setPosition(replay.getTimeMs());
        if (--framesToStatus > 0) {
            return;
        }
        framesToStatus = 5;
        status.set(describe());
    }

    /** The loaded recording's file name, null if none (the view label) */
    public String recordingName() {
        BlackboxFile file = replay.getFile();
        return file != null ? file.getPath().getFileName().toString() : null;
    }

    private String describe() {
        if (!message.isEmpty()) {
            return message;
        }
        BlackboxFile file = replay.getFile();
        BlackboxFile.Tick t = replay.currentTick();
        if (file == null || t == null) {
            return "Load a black box recording: From robot (connected), or Newest / Load from the disk";
        }
        long now = replay.getTimeMs();
        String clock = file.wallClock(now);
        String last = "";
        for (BlackboxFile.Event e : file.getEvents()) {
            if (e.ms <= now && e.code != BlackboxFile.EV_CLOCK) {
                last = e.describe();
            }
        }
        // the time and the last event - the rest in the stats panel (StatsControls)
        return String.format("%.2f / %.1f s%s | %s", (now - file.getStartMs()) / 1000.0,
                (file.getEndMs() - file.getStartMs()) / 1000.0, clock.isEmpty() ? "" : " " + clock,
                last.isEmpty() ? "-" : last);
    }
}
