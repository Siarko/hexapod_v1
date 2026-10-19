package pl.siarko.sketch.ui.configurators;

import pl.siarko.di.AutoDependency;
import pl.siarko.sketch.io.BlackboxFile;
import pl.siarko.sketch.io.RobotLink;
import pl.siarko.sketch.kinematics.gait.GaitController;
import pl.siarko.sketch.kinematics.gait.ReplayGait;
import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.element.Button;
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

/**
 * The replay panel at the bottom of the window (mode Blackbox): a black box recording -
 * path (a file or a directory: its newest recording), Newest, Load, Play / Pause, speed, jumps between the
 * events; a status line; the time line with the events (click / drag to seek).
 */
public class ReplayControls extends AbstractUiConfigurator {

    private static final float[] SPEEDS = {0.1f, 0.25f, 0.5f, 1, 2};

    private final GUI gui;
    @AutoDependency
    private ReplayGait replay;
    @AutoDependency
    private GaitControls gaitControls;
    @AutoDependency
    private RobotLink robotLink;

    private Element view;
    private Input path;
    private Button play, speed;
    private Label status;
    private Timeline timeline;
    private final List<Long> eventTimes = new ArrayList<>();
    private boolean shown = true;
    private int speedIndex = 3;
    private int framesToStatus = 0;
    private String message = "";

    public ReplayControls(GUI gui) {
        this.gui = gui;
    }

    @Override
    public void configure() {
        view = gui.getById("replayView");
        if (view == null) {
            view = gui.getById("replayPanel");
        }
        path = gui.getById(Input.class, "replayPath");
        path.set(defaultDirectory().toString());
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
    }

    /** firmware/blackbox (tools/blackbox.py pull from firmware/) - from sim/ or the repository root */
    private static Path defaultDirectory() {
        for (String candidate : new String[]{"../firmware/blackbox", "firmware/blackbox", "blackbox"}) {
            Path p = Path.of(candidate).toAbsolutePath().normalize();
            if (Files.isDirectory(p)) {
                return p;
            }
        }
        return Path.of("../firmware/blackbox").toAbsolutePath().normalize();
    }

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
        boolean show = gaitControls.getSelectedGait() == GaitController.GAIT_ID.REPLAY;
        if (show != shown) {
            shown = show;
            view.setActive(show);
            if (!show) {
                replay.setPlaying(false);
            }
        }
        if (!show) {
            return;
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

    private String describe() {
        if (!message.isEmpty()) {
            return message;
        }
        BlackboxFile file = replay.getFile();
        BlackboxFile.Tick t = replay.currentTick();
        if (file == null || t == null) {
            return "Load a black box recording (tools/blackbox.py pull from firmware/, then Newest)";
        }
        long now = replay.getTimeMs();
        String clock = file.wallClock(now);
        String last = "";
        for (BlackboxFile.Event e : file.getEvents()) {
            if (e.ms <= now && e.code != BlackboxFile.EV_CLOCK) {
                last = e.describe();
            }
        }
        String battery = (t.flags & BlackboxFile.FLAG_BATTERY_VALID) != 0 ? String.format("%.2f V", t.batteryV) : "battery ?";
        String governor = t.governor < 0.97f ? String.format(" governor %.0f%%", t.governor * 100) : "";
        return String.format("%.2f / %.1f s%s | %s %s | h %.0f | %.0f mm/s%s | %s | tick %.1f ms | %s",
                (now - file.getStartMs()) / 1000.0, (file.getEndMs() - file.getStartMs()) / 1000.0,
                clock.isEmpty() ? "" : " " + clock, t.modeName(), t.mode == 2 || t.mode == 4 ? t.postureName() : "",
                t.pose[2], replay.actualSpeed(), governor, battery, t.workUs / 1000.0,
                last.isEmpty() ? "-" : last);
    }
}
