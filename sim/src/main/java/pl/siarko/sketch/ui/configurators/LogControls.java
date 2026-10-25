package pl.siarko.sketch.ui.configurators;

import pl.siarko.di.AutoDependency;
import pl.siarko.sketch.io.BlackboxFile;
import pl.siarko.sketch.io.LogEntry;
import pl.siarko.sketch.io.RobotLink;
import pl.siarko.sketch.kinematics.gait.ReplayGait;
import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.uiLib.element.Label;
import pl.siarko.sketch.uiLib.element.LogList;

import java.awt.Color;
import java.time.Instant;
import java.time.ZoneId;
import java.time.format.DateTimeFormatter;
import java.util.ArrayDeque;

/**
 * The log panel under the replay panel (docs/simulator.md Log): live - the robot's events as they happen (its
 * "event" message, the black box's words) and the simulator's own (connected, control, errors), kept while another
 * mode is shown; Blackbox - the loaded recording's events, the line of the playhead highlighted, a click seeks there.
 * Shown in every mode; with neither a robot nor a recording it is disabled, saying so.
 */
public class LogControls extends AbstractUiConfigurator {

    private static final int LIVE_KEPT = 1000;
    private static final DateTimeFormatter CLOCK = DateTimeFormatter.ofPattern("HH:mm:ss").withZone(ZoneId.systemDefault());

    private final GUI gui;
    @AutoDependency
    private RobotLink robotLink;
    @AutoDependency
    private ReplayGait replay;
    @AutoDependency
    private GaitControls gaitControls;

    private LogList list;
    private Label header;
    private Element panel;
    /** The live lines (the list shows them unless a recording is shown) */
    private final ArrayDeque<LogEntry> live = new ArrayDeque<>();
    /** What the list holds now: the live lines, or this recording's events (null = live) */
    private BlackboxFile shownFile = null;
    private boolean showingLive = true;
    private int highlighted = Integer.MIN_VALUE;

    public LogControls(GUI gui) {
        this.gui = gui;
    }

    @Override
    public void configure() {
        list = gui.getById(LogList.class, "logList");
        header = gui.getById(Label.class, "logHeader");
        panel = gui.getById("logPanel");
        if (list != null) {
            list.setClickHandler(ms -> {
                if (!showingLive) {
                    replay.seek(ms);
                }
            });
        }
    }

    /** Every frame */
    public void update() {
        if (list == null) {
            return;
        }
        // the live lines always (they keep coming while a recording is shown)
        for (LogEntry e; (e = robotLink.pollLog()) != null; ) {
            live.addLast(e);
            if (live.size() > LIVE_KEPT) {
                live.removeFirst();
            }
            if (showingLive) {
                add(e, CLOCK.format(Instant.ofEpochMilli(e.wallMs())), e.wallMs());
            }
        }
        boolean replaying = gaitControls.getView().isReplay();
        BlackboxFile file = replaying ? replay.getFile() : null;
        if (replaying) {
            if (showingLive || file != shownFile) {
                showRecording(file);
            }
            long at = file != null ? replay.getTimeMs() : Long.MIN_VALUE;
            list.setHighlight(at);
            int line = (int) (at / 100);   // the highlight moved on: keep it in sight
            if (line != highlighted) {
                highlighted = line;
                list.showHighlight();
            }
            header.set(file != null ? "LOG · " + file.getPath().getFileName() + " (click a line: go there)" : "LOG · the recording");
            panel.setDisabled(file != null ? null : "Load a recording first: Newest, Load or From robot (above)");
        } else {
            if (!showingLive) {
                showLive();
            }
            header.set(robotLink.isConnected() ? "LOG · the robot and the link" : "LOG");
            panel.setDisabled(robotLink.isConnected() || !live.isEmpty() ? null
                    : "Connect to the robot (its events show here as they happen) or play a recording (Blackbox)");
        }
    }

    private void showLive() {
        showingLive = true;
        shownFile = null;
        list.clear();
        list.setHighlight(Long.MIN_VALUE);
        for (LogEntry e : live) {
            add(e, CLOCK.format(Instant.ofEpochMilli(e.wallMs())), e.wallMs());
        }
    }

    private void showRecording(BlackboxFile file) {
        showingLive = false;
        shownFile = file;
        highlighted = Integer.MIN_VALUE;
        list.clear();
        if (file == null) {
            return;
        }
        for (BlackboxFile.Event e : file.getEvents()) {
            if (LogEntry.hidden(e)) {
                continue;
            }
            String clock = file.wallClock(e.ms);
            String time = clock.isEmpty() ? String.format("%.1f s", (e.ms - file.getStartMs()) / 1000.0) : clock;
            add(LogEntry.of(e, 0), time, e.ms);
        }
    }

    private void add(LogEntry e, String time, long key) {
        list.add(time, e.text(), color(e.level()), key);
    }

    static Color color(LogEntry.Level level) {
        return switch (level) {
            case ERROR -> StatsControls.BAD;
            case WARN -> StatsControls.WARN;
            case GOOD -> StatsControls.GOOD;
            case MARK -> new Color(110, 170, 255);
            default -> null;
        };
    }
}
