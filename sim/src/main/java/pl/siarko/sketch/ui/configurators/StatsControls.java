package pl.siarko.sketch.ui.configurators;

import pl.siarko.robot.gait.GaitConfig;
import pl.siarko.di.AutoDependency;
import pl.siarko.sketch.io.BlackboxFile;
import pl.siarko.sketch.io.RobotLink;
import pl.siarko.sketch.kinematics.gait.FreeGait;
import pl.siarko.sketch.kinematics.gait.GaitController;
import pl.siarko.sketch.kinematics.gait.ReplayGait;
import pl.siarko.sketch.kinematics.gait.RobotGait;
import pl.siarko.sketch.kinematics.gait.ServoMonitor;
import pl.siarko.sketch.ui.stats.StatsIcons;
import pl.siarko.sketch.ui.stats.StatsSnapshot;
import pl.siarko.sketch.ui.stats.StatsSources;
import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.element.Chart;
import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.uiLib.element.Label;
import pl.siarko.sketch.uiLib.style.color.Background;
import pl.siarko.sketch.uiLib.style.color.Text;
import processing.data.JSONObject;

import java.awt.Color;
import java.util.List;
import java.util.Locale;

/**
 * The stats panel at the bottom of the left panel (docs/simulator.md Stats panel): what the 3D view shows - the robot
 * live, a recording at the playhead, the local simulation - as rows with icons (StatsSnapshot), the warnings on top,
 * and charts of the board over the last 10 s (tick, CPU, heap, battery). A row without a value is hidden, a section
 * without rows too.
 */
public class StatsControls extends AbstractUiConfigurator {

    static final Color NORMAL = new Color(225, 225, 225);
    static final Color GOOD = new Color(120, 215, 120);
    static final Color WARN = new Color(240, 195, 70);
    static final Color BAD = new Color(255, 95, 80);
    static final Color DIM = new Color(150, 150, 150);
    /** The warnings line: none (grey) / some (red) */
    static final Color WARNINGS_NONE = new Color(60, 60, 60), WARNINGS_SOME = new Color(110, 20, 10);
    /** The chart window, ms */
    static final long WINDOW_MS = 10000;
    /** The tick's period: work over it is an overrun, ms */
    static final float TICK_MS = 20;
    /** The firmware's low battery: per cell (batteryMath.h LOW_CELL_V), V; a warning below WARN_CELL_V */
    static final float LOW_CELL_V = 3.5f, WARN_CELL_V = 3.7f;
    /** Planner legs (RobotGeometry.LEGS order) */
    private static final String[] LEGS = {"LF", "LM", "LB", "RB", "RM", "RF"};
    private static final String[] JOINTS = {"coxa", "femur", "tibia"};
    private static final int FRAMES_PER_UPDATE = 6;

    private final GUI gui;
    @AutoDependency
    private GaitController gaitController;
    @AutoDependency
    private RobotLink robotLink;
    @AutoDependency
    private RobotGait robotGait;
    @AutoDependency
    private ReplayGait replay;

    private final StatsSnapshot snapshot = new StatsSnapshot();
    private Element panel;
    private Label warnings;
    private Row battery, tick, link, record, body, speed, margin, imu, levelling, load, servoMotion;
    private Element headerBoard, headerMotion, headerImu, headerServos, headerCharts;
    private Element chartTickRow, chartCpuRow, chartMemoryRow, chartBatteryRow;
    private Chart chartTick, chartCpu, chartMemory, chartBattery;
    private int tickSeries, cpu0Series, cpu1Series, heapSeries, largestSeries, batterySeries;
    private int framesToUpdate = 0;
    /** Live: the robotState last put into the charts (a new object = a new state); its cell count for the limits */
    private JSONObject chartedState;
    private int chartedCells = 0;
    /** A recording: the file and the playhead the charts were filled for */
    private BlackboxFile chartedFile;
    private long chartedTime = Long.MIN_VALUE;
    private StatsSnapshot.Source chartedSource;
    private final float marginDefault = new GaitConfig().minStabilityMargin;

    /** A row: its container (shown / hidden) and its text */
    private record Row(Element container, Label text) {
    }

    public StatsControls(GUI gui) {
        this.gui = gui;
    }

    @Override
    public void configure() {
        panel = gui.getById("statsPanel");
        if (panel == null) {
            return;
        }
        StatsIcons.register();
        warnings = gui.getById(Label.class, "statWarnings");
        battery = row("Battery");
        tick = row("Tick");
        link = row("Link");
        record = row("Record");
        body = row("Body");
        speed = row("Speed");
        margin = row("Margin");
        imu = row("Imu");
        levelling = row("Levelling");
        load = row("Load");
        servoMotion = row("ServoMotion");
        headerBoard = gui.getById("statHeaderBoard");
        headerMotion = gui.getById("statHeaderMotion");
        headerImu = gui.getById("statHeaderImu");
        headerServos = gui.getById("statHeaderServos");
        headerCharts = gui.getById("statHeaderCharts");
        chartTick = gui.getById(Chart.class, "chartTick");
        chartCpu = gui.getById(Chart.class, "chartCpu");
        chartMemory = gui.getById(Chart.class, "chartMemory");
        chartBattery = gui.getById(Chart.class, "chartBattery");
        chartTickRow = chartTick;
        chartCpuRow = chartCpu;
        chartMemoryRow = chartMemory;
        chartBatteryRow = chartBattery;
        tickSeries = chartTick.addSeries(NORMAL);
        chartTick.addLine(TICK_MS, BAD);
        cpu0Series = chartCpu.addSeries(new Color(90, 190, 230));
        cpu1Series = chartCpu.addSeries(new Color(240, 160, 60));
        heapSeries = chartMemory.addSeries(GOOD);
        largestSeries = chartMemory.addSeries(new Color(120, 150, 120));
        batterySeries = chartBattery.addSeries(WARN);
    }

    private Row row(String id) {
        return new Row(gui.getById("statRow" + id), gui.getById(Label.class, "stat" + id));
    }

    /** Every frame: the rows a few times a second, the charts as their data comes */
    public void update() {
        if (panel == null || --framesToUpdate > 0) {
            return;
        }
        framesToUpdate = FRAMES_PER_UPDATE;
        long now = System.currentTimeMillis();
        GaitController.GAIT_ID id = gaitController.getActiveGait().getId();
        if (id == GaitController.GAIT_ID.REPLAY) {
            StatsSources.recording(snapshot, replay);
        } else if (id == GaitController.GAIT_ID.ROBOT || (id == GaitController.GAIT_ID.MANUAL && robotLink.isConnected())) {
            StatsSources.robot(snapshot, robotLink, robotLink.getState(), robotGait, now);
        } else if (id == GaitController.GAIT_ID.MANUAL) {
            StatsSources.localManual(snapshot, gaitController.getActiveGait(), now);
        } else {
            StatsSources.local(snapshot, (FreeGait) gaitController.getGaitById(GaitController.GAIT_ID.FREE), now);
        }
        sections(snapshot, id == GaitController.GAIT_ID.MANUAL);
        show(snapshot);
        updateCharts(snapshot, now);
    }

    // ------------------------------------------------------------------ rows

    /**
     * What the source never has is hidden (docs/simulator.md "What is shown"): the local simulation has no board and
     * no IMU, the local Manual puppet no gait (nor a servo model); what it has but lacks now stays, "—" disabled with the reason
     */
    private void sections(StatsSnapshot s, boolean manual) {
        boolean local = s.source == StatsSnapshot.Source.LOCAL;
        for (Element e : List.of(headerBoard, battery.container(), tick.container(), link.container(), record.container(),
                headerImu, imu.container(), levelling.container(), headerCharts, chartTick, chartCpu, chartMemory, chartBattery)) {
            e.setActive(!local);
        }
        for (Element e : List.of(headerMotion, body.container(), speed.container(), margin.container())) {
            e.setActive(!(local && manual));
        }
        // the puppet has no servo model of its own (ManualControlGait)
        for (Element e : List.of(headerServos, load.container(), servoMotion.container())) {
            e.setActive(!(local && manual && s.servos == null));
        }
    }

    static final String NO_RECORDING = "Load a recording first: Newest, Load or From robot (the panel at the bottom)";
    static final String NO_BOARD = "The local simulation has no board - connect to the robot or play a recording";
    static final String NO_STATE = "No robotState from the robot (5 Hz) - the link is late or down";

    /** Set while showing an empty recording source: every row's reason */
    private String everyReason = null;

    void show(StatsSnapshot s) {
        everyReason = s.noRecording ? NO_RECORDING : null;
        boolean local = s.source == StatsSnapshot.Source.LOCAL, robot = s.source == StatsSnapshot.Source.ROBOT;
        if (s.warnings.isEmpty()) {
            warnings.set("no warnings");
            warnings.getStyleContainer().set(new Background(WARNINGS_NONE)).set(new Text(DIM));
        } else {
            warnings.set(String.join(" · ", s.warnings));
            warnings.getStyleContainer().set(new Background(WARNINGS_SOME)).set(new Text(NORMAL));
        }
        int cells = cells(s.batteryV);
        set(battery, Float.isNaN(s.batteryV) ? null : String.format(Locale.ROOT, "%.2f V", s.batteryV)
                        + (Float.isNaN(s.batteryMinV) ? "" : String.format(Locale.ROOT, "  min %.2f", s.batteryMinV)),
                Float.isNaN(s.batteryV) ? null : s.batteryV < cells * LOW_CELL_V ? BAD : s.batteryV < cells * WARN_CELL_V ? WARN : GOOD,
                local ? NO_BOARD : robot ? "No battery reading - the servo power is off or below range"
                        : "No battery reading in the recording here");
        set(tick, Float.isNaN(s.tickMs) ? null : String.format(Locale.ROOT, "tick %.1f ms", s.tickMs)
                        + (s.overruns > 0 ? " · " + s.overruns + " over" : ""),
                Float.isNaN(s.tickMs) ? null : s.tickMs > TICK_MS ? BAD : s.tickMs > TICK_MS * 0.8f ? WARN : NORMAL,
                local ? NO_BOARD : NO_STATE);
        StringBuilder l = new StringBuilder();
        if (s.controller != null) {
            l.append(s.controller.equals("none") ? "nobody controls" : s.controller + " controls");
        }
        if (s.linkLateMs >= 100) {
            l.append(" · late ").append(s.linkLateMs).append(" ms");
        }
        if (s.samplesLost > 0) {
            l.append(" · lost ").append(s.samplesLost);
        }
        set(link, l.length() == 0 ? null : l.toString(), s.linkLateMs >= 100 || s.samplesLost > 0 ? WARN : NORMAL,
                local ? NO_BOARD : robot ? NO_STATE : "No system record yet (one a second)");
        set(record, s.blackbox, NORMAL, local ? NO_BOARD : "The black box is not recording - it records in walk / manual");
        StringBuilder b = new StringBuilder();
        if (s.mode != null && !local) {
            b.append(s.mode);
        }
        if (s.posture != null) {
            b.append(b.length() > 0 ? " · " : "").append(s.posture);
        }
        if (!Float.isNaN(s.heightMm)) {
            b.append(String.format(Locale.ROOT, " · %.0f mm", s.heightMm));
        }
        set(body, b.length() == 0 ? null : b.toString(), NORMAL, NO_STATE);
        String sp = null;
        if (!Float.isNaN(s.speed)) {
            sp = String.format(Locale.ROOT, "%.0f", s.speed)
                    + (Float.isNaN(s.speedCommanded) ? "" : String.format(Locale.ROOT, " / %.0f", s.speedCommanded)) + " mm/s"
                    + (!Float.isNaN(s.governor) && s.governor < 0.95f ? String.format(Locale.ROOT, " · gov %.0f%%", s.governor * 100) : "");
        }
        String noGait = robot ? "No telemetry - the robot streams it in walk / manual" : "Not walking here (no gait)";
        set(speed, sp, !Float.isNaN(s.governor) && s.governor < 0.5f ? WARN : NORMAL, noGait);
        float required = Float.isNaN(s.marginRequired) ? marginDefault : s.marginRequired;
        set(margin, Float.isNaN(s.margin) ? null : String.format(Locale.ROOT, "margin %.0f mm (min %.0f)", s.margin, required),
                Float.isNaN(s.margin) ? null : s.margin < required ? BAD : s.margin < required * 2 ? WARN : GOOD,
                robot ? "Fewer than three feet down, or no telemetry" : noGait);
        String i = null;
        Color ic = NORMAL;
        if (s.hasImu) {
            i = Float.isNaN(s.imuRollDeg) ? String.format(Locale.ROOT, "tilt %.0f° (%s)", s.imuTiltDeg, s.imuState)
                    : String.format(Locale.ROOT, "tilt %.1f°  r %+.1f  p %+.1f", s.imuTiltDeg, s.imuRollDeg, s.imuPitchDeg);
            ic = s.imuTiltDeg > 45 ? BAD : NORMAL;
        }
        if (s.imuLevel != null) {
            i = (i == null ? "" : i + "\n") + s.imuLevel;
            if (s.imuLevel.startsWith("NOT") || s.imuLevel.contains("failed")) {
                ic = WARN;
            }
        }
        set(imu, i, ic, local ? "The local simulation has no IMU - the robot's shows when connected"
                : robot ? "No IMU reading from the robot" : "No IMU reading in the recording here");
        String lv = null;
        if (s.levelOn) {
            lv = Float.isNaN(s.levelRollDeg) ? "LEVEL on"
                    : String.format(Locale.ROOT, "LEVEL r %+.1f  p %+.1f", s.levelRollDeg, s.levelPitchDeg);
            if (!Float.isNaN(s.floorRollDeg)) {
                lv += String.format(Locale.ROOT, "\nfloor r %+.1f  p %+.1f", s.floorRollDeg, s.floorPitchDeg);
            }
            if (s.levelLimited) {
                lv += "\nslope beyond range";
            } else if (s.levelFrozen) {
                lv += "\nno IMU: held";
            }
        }
        set(levelling, lv, s.levelLimited || s.levelFrozen ? WARN : NORMAL,
                local ? "LEVEL works on the robot (its IMU) - not in the local simulation" : "LEVEL is off");
        ServoMonitor.Stats sv = s.servos;
        set(load, sv == null ? null : String.format(Locale.ROOT, "load %.0f%% %s", sv.load() * 100, joint(sv.loadJoint())),
                sv == null ? null : sv.load() > 0.8f ? BAD : sv.load() > 0.6f ? WARN : NORMAL, "No servo model here");
        String m = null;
        if (sv != null) {
            m = String.format(Locale.ROOT, "lag %.0f° %s", Math.toDegrees(sv.lag()), joint(sv.lagJoint()));
            if (!Float.isNaN(sv.stepPlanned())) {
                m += String.format(Locale.ROOT, "\nstep %.0f→%.0f mm · land +%.0f ms", sv.stepPlanned(), sv.stepReached(), sv.landingMs());
            }
        }
        set(servoMotion, m, NORMAL, "No servo model here");
    }

    private static String joint(int j) {
        return LEGS[(j / 3) % LEGS.length] + " " + JOINTS[j % 3];
    }

    /** The battery's cell count from its voltage (a LiPo cell 3.3..4.2 V) - 0 without a value */
    static int cells(float volts) {
        return Float.isNaN(volts) ? 0 : Math.max(1, Math.round(volts / 3.85f));
    }

    /** A row: its text and colour, or "—" disabled with the reason (never hidden - the user's convention) */
    private void set(Row row, String text, Color color, String reasonIfNone) {
        if (everyReason != null) {
            reasonIfNone = everyReason;
        }
        if (text != null) {
            row.container.setDisabled((String) null);
            if (!text.equals(row.text.get())) {
                row.text.set(text);
            }
            Color c = color != null ? color : NORMAL;
            Text current = row.text.getCalculatedStyle(Text.class);
            if (current == null || !c.equals(current.get())) {
                row.text.getStyleContainer().set(new Text(c));
            }
        } else {
            row.container.setDisabled(reasonIfNone);
            row.text.set("—");
            row.text.getStyleContainer().set(new Text(NORMAL));
        }
    }

    // ------------------------------------------------------------------ charts

    private void updateCharts(StatsSnapshot s, long now) {
        boolean board = s.source != StatsSnapshot.Source.LOCAL;
        String noCharts = !board ? NO_BOARD : s.noRecording ? NO_RECORDING : null;
        chartTickRow.setDisabled(noCharts);
        chartCpuRow.setDisabled(noCharts);
        chartMemoryRow.setDisabled(noCharts);
        chartBatteryRow.setDisabled(noCharts != null ? noCharts
                : Float.isNaN(s.batteryV) ? "No battery reading - the servo power is off or below range" : null);
        if (s.source != chartedSource) {
            chartedSource = s.source;
            clearCharts();
        }
        if (!board) {
            return;
        }
        if (s.source == StatsSnapshot.Source.ROBOT) {
            JSONObject state = robotLink.getState();
            if (state != null && state != chartedState) {
                chartedState = state;
                addPoints(s, now);
            }
            for (Chart c : List.of(chartTick, chartCpu, chartMemory, chartBattery)) {
                c.setNow(now);
            }
        } else {
            BlackboxFile file = replay.getFile();
            if (file != null && (file != chartedFile || Math.abs(s.timeMs - chartedTime) >= 40)) {
                chartedFile = file;
                chartedTime = s.timeMs;
                fillFromRecording(file, s.timeMs);
            }
        }
        values(s);
    }

    private void clearCharts() {
        for (Chart c : List.of(chartTick, chartCpu, chartMemory, chartBattery)) {
            c.clear();
            c.setNow(Long.MIN_VALUE);
        }
        chartedState = null;
        chartedFile = null;
        chartedTime = Long.MIN_VALUE;
    }

    private void addPoints(StatsSnapshot s, long t) {
        chartTick.add(tickSeries, t, s.tickMs);
        if (s.cpu0 >= 0) {
            chartCpu.add(cpu0Series, t, s.cpu0);
            chartCpu.add(cpu1Series, t, s.cpu1);
        }
        if (s.heapKb >= 0) {
            chartMemory.add(heapSeries, t, s.heapKb);
            chartMemory.add(largestSeries, t, s.heapLargestKb >= 0 ? s.heapLargestKb : Float.NaN);
        }
        chartBattery.add(batterySeries, t, s.batteryV);
        batteryLimit(cells(s.batteryV));
    }

    /** The recording's last WINDOW_MS up to the playhead: each tick's work and battery, each second's CPU / heap */
    private void fillFromRecording(BlackboxFile file, long at) {
        for (Chart c : List.of(chartTick, chartCpu, chartMemory, chartBattery)) {
            c.clear();
            c.setNow(at);
        }
        List<BlackboxFile.Tick> ticks = file.getTicks();
        float volts = Float.NaN;
        for (int k = file.tickIndexAt(at - WINDOW_MS); k < ticks.size() && ticks.get(k).ms <= at; k++) {
            BlackboxFile.Tick t = ticks.get(k);
            if (t.ms < at - WINDOW_MS) {
                continue;
            }
            chartTick.add(tickSeries, t.ms, t.workUs / 1000f);
            if ((t.flags & BlackboxFile.FLAG_BATTERY_VALID) != 0) {
                chartBattery.add(batterySeries, t.ms, t.batteryV);
                volts = t.batteryV;
            }
        }
        for (BlackboxFile.SystemRecord r : file.getSystem()) {
            if (r.ms < at - WINDOW_MS || r.ms > at) {
                continue;
            }
            chartCpu.add(cpu0Series, r.ms, 100 - r.idle[0] * 100);
            chartCpu.add(cpu1Series, r.ms, 100 - r.idle[1] * 100);
            chartMemory.add(heapSeries, r.ms, r.heapFree / 1024f);
            chartMemory.add(largestSeries, r.ms, r.heapLargest / 1024f);
        }
        batteryLimit(cells(volts));
    }

    /** The low battery line at the cell count's limit (once the count is known / when it changes) */
    private void batteryLimit(int cells) {
        if (cells != chartedCells) {
            chartedCells = cells;
            chartBattery.clearLines();
            if (cells > 0) {
                chartBattery.addLine(cells * LOW_CELL_V, BAD);
            }
        }
    }

    /** The headers' right side: the newest values */
    private void values(StatsSnapshot s) {
        chartTick.setValueText(Float.isNaN(s.tickMs) ? "" : String.format(Locale.ROOT, "%.1f", s.tickMs),
                Float.isNaN(s.tickMs) ? null : s.tickMs > TICK_MS ? BAD : null);
        chartCpu.setValueText(s.cpu0 < 0 ? "" : s.cpu0 + " / " + s.cpu1, null);
        chartMemory.setValueText(s.heapKb < 0 ? "" : s.heapKb + (s.heapLargestKb >= 0 ? " (" + s.heapLargestKb + ")" : ""), null);
        chartBattery.setValueText(Float.isNaN(s.batteryV) ? "" : String.format(Locale.ROOT, "%.2f", s.batteryV), null);
    }
}
