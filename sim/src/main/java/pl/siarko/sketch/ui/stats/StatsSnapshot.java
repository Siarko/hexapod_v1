package pl.siarko.sketch.ui.stats;

import pl.siarko.sketch.kinematics.gait.ServoMonitor;

import java.util.ArrayList;
import java.util.List;

/**
 * What the stats panel shows, from whichever source the 3D view shows (StatsSources): the robot live, a black box
 * recording at the playhead, or the local simulation. Unknown values: NaN / -1 / null - the panel shows "—", disabled
 * with the reason (a section the source never has is hidden - StatsControls).
 * Units as shown: V, ms, %, KB, mm, mm/s, deg.
 */
public final class StatsSnapshot {

    public enum Source { LOCAL, ROBOT, RECORDING }

    public Source source = Source.LOCAL;
    /** A recording source with no recording loaded: nothing at all to show */
    public boolean noRecording;
    /** The data's own clock, ms (the robot's millis, the recording's tick, the local time) - the charts' time axis */
    public long timeMs;
    /** Things to see at once: no control, servos cut, tipped over, the protocol mismatch... */
    public final List<String> warnings = new ArrayList<>();

    // the board
    public float batteryV, batteryMinV;
    /** The longest control tick's work lately, ms; overruns since the robot's boot */
    public float tickMs;
    public long overruns;
    /** Each core's load, % */
    public int cpu0, cpu1;
    public int heapKb, heapLargestKb;
    /** Who controls the robot (app / simulator / serial / none) */
    public String controller;
    /** Telemetry later than at its best, ms; samples the robot lost */
    public long linkLateMs, samplesLost;
    /** The black box: recording (with the marks), null if not */
    public String blackbox;

    // the gait
    public String mode, posture;
    public float heightMm;
    /** The body's speed over the floor and the planner's commanded one, mm/s; the speed governor's share (1 = none) */
    public float speed, speedCommanded, governor;
    /** The stability margin and the one required, mm */
    public float margin, marginRequired;
    /** The tilt the gait commands, deg */
    public float tiltRollDeg, tiltPitchDeg;

    // the IMU
    public boolean hasImu;
    /** Tilt from vertical, deg; roll / pitch (NaN beyond the usable tilt); upright / tipped / upside down */
    public float imuTiltDeg, imuRollDeg, imuPitchDeg;
    public String imuState;
    /** levelled / levelled (auto) / NOT levelled, or the calibration in progress / failed */
    public String imuLevel;
    public boolean levelOn, levelLimited, levelFrozen;
    /** LEVEL's correction and the floor's measured slope, deg */
    public float levelRollDeg, levelPitchDeg, floorRollDeg, floorPitchDeg;

    // the servos (the model's estimate from the commands)
    public ServoMonitor.Stats servos;

    public StatsSnapshot() {
        reset();
    }

    public StatsSnapshot reset() {
        source = Source.LOCAL;
        noRecording = false;
        timeMs = 0;
        warnings.clear();
        batteryV = batteryMinV = tickMs = Float.NaN;
        overruns = -1;
        cpu0 = cpu1 = heapKb = heapLargestKb = -1;
        controller = null;
        linkLateMs = samplesLost = -1;
        blackbox = null;
        mode = posture = null;
        heightMm = speed = speedCommanded = governor = margin = marginRequired = Float.NaN;
        tiltRollDeg = tiltPitchDeg = Float.NaN;
        hasImu = false;
        imuTiltDeg = imuRollDeg = imuPitchDeg = Float.NaN;
        imuState = imuLevel = null;
        levelOn = levelLimited = levelFrozen = false;
        levelRollDeg = levelPitchDeg = floorRollDeg = floorPitchDeg = Float.NaN;
        servos = null;
        return this;
    }
}
