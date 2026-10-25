package pl.siarko.sketch.kinematics.gait;

import pl.siarko.robot.RobotGeometry;
import pl.siarko.robot.gait.GaitPlanner;
import pl.siarko.robot.BodyPose;
import pl.siarko.robot.JointAngles;
import pl.siarko.sketch.kinematics.JointLoad;
import pl.siarko.sketch.io.BlackboxFile;
import processing.core.PApplet;

/**
 * A black box recording played back (firmware/src/blackbox): the recorded joint angles through the servo
 * model, in the recording's own time scaled by the playback speed - slow motion shows what the legs did
 * before a stall or a voltage dip. Seeking replays the second before the target so the servo model is
 * where the servos were.
 */
public class ReplayGait implements IGait {

    /** Seeking: the servo model gets this much of the recording before the target, ms */
    private static final long PREROLL_MS = 1000;
    private static final int LEG_COUNT = RobotGeometry.LEG_COUNT;

    private BlackboxFile file;
    private ServoMonitor servos = new ServoMonitor(LEG_COUNT);
    private final float[] commanded = new float[LEG_COUNT * 3];
    private final BodyPose pose = new BodyPose();
    /** The IMU's tilt of the pose shown {roll, pitch}, valid while hasMeasuredTilt */
    private final float[] measuredTilt = new float[2];
    private boolean hasMeasuredTilt;
    /** The pose of the tick before the last one and the one drawn (getDrawnPose) */
    private final BodyPose previousPose = new BodyPose(), drawnPose = new BodyPose();
    /** Recording time of the last played tick, ms, and its time since the one before, ms */
    private long tickMs;
    private long tickDtMs = Math.round(GaitPlanner.TICK * 1000);
    private final JointAngles angles = new JointAngles();
    /** Recording time shown now, ms; the next tick to play */
    private double timeMs;
    private int next;
    private boolean playing = false;
    private float speed = 1;
    private long lastNanos = 0;
    private boolean any = false;

    @Override
    public GaitController.GAIT_ID getId() {
        return GaitController.GAIT_ID.REPLAY;
    }

    public void load(BlackboxFile file) {
        this.file = file;
        playing = false;
        seek(file.getStartMs());
    }

    public BlackboxFile getFile() {
        return file;
    }

    /** Show the recording at ms (paused or playing on from there) */
    public void seek(long ms) {
        if (file == null || file.getTicks().isEmpty()) {
            return;
        }
        ms = Math.max(file.getStartMs(), Math.min(file.getEndMs(), ms));
        servos = new ServoMonitor(LEG_COUNT);
        any = false;
        hasMeasuredTilt = false;
        next = file.tickIndexAt(ms - PREROLL_MS);
        timeMs = file.getTicks().get(next).ms;
        playTo(ms);
    }

    /** Play the ticks up to recording time ms through the servo model */
    private void playTo(double ms) {
        var ticks = file.getTicks();
        while (next < ticks.size() && ticks.get(next).ms <= ms) {
            BlackboxFile.Tick t = ticks.get(next++);
            if (any) {
                servos.advance((float) ((t.ms - timeMs) / 1000));
            }
            timeMs = t.ms;
            for (int i = 0; i < LEG_COUNT; i++) {
                if ((t.driven & (1 << i)) != 0) {
                    System.arraycopy(t.joints, i * 3, commanded, i * 3, 3);
                }
            }
            previousPose.set(pose);
            pose.set(t.pose[0], t.pose[1], t.pose[2], t.pose[3], t.roll, t.pitch);
            hasMeasuredTilt = t.hasImu;
            measuredTilt[0] = t.imuRoll;
            measuredTilt[1] = t.imuPitch;
            if (!any) {
                previousPose.set(pose);
            }
            tickDtMs = any && t.ms > tickMs ? t.ms - tickMs : Math.round(GaitPlanner.TICK * 1000);
            tickMs = t.ms;
            servos.afterTick(commanded, pose, t.swinging, GaitPlanner.TICK);
            any = true;
        }
        if (any && ms > timeMs) {
            servos.advance((float) ((ms - timeMs) / 1000));
            timeMs = ms;
        }
    }

    @Override
    public void advance(MovementController movementController) {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0 : Math.min(0.1, (now - lastNanos) / 1e9);
        lastNanos = now;
        if (update(dt)) {
            for (int i = 0; i < LEG_COUNT; i++) {
                movementController.getLeg(i).setAngles(servos.getModelAngles(i, angles));
            }
        }
    }

    /**
     * dt seconds of local time: while playing, the recording on by dt x speed (stops at its end).
     * @return a tick was played (the legs have angles to show)
     */
    boolean update(double dt) {
        if (file == null) {
            return false;
        }
        if (playing) {
            playTo(timeMs + dt * 1000 * speed);
            if (next >= file.getTicks().size()) {
                playing = false;   // the end
            }
        }
        if (!any) {
            return false;
        }
        drawnPose.interpolate(previousPose, pose, (float) Math.min(1, (timeMs - tickMs) / tickDtMs));
        return true;
    }

    @Override
    public float[] getMeasuredTilt() {
        return hasMeasuredTilt ? measuredTilt : null;
    }

    @Override
    public BodyPose getBodyPose() {
        return pose;
    }

    @Override
    public BodyPose getDrawnPose() {
        return any ? drawnPose : pose;
    }

    @Override
    public void renderWorld(PApplet sketch) {
        if (any) {
            servos.renderTrails(sketch);
            servos.renderPlannedLegs(sketch);
        }
    }

    @Override
    public JointLoad getJointLoad() {
        return servos.getLoad();
    }

    @Override
    public ServoMonitor getServos() {
        return servos;
    }

    public boolean isPlaying() {
        return playing;
    }

    public void setPlaying(boolean playing) {
        if (playing && file != null && next >= file.getTicks().size()) {
            seek(file.getStartMs());   // at the end: from the start again
        }
        this.playing = playing && file != null;
    }

    public float getSpeed() {
        return speed;
    }

    public void setSpeed(float speed) {
        this.speed = speed;
    }

    /** Recording time shown now, ms */
    public long getTimeMs() {
        return (long) timeMs;
    }

    /** The tick shown now, null before loading */
    public BlackboxFile.Tick currentTick() {
        if (file == null || file.getTicks().isEmpty()) {
            return null;
        }
        return file.getTicks().get(Math.max(0, next - 1));
    }

    /** Body speed over the last half second of the recording, mm/s */
    public float actualSpeed() {
        if (file == null || next < 2) {
            return 0;
        }
        var ticks = file.getTicks();
        BlackboxFile.Tick now = ticks.get(next - 1);
        BlackboxFile.Tick then = ticks.get(file.tickIndexAt(now.ms - 500));
        if (now.ms == then.ms) {
            return 0;
        }
        return (float) (Math.hypot(now.pose[0] - then.pose[0], now.pose[1] - then.pose[1]) * 1000 / (now.ms - then.ms));
    }
}
