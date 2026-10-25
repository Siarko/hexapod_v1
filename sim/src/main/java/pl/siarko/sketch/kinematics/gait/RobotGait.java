package pl.siarko.sketch.kinematics.gait;

import pl.siarko.robot.gait.GaitPlanner;
import pl.siarko.robot.gait.SupportPolygon;
import pl.siarko.robot.BodyPose;
import pl.siarko.robot.JointAngles;
import pl.siarko.sketch.kinematics.JointLoad;
import pl.siarko.robot.RobotGeometry;
import pl.siarko.sketch.io.RobotLink;
import pl.siarko.sketch.io.RobotProtocol;
import processing.core.PApplet;

import java.awt.Color;

/**
 * The real robot: its telemetry (what its planner commanded every tick) through the servo model, like
 * FreeGait does with the local planner. The samples are played back in the robot's time, a little late -
 * Wi-Fi delivers them in bursts. The sticks go to the robot only when the link is the controller.
 */
public class RobotGait implements IGait {

    /** Playback this long after the robot, ms - covers the Wi-Fi jitter */
    private static final long PLAYBACK_DELAY_MS = 150;
    /** A sample later than this behind its playback time: start again from it, ms */
    private static final long RESYNC_MS = 500;

    private final RobotLink link;
    private final ServoMonitor servos = new ServoMonitor(RobotGeometry.LEG_COUNT);
    private final float[] commanded = new float[RobotGeometry.LEG_COUNT * 3];
    private final BodyPose pose = new BodyPose();
    /** The IMU's up vector of the pose shown, valid while hasMeasuredUp */
    private final float[] measuredUp = {0, 0, 1};
    private boolean hasMeasuredUp;
    private final float[] liveUp = new float[3];
    /** The pose of the sample before the last one and the one drawn (getDrawnPose) */
    private final BodyPose previousPose = new BodyPose(), drawnPose = new BodyPose();
    /** Local time the last sample was played at, ms, and its time since the one before, s */
    private double playedAt;
    private float playedDt = GaitPlanner.TICK;
    private final JointAngles angles = new JointAngles();
    /** Local time (ms) = robot time + offset; Long.MIN_VALUE = not synchronised */
    private long offset = Long.MIN_VALUE;
    private RobotProtocol.Sample pending;
    /** Local time the servo model has reached, ms */
    private double modelMs;
    private long lastSampleMs;
    private int lastDriven;
    private final float[] target = new float[RobotGeometry.LEG_COUNT * 3];
    private boolean any = false;
    /**
     * Derived from the telemetry (the robot doesn't send them): the body's speed over the floor, mm/s, smoothed over
     * SPEED_TIME; the stability margin - the body centre's distance inside the stance feet's polygon, mm (NaN: fewer
     * than three feet down). A level floor: the robot's own margin takes the measured slope too (the black box has it)
     */
    private float speed = Float.NaN, margin = Float.NaN;
    private static final float SPEED_TIME = 0.3f;
    private final SupportPolygon support = new SupportPolygon(RobotGeometry.LEG_COUNT);
    private final float[] foot = new float[3];

    public RobotGait(RobotLink link) {
        this.link = link;
    }

    @Override
    public GaitController.GAIT_ID getId() {
        return GaitController.GAIT_ID.ROBOT;
    }

    @Override
    public void advance(MovementController movementController) {
        if (update(System.nanoTime() / 1e6)) {
            for (int i = 0; i < RobotGeometry.LEG_COUNT; i++) {
                movementController.getLeg(i).setAngles(servos.getModelAngles(i, angles));
            }
        }
    }

    /**
     * The samples due by local time now (ms) played, the servo model advanced to it.
     * @return something was played since the start / the last resync (the legs have angles to show)
     */
    boolean update(double now) {
        while (true) {
            if (pending == null) {
                pending = link.pollSample();
                if (pending == null) {
                    break;
                }
                if (offset == Long.MIN_VALUE || pending.ms < lastSampleMs
                        || pending.ms + offset < now - RESYNC_MS) {
                    // first sample, the robot restarted or the stream stalled
                    offset = (long) now - pending.ms + PLAYBACK_DELAY_MS;
                    modelMs = pending.ms + offset;
                }
            }
            double at = pending.ms + offset;
            if (at > now) {
                break;
            }
            play(pending, at);
            pending = null;
        }
        if (any && now > modelMs) {
            servos.advance((float) ((now - modelMs) / 1000));
            modelMs = now;
        }
        if (!any) {
            return false;
        }
        drawnPose.interpolate(previousPose, pose, (float) Math.min(1, (now - playedAt) / 1000 / playedDt));
        return true;
    }

    private void play(RobotProtocol.Sample sample, double at) {
        if (at > modelMs) {
            servos.advance((float) ((at - modelMs) / 1000));
            modelMs = at;
        }
        // legs not commanded this tick (the servos can't reach that pose; firmware before 2026-10-24: the start posed them
        // one by one) keep their last command
        for (int i = 0; i < RobotGeometry.LEG_COUNT; i++) {
            if ((sample.driven & (1 << i)) != 0) {
                System.arraycopy(sample.joints, i * 3, commanded, i * 3, 3);
            }
        }
        float dt = any ? Math.max(0, (sample.ms - lastSampleMs) / 1000f) : GaitPlanner.TICK;
        previousPose.set(pose);
        pose.set(sample.x, sample.y, sample.z, sample.yaw, sample.roll, sample.pitch);
        hasMeasuredUp = sample.hasImu;
        System.arraycopy(sample.imuUp, 0, measuredUp, 0, 3);
        if (!any) {
            previousPose.set(pose);
        }
        playedAt = at;
        playedDt = dt > 0 ? dt : GaitPlanner.TICK;
        servos.afterTick(commanded, pose, sample.swinging, dt);
        if (dt > 0) {
            float v = (float) Math.hypot(pose.x - previousPose.x, pose.y - previousPose.y) / dt;
            speed = Float.isNaN(speed) ? v : speed + (v - speed) * Math.min(1, dt / SPEED_TIME);
        }
        support.clear();
        for (int i = 0; i < RobotGeometry.LEG_COUNT; i++) {
            if ((sample.swinging & (1 << i)) == 0) {
                servos.getCommandedFoot(i, foot);
                support.add(foot[0], foot[1]);
            }
        }
        support.build();
        margin = support.getHullSize() >= 3 ? support.margin(pose.x, pose.y) : Float.NaN;
        lastSampleMs = sample.ms;
        lastDriven = sample.driven;
        any = true;
    }

    /**
     * Start again from the next sample: when the robot is shown again (it was not, e.g. Blackbox mode) - its first
     * sample is played now, and nothing counts as driven until then (Manual must not start from old angles)
     */
    public void resync() {
        offset = Long.MIN_VALUE;
        pending = null;
        any = false;
        hasMeasuredUp = false;
        speed = margin = Float.NaN;
    }

    @Override
    public float[] getMeasuredUp() {
        // not driving (the menu - the tip guard cut it, say): no telemetry; the robot's imu messages keep the outline
        // live (robotState's only 5 a second: the tilt moved in steps - user, 2026-10-25)
        if (!link.isRobotDriving()) {
            return link.liveImuUp(System.currentTimeMillis(), liveUp) ? liveUp : link.getStateImuUp();
        }
        return hasMeasuredUp ? measuredUp : null;
    }

    @Override
    public BodyPose getBodyPose() {
        return pose;
    }

    @Override
    public BodyPose getDrawnPose() {
        return any ? drawnPose : pose;
    }

    /** The joint angles of the last played tick (legs not driven: their last command) */
    public float[] getCommanded() {
        return commanded;
    }

    /** Bit i = leg i was commanded in the last played tick; 0 = nothing played yet */
    /** The body's speed over the floor from the telemetry, mm/s (NaN: no samples yet) */
    public float getSpeed() {
        return speed;
    }

    /** The stability margin from the telemetry, mm (NaN: none - fewer than three feet down, no samples) */
    public float getStabilityMargin() {
        return margin;
    }

    public int getLastDriven() {
        return any ? lastDriven : 0;
    }

    @Override
    public void renderWorld(PApplet sketch) {
        if (any) {
            servos.renderTrails(sketch);
            servos.renderPlannedLegs(sketch);
            // manual: where the simulator wants the legs (the robot follows at its joint speed limit)
            if (link.isManual() && link.isManualReady()) {
                link.copyManualPose(target);
                servos.renderLegLines(sketch, pose, target, Color.WHITE);
            }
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
}
