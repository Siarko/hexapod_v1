package pl.siarko.robot.gait;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.LegMount;
import pl.siarko.robot.RobotGeometry;

/**
 * Free gait planner.
 *
 * The robot walks by moving its body - feet on the ground (stance) stay fixed in the world frame,
 * so in each leg's frame they move opposite to the body. Every tick the body moves as far as the
 * command asks, but never so far that a stance foot would leave its reachable area: when it would,
 * the body slows down (speed scale below 1).
 *
 * Stage 1: stance only - no leg is lifted yet, so the body stops when any leg reaches its limit.
 *
 * Units: mm, mm/s, radians, rad/s, seconds. No allocations after construction (ESP32 friendly).
 */
public class GaitPlanner {

    /** Iterations of the speed scale bisection - 2^-10 of the commanded step is plenty */
    private static final int SPEED_SEARCH_ITERATIONS = 10;

    private final LegKinematics kinematics;
    private final LegMount[] legs;

    private final BodyPose pose = new BodyPose();
    private final float[][] footWorld;
    private final float[][] footLeg;

    private float speedScale = 1;

    // scratch
    private final BodyPose candidate = new BodyPose();
    private final JointAngles angles = new JointAngles();
    private final float[] point = new float[3];

    public GaitPlanner() {
        this(LegKinematics.DEFAULT, RobotGeometry.LEGS);
    }

    public GaitPlanner(LegKinematics kinematics, LegMount[] legs) {
        this.kinematics = kinematics;
        this.legs = legs;
        this.footWorld = new float[legs.length][3];
        this.footLeg = new float[legs.length][3];
    }

    /**
     * Stand at the world origin: body at the given height, every foot along its leg's neutral heading,
     * in the middle of the reachable range at that height.
     */
    public void reset(float bodyHeight) {
        pose.set(0, 0, bodyHeight, 0);
        for (int i = 0; i < legs.length; i++) {
            LegMount mount = legs[i];
            float distance = middleOfReach(mount, -bodyHeight);
            Frames.legToWorld(pose, mount,
                    distance * (float) Math.cos(mount.coxaCenter),
                    distance * (float) Math.sin(mount.coxaCenter),
                    -bodyHeight, footWorld[i]);
        }
        speedScale = 1;
        updateLegFrameFeet();
    }

    /**
     * Advance the simulation.
     *
     * @param dt      seconds since the last tick
     * @param vx      body velocity along body X, mm/s
     * @param vy      body velocity along body Y, mm/s
     * @param yawRate body rotation speed, rad/s (counter-clockwise seen from above)
     */
    public void tick(float dt, float vx, float vy, float yawRate) {
        if (vx == 0 && vy == 0 && yawRate == 0) {
            speedScale = 1;
            return;
        }
        float scale = 1;
        if (!isFeasible(stepPose(dt, vx, vy, yawRate, 1))) {
            // Bisection: lo is always feasible (current pose), hi never is
            float lo = 0, hi = 1;
            for (int i = 0; i < SPEED_SEARCH_ITERATIONS; i++) {
                float mid = (lo + hi) / 2;
                if (isFeasible(stepPose(dt, vx, vy, yawRate, mid))) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            scale = lo;
        }
        speedScale = scale;
        if (scale > 0) {
            pose.set(stepPose(dt, vx, vy, yawRate, scale));
            updateLegFrameFeet();
        }
    }

    /**
     * Pose after moving for dt with the velocity scaled by scale. Velocity is in the body frame.
     * Written to the shared candidate pose.
     */
    private BodyPose stepPose(float dt, float vx, float vy, float yawRate, float scale) {
        float cos = (float) Math.cos(pose.yaw);
        float sin = (float) Math.sin(pose.yaw);
        float dx = vx * scale * dt;
        float dy = vy * scale * dt;
        return candidate.set(
                pose.x + dx * cos - dy * sin,
                pose.y + dx * sin + dy * cos,
                pose.z,
                pose.yaw + yawRate * scale * dt);
    }

    private boolean isFeasible(BodyPose candidatePose) {
        for (int i = 0; i < legs.length; i++) {
            float[] foot = footWorld[i];
            Frames.worldToLeg(candidatePose, legs[i], foot[0], foot[1], foot[2], point);
            if (!kinematics.isReachable(legs[i], point[0], point[1], point[2], angles)) {
                return false;
            }
        }
        return true;
    }

    private void updateLegFrameFeet() {
        for (int i = 0; i < legs.length; i++) {
            float[] foot = footWorld[i];
            Frames.worldToLeg(pose, legs[i], foot[0], foot[1], foot[2], footLeg[i]);
        }
    }

    /**
     * Middle of the reachable distance along the coxa center direction at given height (leg frame z)
     */
    private float middleOfReach(LegMount mount, float z) {
        float cos = (float) Math.cos(mount.coxaCenter);
        float sin = (float) Math.sin(mount.coxaCenter);
        float first = -1, last = -1;
        for (float d = 0; d <= RobotGeometry.MAX_LEG_LENGTH; d += 0.5f) {
            if (kinematics.isReachable(mount, d * cos, d * sin, z, angles)) {
                if (first < 0) {
                    first = d;
                }
                last = d;
            }
        }
        if (first < 0) {
            throw new IllegalArgumentException("No reachable foot position at height " + (-z) + " mm");
        }
        return (first + last) / 2;
    }

    public BodyPose getPose() {
        return pose;
    }

    public int getLegCount() {
        return legs.length;
    }

    /** Foot position of leg i in the world frame - do not modify */
    public float[] getFootWorld(int i) {
        return footWorld[i];
    }

    /** Foot position of leg i in its own frame (input for IK) - do not modify */
    public float[] getFootInLegFrame(int i) {
        return footLeg[i];
    }

    /** 1 = moving at the commanded speed, 0 = blocked by a leg's range of motion */
    public float getSpeedScale() {
        return speedScale;
    }
}
