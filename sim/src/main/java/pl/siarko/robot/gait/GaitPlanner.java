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
 * so in each leg's frame they move opposite to the body. Every tick:
 * <ol>
 *     <li>the body moves as far as the command asks, but never so far that a stance foot would leave
 *     its reachable area - it slows down instead (speed scale below 1)</li>
 *     <li>legs in the air (swing) continue towards their new foothold and land</li>
 *     <li>stance legs that will soon run out of reach are lifted - the most urgent first - if no
 *     neighbour is in the air and the remaining feet keep the centre of mass inside the support
 *     polygon with a safety margin</li>
 * </ol>
 * Gait patterns (tripod, wave...) are not programmed, they emerge from these rules.
 *
 * Swing legs move in the body frame, so body motion never pushes them out of reach.
 *
 * Units: mm, mm/s, radians, rad/s, seconds. No allocations after construction (ESP32 friendly).
 */
public class GaitPlanner {

    public enum Phase {STANCE, SWING}

    /** Iterations of every bisection search - 2^-12 of the searched range */
    private static final int SEARCH_ITERATIONS = 12;
    /** Longest distance searched along a ray when looking for the edge of a leg's reach, mm */
    private static final float RAY_LENGTH = 150;
    private static final float MIN_BODY_HEIGHT = 5;
    private static final float EPSILON = 1e-4f;

    // --- tuning ---
    /** How long a leg is in the air, s */
    private float swingDuration = 0.3f;
    /** How high the foot is lifted, mm */
    private float stepHeight = 15f;
    /** Required distance of the centre of mass from the support polygon edge, mm */
    private float minStabilityMargin = 10f;
    /**
     * A stance leg is lifted when it would run out of reach within this time, s.
     * Must be well over 2x swingDuration: a leg may first have to wait for a neighbour's whole swing,
     * then needs its own - lifting later makes the body stop and wait (measured: ~2.5x gives full speed
     * in every direction).
     */
    private float liftAheadTime = 0.8f;
    /** New foothold: this fraction of the way from the neutral point to the edge of reach, against the motion */
    private float footholdFraction = 0.8f;

    private final LegKinematics kinematics;
    private final LegMount[] legs;
    private final int legCount;

    // --- state ---
    private final BodyPose pose = new BodyPose();
    private final Phase[] phase;
    /** Valid for stance legs: fixed foot position on the ground */
    private final float[][] footWorld;
    /** Current foot position in the body frame - all legs */
    private final float[][] footBody;
    /** Current foot position in each leg's frame - input for IK */
    private final float[][] footLeg;
    private final float[][] swingStart;
    private final float[][] swingTarget;
    private final float[] swingProgress;
    private final float[] swingLift;

    private float commandVx, commandVy, commandYawRate;
    private float speedScale = 1;
    private float stabilityMargin = 0;

    // --- scratch ---
    private final BodyPose candidate = new BodyPose();
    private final JointAngles angles = new JointAngles();
    private final float[] point = new float[3];
    private final float[] point2 = new float[3];
    private final float[] urgency;
    private final boolean[] considered;
    private final SupportPolygon polygon;

    public GaitPlanner() {
        this(LegKinematics.DEFAULT, RobotGeometry.LEGS);
    }

    public GaitPlanner(LegKinematics kinematics, LegMount[] legs) {
        this.kinematics = kinematics;
        this.legs = legs;
        this.legCount = legs.length;
        this.phase = new Phase[legCount];
        this.footWorld = new float[legCount][3];
        this.footBody = new float[legCount][3];
        this.footLeg = new float[legCount][3];
        this.swingStart = new float[legCount][3];
        this.swingTarget = new float[legCount][3];
        this.swingProgress = new float[legCount];
        this.swingLift = new float[legCount];
        this.urgency = new float[legCount];
        this.considered = new boolean[legCount];
        this.polygon = new SupportPolygon(legCount);
    }

    /**
     * Stand at the world origin: body at the given height, every foot at its neutral point.
     */
    public void reset(float bodyHeight) {
        pose.set(0, 0, bodyHeight, 0);
        for (int i = 0; i < legCount; i++) {
            neutralPoint(i, point);
            Frames.bodyToWorld(pose, point[0], point[1], point[2], footWorld[i]);
            phase[i] = Phase.STANCE;
        }
        commandVx = commandVy = commandYawRate = 0;
        speedScale = 1;
        updateFeet();
        stabilityMargin = currentStabilityMargin();
    }

    public void tick(float dt, float vx, float vy, float yawRate) {
        tick(dt, vx, vy, 0, yawRate);
    }

    /**
     * Advance the simulation.
     *
     * @param dt      seconds since the last tick
     * @param vx      body velocity along body X, mm/s
     * @param vy      body velocity along body Y, mm/s
     * @param vz      body height change, mm/s
     * @param yawRate body rotation speed, rad/s (counter-clockwise seen from above)
     */
    public void tick(float dt, float vx, float vy, float vz, float yawRate) {
        commandVx = vx;
        commandVy = vy;
        commandYawRate = yawRate;

        if (vz != 0) {
            moveHeight(dt * vz);
        }
        moveBody(dt);
        advanceSwings(dt);
        if (isMovingCommanded()) {
            liftLegs();
        }
        updateFeet();
        stabilityMargin = currentStabilityMargin();
    }

    private boolean isMovingCommanded() {
        return commandVx != 0 || commandVy != 0 || commandYawRate != 0;
    }

    // ---------------------------------------------------------------- body motion

    private void moveBody(float dt) {
        if (!isMovingCommanded()) {
            speedScale = 1;
            return;
        }
        float scale = 1;
        if (!isFeasible(stepPose(dt, 1))) {
            // Bisection: lo is always feasible (current pose), hi never is
            float lo = 0, hi = 1;
            for (int i = 0; i < SEARCH_ITERATIONS; i++) {
                float mid = (lo + hi) / 2;
                if (isFeasible(stepPose(dt, mid))) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            scale = lo;
        }
        speedScale = scale;
        if (scale > 0) {
            pose.set(stepPose(dt, scale));
        }
    }

    private void moveHeight(float dz) {
        float lo = 0, hi = 1;
        candidate.set(pose);
        candidate.z = Math.max(MIN_BODY_HEIGHT, pose.z + dz);
        if (!isFeasible(candidate)) {
            for (int i = 0; i < SEARCH_ITERATIONS; i++) {
                float mid = (lo + hi) / 2;
                candidate.set(pose);
                candidate.z = Math.max(MIN_BODY_HEIGHT, pose.z + dz * mid);
                if (isFeasible(candidate)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            candidate.set(pose);
            candidate.z = Math.max(MIN_BODY_HEIGHT, pose.z + dz * lo);
        }
        pose.z = candidate.z;
    }

    /**
     * Pose after moving for dt with the commanded velocity scaled by scale, written to the shared candidate
     */
    private BodyPose stepPose(float dt, float scale) {
        float cos = (float) Math.cos(pose.yaw);
        float sin = (float) Math.sin(pose.yaw);
        float dx = commandVx * scale * dt;
        float dy = commandVy * scale * dt;
        return candidate.set(
                pose.x + dx * cos - dy * sin,
                pose.y + dx * sin + dy * cos,
                pose.z,
                pose.yaw + commandYawRate * scale * dt);
    }

    /** Only stance feet constrain the body - swing feet move with it */
    private boolean isFeasible(BodyPose candidatePose) {
        for (int i = 0; i < legCount; i++) {
            if (phase[i] != Phase.STANCE) {
                continue;
            }
            float[] foot = footWorld[i];
            Frames.worldToLeg(candidatePose, legs[i], foot[0], foot[1], foot[2], point);
            if (!kinematics.isReachable(legs[i], point[0], point[1], point[2], angles)) {
                return false;
            }
        }
        return true;
    }

    // ---------------------------------------------------------------- swing

    private void advanceSwings(float dt) {
        float ground = -pose.z;
        for (int i = 0; i < legCount; i++) {
            if (phase[i] != Phase.SWING) {
                continue;
            }
            swingProgress[i] += dt / swingDuration;
            if (swingProgress[i] >= 1) {
                Frames.bodyToWorld(pose, swingTarget[i][0], swingTarget[i][1], ground, footWorld[i]);
                footWorld[i][2] = 0;
                phase[i] = Phase.STANCE;
            }
        }
    }

    /**
     * Swing foot position in the body frame: smooth horizontal move, parabolic lift.
     * Near the edge of reach the servos may not allow the full lift - the foot is then raised
     * as high as they do allow at that point.
     */
    private void swingPosition(int i, float[] out) {
        float t = Math.min(1, swingProgress[i]);
        float s = t * t * (3 - 2 * t);
        float ground = -pose.z;
        out[0] = swingStart[i][0] + (swingTarget[i][0] - swingStart[i][0]) * s;
        out[1] = swingStart[i][1] + (swingTarget[i][1] - swingStart[i][1]) * s;
        float base = swingStart[i][2] + (ground - swingStart[i][2]) * s;
        float lift = swingLift[i] * 4 * t * (1 - t);
        if (lift > 0 && !isReachableInBody(i, out[0], out[1], base + lift)) {
            float lo = 0, hi = lift;
            for (int k = 0; k < SEARCH_ITERATIONS; k++) {
                float mid = (lo + hi) / 2;
                if (isReachableInBody(i, out[0], out[1], base + mid)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            lift = lo;
        }
        out[2] = base + lift;
    }

    private void liftLegs() {
        int stanceCount = 0;
        for (int i = 0; i < legCount; i++) {
            considered[i] = phase[i] != Phase.STANCE;
            if (phase[i] == Phase.STANCE) {
                stanceCount++;
                urgency[i] = timeToLimit(i);
            }
        }
        // Most urgent first; at most one pass over the legs
        while (stanceCount > 3) {
            int best = -1;
            for (int i = 0; i < legCount; i++) {
                if (!considered[i] && (best < 0 || urgency[i] < urgency[best])) {
                    best = i;
                }
            }
            if (best < 0 || urgency[best] > liftAheadTime) {
                return;
            }
            considered[best] = true;
            if (hasSwingingNeighbour(best) || !isStableWithout(best)) {
                continue;
            }
            if (lift(best)) {
                stanceCount--;
            }
        }
    }

    /**
     * Legs are numbered around the body, so neighbours are i-1 and i+1
     */
    private boolean hasSwingingNeighbour(int i) {
        return phase[(i + 1) % legCount] == Phase.SWING || phase[(i + legCount - 1) % legCount] == Phase.SWING;
    }

    private boolean lift(int i) {
        if (!chooseFoothold(i, swingTarget[i])) {
            return false;
        }
        swingStart[i][0] = footBody[i][0];
        swingStart[i][1] = footBody[i][1];
        swingStart[i][2] = footBody[i][2];
        swingProgress[i] = 0;
        swingLift[i] = stepHeight;
        phase[i] = Phase.SWING;
        return true;
    }

    /**
     * New foothold (body frame): from the neutral point, against the direction the foot will travel
     * during stance, most of the way to the edge of reach - so the next stance is as long as possible.
     */
    private boolean chooseFoothold(int i, float[] out) {
        neutralPoint(i, point2);
        float ux = footVelocityX(point2[0], point2[1]);
        float uy = footVelocityY(point2[0], point2[1]);
        float speed = (float) Math.sqrt(ux * ux + uy * uy);
        if (speed < EPSILON) {
            out[0] = point2[0];
            out[1] = point2[1];
            out[2] = point2[2];
            return true;
        }
        float dx = -ux / speed, dy = -uy / speed;
        float reach = reachAlongRay(i, point2[0], point2[1], point2[2], dx, dy);
        if (reach < 0) {
            return false;
        }
        out[0] = point2[0] + dx * reach * footholdFraction;
        out[1] = point2[1] + dy * reach * footholdFraction;
        out[2] = point2[2];
        return true;
    }

    /**
     * How long until stance leg i runs out of reach at the commanded velocity, s
     */
    private float timeToLimit(int i) {
        float[] p = footBody[i];
        float ux = footVelocityX(p[0], p[1]);
        float uy = footVelocityY(p[0], p[1]);
        float speed = (float) Math.sqrt(ux * ux + uy * uy);
        if (speed < EPSILON) {
            return Float.POSITIVE_INFINITY;
        }
        float reach = reachAlongRay(i, p[0], p[1], p[2], ux / speed, uy / speed);
        return Math.max(0, reach) / speed;
    }

    /** Velocity of a stance foot in the body frame: opposite to the body's own motion at that point */
    private float footVelocityX(float x, float y) {
        return -(commandVx - commandYawRate * y);
    }

    private float footVelocityY(float x, float y) {
        return -(commandVy + commandYawRate * x);
    }

    /**
     * Distance along a horizontal ray (body frame) from a reachable point to the edge of leg i's reach.
     * -1 if the start point itself is unreachable.
     */
    private float reachAlongRay(int i, float x, float y, float z, float dx, float dy) {
        if (!isReachableInBody(i, x, y, z)) {
            return -1;
        }
        if (isReachableInBody(i, x + dx * RAY_LENGTH, y + dy * RAY_LENGTH, z)) {
            return RAY_LENGTH;
        }
        float lo = 0, hi = RAY_LENGTH;
        for (int k = 0; k < SEARCH_ITERATIONS; k++) {
            float mid = (lo + hi) / 2;
            if (isReachableInBody(i, x + dx * mid, y + dy * mid, z)) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        return lo;
    }

    private boolean isReachableInBody(int i, float x, float y, float z) {
        Frames.bodyToLeg(legs[i], x, y, z, point);
        return kinematics.isReachable(legs[i], point[0], point[1], point[2], angles);
    }

    /**
     * Middle of the reachable distance along the coxa center direction, on the ground (body frame)
     */
    private void neutralPoint(int i, float[] out) {
        LegMount mount = legs[i];
        float z = -pose.z;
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
            throw new IllegalStateException("No reachable foot position at body height " + pose.z + " mm");
        }
        float d = (first + last) / 2;
        Frames.legToBody(mount, d * cos, d * sin, z, out);
    }

    // ---------------------------------------------------------------- stability

    private boolean isStableWithout(int lifted) {
        polygon.clear();
        for (int i = 0; i < legCount; i++) {
            if (i != lifted && phase[i] == Phase.STANCE) {
                polygon.add(footWorld[i][0], footWorld[i][1]);
            }
        }
        polygon.build();
        if (polygon.margin(pose.x, pose.y) < minStabilityMargin) {
            return false;
        }
        // Where the centre of mass will be when the leg lands
        float cos = (float) Math.cos(pose.yaw);
        float sin = (float) Math.sin(pose.yaw);
        float dx = commandVx * swingDuration;
        float dy = commandVy * swingDuration;
        return polygon.margin(pose.x + dx * cos - dy * sin, pose.y + dx * sin + dy * cos) >= minStabilityMargin;
    }

    private float currentStabilityMargin() {
        polygon.clear();
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.STANCE) {
                polygon.add(footWorld[i][0], footWorld[i][1]);
            }
        }
        polygon.build();
        return polygon.margin(pose.x, pose.y);
    }

    // ---------------------------------------------------------------- output

    private void updateFeet() {
        for (int i = 0; i < legCount; i++) {
            if (phase[i] == Phase.STANCE) {
                float[] foot = footWorld[i];
                Frames.worldToBody(pose, foot[0], foot[1], foot[2], footBody[i]);
            } else {
                swingPosition(i, footBody[i]);
            }
            Frames.bodyToLeg(legs[i], footBody[i][0], footBody[i][1], footBody[i][2], footLeg[i]);
        }
    }

    public BodyPose getPose() {
        return pose;
    }

    public int getLegCount() {
        return legCount;
    }

    public Phase getPhase(int i) {
        return phase[i];
    }

    /** Foot position of stance leg i in the world frame - do not modify */
    public float[] getFootWorld(int i) {
        return footWorld[i];
    }

    /** Foot position of leg i in the body frame - do not modify */
    public float[] getFootInBodyFrame(int i) {
        return footBody[i];
    }

    /** Foot position of leg i in its own frame (input for IK) - do not modify */
    public float[] getFootInLegFrame(int i) {
        return footLeg[i];
    }

    /** Landing point of swing leg i in the body frame (z = ground) - do not modify */
    public float[] getSwingTarget(int i) {
        return swingTarget[i];
    }

    /** 1 = moving at the commanded speed, 0 = blocked by a leg's range of motion */
    public float getSpeedScale() {
        return speedScale;
    }

    /** Distance of the centre of mass from the edge of the support polygon, mm (negative = falling) */
    public float getStabilityMargin() {
        return stabilityMargin;
    }

    /** Support polygon of the last stability evaluation (world frame) */
    public SupportPolygon getSupportPolygon() {
        currentStabilityMargin();
        return polygon;
    }

    public float getMinStabilityMargin() {
        return minStabilityMargin;
    }

    public GaitPlanner setSwingDuration(float swingDuration) {
        this.swingDuration = swingDuration;
        return this;
    }

    public GaitPlanner setStepHeight(float stepHeight) {
        this.stepHeight = stepHeight;
        return this;
    }

    public GaitPlanner setLiftAheadTime(float liftAheadTime) {
        this.liftAheadTime = liftAheadTime;
        return this;
    }

    public GaitPlanner setFootholdFraction(float footholdFraction) {
        this.footholdFraction = footholdFraction;
        return this;
    }

    public GaitPlanner setMinStabilityMargin(float minStabilityMargin) {
        this.minStabilityMargin = minStabilityMargin;
        return this;
    }
}
