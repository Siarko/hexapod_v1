package pl.siarko.robot.gait;

import pl.siarko.robot.BodyPose;

/**
 * Speed governor: the share (0..1] of the command the legs can keep up with - the body goes slower
 * smoothly instead of stopping and going (speedScale). Per leg: its stance lasts stroke / foot speed, at
 * least governorK swings (it may wait for a neighbour's swing first); stroke = landing point ahead of the
 * neutral point + room behind it, along the foot's motion. The foot speeds grow with the command, so the
 * limit is found once per command direction (vx, vy, yaw x YAW_RADIUS) and body height, and
 * reused while they stay (recomputed at most every PERIOD ticks - ~200 IK calls).
 *
 * Part of GaitPlanner (its neutral points, reach and step timing); C++: gait/governor.h.
 */
final class Governor {

    /** mm: a turn counts as this much speed per rad/s */
    private static final float YAW_RADIUS = 100;
    /** cos 3 deg */
    private static final float SAME_DIRECTION = 0.9986f;
    /** The limit is found again when the body height changes by this (mm), at most every PERIOD ticks */
    private static final float SAME_HEIGHT = 2;
    private static final int PERIOD = 5;

    private final GaitPlanner planner;
    private final GaitConfig config;

    /** The cached limit (NaN = none) and what it was found for */
    private float cachedLimit = Float.NaN;
    private final float[] dir = new float[3];
    private float height = 0;
    private float roll = 0, pitch = 0;
    private float stepHeight = 0;
    private int ticks = 0;
    /** A limit being found, one leg per tick: the next leg (-1 = none), the minimum so far, for what */
    private int leg = -1;
    private float partial = Float.POSITIVE_INFINITY;
    private final float[] next = new float[3];
    private float nextHeight = 0;
    private float nextRoll = 0, nextPitch = 0;
    // --- scratch ---
    private final float[] from = new float[3];
    private final float[] to = new float[3];

    Governor(GaitPlanner planner, GaitConfig config) {
        this.planner = planner;
        this.config = config;
    }

    /** The cached limit no longer holds (e.g. the legs in the gait changed) - found again from the next command on */
    void forgetLimit() {
        cachedLimit = Float.NaN;
    }

    /** governorK changed: no limit, none being found */
    void restart() {
        cachedLimit = Float.NaN;
        leg = -1;
    }

    /** The share (0..1] of the command (vx, vy, yawRate) the legs keep up with at the body pose */
    float scale(float vx, float vy, float yawRate) {
        float yaw = yawRate * YAW_RADIUS;
        float norm = (float) Math.sqrt(vx * vx + vy * vy + yaw * yaw);
        if (config.governorK <= 0 || norm < GaitPlanner.EPSILON) {
            return 1;
        }
        BodyPose pose = planner.getPose();
        float dx = vx / norm, dy = vy / norm, dz = yaw / norm;
        boolean same = !Float.isNaN(cachedLimit) && dx * dir[0] + dy * dir[1] + dz * dir[2] > SAME_DIRECTION
                && Math.abs(pose.z - height) < SAME_HEIGHT && config.stepHeight == stepHeight
                && Math.abs(pose.roll - roll) < GaitPlanner.SAME_TILT && Math.abs(pose.pitch - pitch) < GaitPlanner.SAME_TILT;
        if (!same && leg < 0 && (Float.isNaN(cachedLimit) || ++ticks >= PERIOD)) {
            // a new limit, one leg per tick (all at once took ~10 ms on the ESP32: ticks over 20 ms)
            ticks = 0;
            leg = 0;
            partial = Float.POSITIVE_INFINITY;
            next[0] = dx;
            next[1] = dy;
            next[2] = dz;
            nextHeight = pose.z;
            nextRoll = pose.roll;
            nextPitch = pose.pitch;
        }
        if (leg >= 0) {
            if (planner.getPhase(leg) != GaitPlanner.Phase.RAISED) {
                partial = Math.min(partial, legLimit(leg, next[0], next[1], next[2] / YAW_RADIUS));
            }
            if (++leg >= planner.getLegCount()) {
                leg = -1;
                System.arraycopy(next, 0, dir, 0, 3);
                height = nextHeight;
                roll = nextRoll;
                pitch = nextPitch;
                stepHeight = config.stepHeight;
                cachedLimit = partial;
            }
        }
        // until the first limit is found: none (the body is still accelerating then)
        return !Float.isNaN(cachedLimit) && norm > cachedLimit ? cachedLimit / norm : 1;
    }

    /** Largest command (norm units) along the unit command (vx, vy, yawRate) leg i keeps up with */
    private float legLimit(int i, float vx, float vy, float yawRate) {
        float maxAhead = config.maxCenteredStepOffset > config.maxStepOffset ? config.maxCenteredStepOffset : config.maxStepOffset;
        planner.neutralPoint(i, from);
        float ux = -(vx - yawRate * from[1]);
        float uy = -(vy + yawRate * from[0]);
        float speed = (float) Math.sqrt(ux * ux + uy * uy);
        if (speed < GaitPlanner.EPSILON) {
            return Float.POSITIVE_INFINITY;
        }
        float tx = ux / speed, ty = uy / speed;
        float x = from[0], y = from[1], z = from[2];
        float behind = Math.min(planner.reachAlongRay(i, x, y, z, tx, ty, false), config.comfortRadius);
        float ahead = Math.min(planner.reachAlongRay(i, x, y, z, -tx, -ty, false) * config.footholdFraction, maxAhead);
        if (behind < 0 || ahead < 0) {
            return Float.POSITIVE_INFINITY;
        }
        to[0] = x - tx * ahead;
        to[1] = y - ty * ahead;
        from[0] = x + tx * behind;
        from[1] = y + ty * behind;
        float swing = planner.swingLegs.stepTimeFor(i, from, to, config.stepHeight, config.swingDuration);
        return (ahead + behind) / ((planner.hasRaisedLegs() ? config.quadGovernorK : config.governorK) * swing * speed);
    }
}
