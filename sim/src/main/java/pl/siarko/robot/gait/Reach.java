package pl.siarko.robot.gait;

import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.JointLimits;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.LegMount;
import pl.siarko.robot.RobotGeometry;

/**
 * Where a leg's foot can go: the servo limits (IK), the coxa axis keep-out, the knee bend, and the top view distance
 * between neighbouring legs - for a body tilted by a given Tilt (points in the level body frame or the level leg
 * frame: Frames.bodyToLeg of a level body frame point). No planner state - the planner passes the tilt: the body's,
 * or a candidate pose's (GaitPlanner.isFeasible).
 *
 * Part of GaitPlanner; C++: gait/reach.h.
 */
final class Reach {

    /**
     * Plans keep this far from the hard servo limits, radians - absorbs rounding at the edge of reach
     * (and on the real robot: servo inaccuracy)
     */
    static final float SERVO_MARGIN = (float) Math.toRadians(1);
    /** range: the grid along a ray, mm (multiples of 0.5 are exact floats) */
    private static final float GRID = 0.5f;
    /** range: coarse scan step when looking for a reachable sample, samples (4 mm) */
    private static final int COARSE_STEP = 8;

    private final LegKinematics kinematics;
    private final LegMount[] legs;
    /** Servo travel of each leg */
    private final JointLimits[] limits;
    private final GaitConfig config;
    private final LegClearance clearance;

    /**
     * The joint angles of the last IK of inBody / inLeg / inRealLeg / isStanceFoot - read right after the call (the
     * planner reads the knee bend there; GaitPlanner.angles is this object)
     */
    final JointAngles angles = new JointAngles();
    /** range: middle of the last range found for each leg, in samples (-1 = none) - only a starting point */
    private final int[] hint;
    // --- scratch ---
    private final float[] point = new float[3];
    private final float[] tilted = new float[3];
    private final float[] tiltedJ = new float[3];

    Reach(LegKinematics kinematics, LegMount[] legs, JointLimits[] limits, GaitConfig config, LegClearance clearance) {
        this.kinematics = kinematics;
        this.legs = legs;
        this.limits = limits;
        this.config = config;
        this.clearance = clearance;
        this.hint = new int[legs.length];
        java.util.Arrays.fill(hint, -1);
    }

    /** inLeg of a level body frame point */
    boolean inBody(int i, float x, float y, float z, Tilt t) {
        Frames.bodyToLeg(legs[i], x, y, z, point);
        return inLeg(i, point[0], point[1], point[2], t);
    }

    /** inBody, with the knee bent at least minStanceKnee (a stance foot there would not be due at once) */
    boolean isStanceFoot(int i, float x, float y, float z, Tilt t) {
        return inBody(i, x, y, z, t) && angles.tibia >= config.minStanceKnee;
    }

    /**
     * Foot (level leg frame; the leg's real frame with the body tilted by t) within the servo limits, at least
     * minFootRadius from the coxa axis and with the knee bent by SERVO_MARGIN at least: a straight leg is the edge of
     * the geometry, not of a servo - the robot's tibia servo goes past it (-8 deg), a stance foot stopped exactly
     * there and rounding made the next IK fail (and a straight leg is singular: tiny foot moves, huge joint moves)
     */
    boolean inLeg(int i, float x, float y, float z, Tilt t) {
        if (!t.level) {
            levelLegToLeg(i, x, y, z, tilted, t);
            return inRealLeg(i, tilted[0], tilted[1], tilted[2]);
        }
        return inRealLeg(i, x, y, z);
    }

    /** inLeg in the leg's real frame */
    boolean inRealLeg(int i, float x, float y, float z) {
        return x * x + y * y >= config.minFootRadius * config.minFootRadius
                && kinematics.isReachable(limits[i], x, y, z, angles, SERVO_MARGIN)
                && angles.tibia > SERVO_MARGIN;
    }

    /**
     * First and last reachable distance along (cos, sin) in leg i's frame at that body height, on a 0.5 mm
     * grid (multiples of 0.5 are exact floats), written to out[0..1]. False if nothing is reachable. The reach
     * along a ray is one interval (minFootRadius cuts off the inner part that appears high up; checked for
     * every height and both limit sets), so its edges are searched instead of scanning every sample: from a
     * reachable sample - the middle of this leg's previous range first (the edges move little between
     * calls), then a coarse scan, then every sample - outwards in growing steps, then bisection. Same result
     * as a full scan, ~20 IK calls instead of ~200 (the neutral points are recomputed every 0.5 mm of height).
     */
    boolean range(int i, float bodyHeight, float cos, float sin, float[] out, Tilt t) {
        float z = -bodyHeight;
        int samples = (int) (RobotGeometry.MAX_LEG_LENGTH / GRID) + 1;
        out[0] = -1;
        out[1] = -1;
        int inside = -1;
        int start = hint[i];
        if (start >= 0 && start < samples && isAtSample(i, start, cos, sin, z, t)) {
            inside = start;
        }
        for (int k = 0; inside < 0 && k < samples; k += COARSE_STEP) {
            if (isAtSample(i, k, cos, sin, z, t)) {
                inside = k;
            }
        }
        for (int k = 0; inside < 0 && k < samples; k++) {
            if (isAtSample(i, k, cos, sin, z, t)) {
                inside = k;
            }
        }
        if (inside < 0) {
            return false;
        }
        int lowest = edge(i, inside, -1, samples, cos, sin, z, t);
        int highest = edge(i, inside, 1, samples, cos, sin, z, t);
        hint[i] = (lowest + highest) / 2;
        out[0] = lowest * GRID;
        out[1] = highest * GRID;
        return true;
    }

    /** The last reachable sample from the reachable sample `inside` in `direction` (-1 / 1) */
    private int edge(int i, int inside, int direction, int samples, float cos, float sin, float z, Tilt t) {
        // reachable at `in`, not at `out` (or out of the grid)
        int in = inside, out;
        for (int step = 1; ; step *= 2) {
            out = in + direction * step;
            if (out < 0 || out >= samples) {
                out = direction < 0 ? -1 : samples;
                break;
            }
            if (!isAtSample(i, out, cos, sin, z, t)) {
                break;
            }
            in = out;
        }
        while (Math.abs(out - in) > 1) {
            int mid = (in + out) / 2;
            if (isAtSample(i, mid, cos, sin, z, t)) {
                in = mid;
            } else {
                out = mid;
            }
        }
        return in;
    }

    private boolean isAtSample(int i, int k, float cos, float sin, float z, Tilt t) {
        float d = k * GRID;
        return inLeg(i, d * cos, d * sin, z, t);
    }

    /** Top view distance between legs i and j, feet in the level body frame, the body tilted by t */
    float legDistance(int i, float[] footI, int j, float[] footJ, Tilt t) {
        return legDistance(i, footI[0], footI[1], footI[2], j, footJ[0], footJ[1], footJ[2], t);
    }

    float legDistance(int i, float x, float y, float z, int j, float xj, float yj, float zj, Tilt t) {
        if (t.level) {
            return clearance.distance(legs[i], x, y, z, legs[j], xj, yj, zj);
        }
        // the legs hit each other in the body frame
        Frames.levelToBody(t.cr, t.sr, t.cp, t.sp, x, y, z, tilted);
        Frames.levelToBody(t.cr, t.sr, t.cp, t.sp, xj, yj, zj, tiltedJ);
        return clearance.distance(legs[i], tilted[0], tilted[1], tilted[2], legs[j], tiltedJ[0], tiltedJ[1], tiltedJ[2]);
    }

    /**
     * Level leg frame (Frames.bodyToLeg of a level body frame point) -> leg i's real frame with the body tilted by
     * t; out may be the input
     */
    void levelLegToLeg(int i, float x, float y, float z, float[] out, Tilt t) {
        if (t.level) {
            out[0] = x;
            out[1] = y;
            out[2] = z;
            return;
        }
        Frames.legToBody(legs[i], x, y, z, out);
        Frames.levelToBody(t.cr, t.sr, t.cp, t.sp, out[0], out[1], out[2], out);
        Frames.bodyToLeg(legs[i], out[0], out[1], out[2], out);
    }

    /** The inverse of levelLegToLeg */
    void legToLevelLeg(int i, float x, float y, float z, float[] out, Tilt t) {
        if (t.level) {
            out[0] = x;
            out[1] = y;
            out[2] = z;
            return;
        }
        Frames.legToBody(legs[i], x, y, z, out);
        Frames.bodyToLevel(t.cr, t.sr, t.cp, t.sp, out[0], out[1], out[2], out);
        Frames.bodyToLeg(legs[i], out[0], out[1], out[2], out);
    }
}
