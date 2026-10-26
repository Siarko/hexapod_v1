package pl.siarko.robot.gait;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.Frames;
import pl.siarko.robot.LegMount;

/**
 * The legs' neutral foot points (level body frame, on the ground): where the feet stand when nothing moves, where
 * walking strokes are centred and where settling steps go. Computed for a Spec (walking: the body's own height; the
 * posture transitions: a given height, coxa direction and stage), cached per spec, body height and tilt.
 *
 * Part of GaitPlanner (its reach); C++: gait/neutralPoints.h.
 */
final class NeutralPoints {

    /**
     * Loaded transition footholds: the middle of the reach common to the stage's start and end height,
     * but not further out than this (less torque when the body is low), mm
     */
    private static final float TRANSITION_RADIUS = 115;
    /** More than settleTolerance: a foot left within the tolerance of its foothold stays reachable */
    private static final float TRANSITION_MARGIN = 8;
    /** Walking: the points follow the body height, found again when it changes by this, mm */
    private static final float SAME_HEIGHT = 0.5f;

    /** What the neutral points are for - compared as one unit */
    private static final class Spec {
        /** Body height, mm (NaN = the body's own: walking) */
        float height = Float.NaN;
        /** Coxa direction, blended from 0 = straight out sideways (rest) to 1 = the coxa centre (walking) */
        float blend = 1;
        /** A loaded transition stage from `from` to `height`: footholds reachable over the whole stage */
        boolean transition = false;
        float from = Float.NaN;
        /** The four legs stance (quadruped mode; the raised legs' own points are where they are put down) */
        boolean quad = false;
        /** A stage while standing up to this height (NaN = not standing up): may take its walking point at once */
        float standUpTo = Float.NaN;

        /** from and standUpTo count only in a transition */
        boolean same(Spec o) {
            return same(height, o.height) && blend == o.blend && quad == o.quad && transition == o.transition
                    && (!transition || same(from, o.from) && same(standUpTo, o.standUpTo));
        }

        void set(Spec o) {
            height = o.height;
            blend = o.blend;
            transition = o.transition;
            from = o.from;
            quad = o.quad;
            standUpTo = o.standUpTo;
        }

        private static boolean same(float a, float b) {
            return a == b || Float.isNaN(a) && Float.isNaN(b);
        }
    }

    private final GaitPlanner planner;
    private final GaitConfig config;
    private final LegMount[] legs;
    private final int legCount;
    /** Legs the quadruped mode raises - they keep their own points */
    private final int raiseMask;

    private final Spec wanted = new Spec();
    /** The cached points and what they were found for (height NaN = never) */
    private final float[][] points;
    private final Spec cached = new Spec();
    private float cachedHeight = Float.NaN;
    private float cachedRoll = Float.NaN, cachedPitch = Float.NaN;
    // --- scratch ---
    private final float[] range = new float[2];
    private final float[] range2 = new float[2];
    private final float[] held = new float[3];
    /** The four legs stance's centre of mass offset (body frame, mm): where centreQuadruped put the stance's centre */
    float quadComX = 0, quadComY = 0;

    NeutralPoints(GaitPlanner planner, GaitConfig config, LegMount[] legs, int raiseMask) {
        this.planner = planner;
        this.config = config;
        this.legs = legs;
        this.legCount = legs.length;
        this.raiseMask = raiseMask;
        this.points = new float[legCount][3];
    }

    /** Leg i is not one the quadruped mode raises */
    private boolean staysDown(int i) {
        return (raiseMask & (1 << i)) == 0;
    }

    /** Walking: for the body's own height, coxa centre */
    void walking() {
        wanted.height = Float.NaN;
        wanted.blend = 1;
        wanted.transition = false;
    }

    /** The rest points: straight out sideways, middle of the reach at that height - only ever reached unloaded */
    void rest(float height) {
        wanted.height = height;
        wanted.blend = 0;
        wanted.transition = false;
    }

    /** A loaded transition stage from `from` to `height`, coxa centre */
    void stage(float height, float from) {
        wanted.height = height;
        wanted.from = from;
        wanted.blend = 1;
        wanted.transition = true;
    }

    /** The stage (direction, transition) from and to this height - the body stopped inside a stage */
    void stageAt(float height) {
        wanted.height = height;
        wanted.from = height;
    }

    /** The four legs stance (true) or the six legs one */
    void setQuad(boolean on) {
        wanted.quad = on;
    }

    /** The last computed point of leg i (for the parity trace) */
    float[] get(int i) {
        return points[i];
    }

    /** Neutral foot point of leg i on the ground (level body frame), for the spec, the body height and tilt */
    void point(int i, float[] out) {
        BodyPose pose = planner.getPose();
        // the dance's height bob does not move them (the feet would step to its beat)
        float height = Float.isNaN(wanted.height) ? pose.z - planner.getHeightBob() : wanted.height;
        wanted.standUpTo = wanted.transition && planner.getPosture() == GaitPlanner.Posture.STANDING_UP
                ? planner.postures.standHeight : Float.NaN;
        if (isStale(height, pose.roll, pose.pitch)) {
            update(height);
        }
        out[0] = points[i][0];
        out[1] = points[i][1];
        out[2] = -pose.z;
    }

    /**
     * The cached points are not for the wanted spec at that body height and tilt: walking, the height changed
     * by SAME_HEIGHT; the tilt moves the floor closer to some legs, further from others
     */
    private boolean isStale(float height, float roll, float pitch) {
        return Float.isNaN(cachedHeight) || !wanted.same(cached)
                || Float.isNaN(wanted.height) && Math.abs(cachedHeight - height) > SAME_HEIGHT
                || !(Math.abs(cachedRoll - roll) < GaitPlanner.SAME_TILT && Math.abs(cachedPitch - pitch) < GaitPlanner.SAME_TILT);
    }

    private void update(float height) {
        BodyPose pose = planner.getPose();
        // for the body's tilt, also when called for a candidate pose (isFeasible)
        Tilt tilt = planner.poseTilt;
        for (int k = 0; k < legCount; k++) {
            compute(k, height, tilt, points[k]);
        }
        if (wanted.quad) {
            centreQuadruped(height, tilt);
        }
        cached.set(wanted);
        cachedHeight = height;
        cachedRoll = pose.roll;
        cachedPitch = pose.pitch;
    }

    /**
     * Neutral point of leg i (body frame, on the ground) for the given body height, in the coxa direction
     * blend (0 = straight out sideways = leg frame X, 1 = the coxa centre): the middle of the reach;
     * for a loaded transition stage the middle of the reach common to both stage heights, at most
     * TRANSITION_RADIUS out
     */
    private void compute(int i, float bodyHeight, Tilt tilt, float[] out) {
        LegMount mount = legs[i];
        float z = -bodyHeight;
        float heading = wanted.blend * mount.coxaCenter;
        if (wanted.quad && staysDown(i)) {
            // towards the front: clockwise on the left, seen from above
            heading += (mount.x < 0 ? -1 : 1) * (mount.y < 0 ? config.quadRearTurn : config.quadMiddleTurn);
        }
        float c = (float) Math.cos(heading);
        float s = (float) Math.sin(heading);
        if (!planner.reach.range(i, bodyHeight, c, s, range, tilt)) {
            // tilted, the floor along this ray may be out of the leg's reach: the level body's point
            if (!planner.reach.range(i, bodyHeight, c, s, range, Tilt.LEVEL)) {
                throw new IllegalStateException("No reachable foot position at body height " + bodyHeight + " mm");
            }
        }
        float first = range[0], last = range[1];
        float d = (first + last) / 2;
        if (wanted.transition) {
            if (!Float.isNaN(wanted.from) && planner.reach.range(i, wanted.from, c, s, range2, tilt)
                    && Math.max(first, range2[0]) <= Math.min(last, range2[1])) {
                first = Math.max(first, range2[0]);
                last = Math.min(last, range2[1]);
            }
            d = (first + last) / 2;
            float closer = Math.max(first + TRANSITION_MARGIN, TRANSITION_RADIUS);
            d = Math.min(d, Math.min(closer, last));
            // standing up: straight to the walking neutral point of the final height if it is fine for this
            // stage too - then no correcting step at the end
            if (!Float.isNaN(wanted.standUpTo) && planner.reach.range(i, wanted.standUpTo, c, s, range2, tilt)) {
                float walking = (range2[0] + range2[1]) / 2;
                if (walking >= first + TRANSITION_MARGIN && walking <= last - TRANSITION_MARGIN) {
                    d = walking;
                }
            }
        }
        Frames.legToBody(mount, d * c, d * s, z, out);
    }

    /**
     * Quadruped neutral points: the four legs' points move together so that their centre is under the centre of
     * mass (the body origin) - as far as all stay reachable. Lifting any of the four then needs the same, small body
     * shift (their triangles' long edges cross the middle). The raised legs keep their own points (put down there).
     */
    private void centreQuadruped(float bodyHeight, Tilt tilt) {
        float cx = 0, cy = 0;
        int n = 0;
        for (int k = 0; k < legCount; k++) {
            if (staysDown(k)) {
                cx += points[k][0];
                cy += points[k][1];
                n++;
            }
        }
        cx /= n;
        cy /= n;
        // the stance's centre under the centre of mass (GaitPlanner.updateComOffset's model): with the legs' share s,
        // the raised feet's sum R and the four stance feet centred at t, the centre of mass is s/2 (R + 4 t) = t
        if (config.legMassShare > 0) {
            float rx = 0, ry = 0;
            for (int k = 0; k < legCount; k++) {
                if (!staysDown(k)) {
                    planner.raised.heldFoot(k, held);
                    rx += held[0];
                    ry += held[1];
                }
            }
            float share = config.legMassShare * 0.5f / (1 - 2 * config.legMassShare);
            quadComX = share * rx;
            quadComY = share * ry;
            cx -= quadComX;
            cy -= quadComY;
        } else {
            quadComX = quadComY = 0;
        }
        float lo = 0, hi = 1;
        if (isQuadrupedShiftReachable(bodyHeight, cx, cy, tilt)) {
            lo = 1;
        } else {
            for (int k = 0; k < GaitPlanner.SEARCH_ITERATIONS; k++) {
                float mid = (lo + hi) / 2;
                if (isQuadrupedShiftReachable(bodyHeight, cx * mid, cy * mid, tilt)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
        }
        for (int k = 0; k < legCount; k++) {
            if (staysDown(k)) {
                points[k][0] -= cx * lo;
                points[k][1] -= cy * lo;
            }
        }
    }

    private boolean isQuadrupedShiftReachable(float bodyHeight, float dx, float dy, Tilt tilt) {
        for (int k = 0; k < legCount; k++) {
            if (staysDown(k)
                    && !planner.reach.isStanceFoot(k, points[k][0] - dx, points[k][1] - dy, -bodyHeight, tilt)) {
                return false;
            }
        }
        return true;
    }
}
