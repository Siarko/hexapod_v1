package pl.siarko.robot.gait;

import pl.siarko.robot.BodyPose;

/**
 * Walking on four legs (two legs RAISED): the crawl - one leg in the air at a time in a fixed order, the body shifted
 * into the other three's triangle before each lift, the body held while it shifts for a due leg.
 *
 * Part of GaitPlanner (its phases, command, stability, body shift); C++: gait/crawl.h.
 */
final class Crawl {

    /** The legs the crawl walks on */
    static final int LEGS = 4;
    /** Below this body speed (mm/s) the crawl order is the one for turning in place */
    private static final float MIN_SPEED = 2;
    /** sin 45 deg: |sin 2 x direction| above it = within 22.5 deg of a diagonal */
    private static final float DIAGONAL_SIN = 0.7071f;

    private final GaitPlanner planner;
    private final int legCount;
    /** A due leg waits for the body shift: the body does not follow the command meanwhile (GaitPlanner.moveBody) */
    private boolean swayHold = false;
    /** The leg the body shifts for (-1 = none) and the last leg of the crawl that stepped */
    private int swayLeg = -1;
    private int crawlLast = -1;
    /** swayNeed: the direction of the shift (world frame) */
    private final float[] sway = new float[2];
    // --- scratch (next): the four legs, their position along the motion and side of it, the order ---
    private final int[] fourLegs = new int[LEGS];
    private final float[] keys = new float[LEGS];
    private final float[] sides = new float[LEGS];
    private final int[] order = new int[LEGS];
    private final float[] point = new float[3];

    Crawl(GaitPlanner planner, int legCount) {
        this.planner = planner;
        this.legCount = legCount;
    }

    /** No crawl in progress */
    void reset() {
        swayHold = false;
        swayLeg = crawlLast = -1;
    }

    /** No motion commanded: no leg the body shifts for */
    void idle() {
        swayLeg = -1;
    }

    /** The body waits for a shift (it does not follow the command) */
    boolean isHolding() {
        return swayHold;
    }

    /** The body follows the command again (none commanded) */
    void release() {
        swayHold = false;
    }

    /** The leg the crawl lifts next (-1 = none) - GaitPlanner.getCrawlNext */
    int nextLeg() {
        return swayLeg >= 0 && planner.phase[swayLeg] != GaitPlanner.Phase.RAISED ? swayLeg : -1;
    }

    /**
     * liftLegs on four legs: the crawl - one leg in the air at a time, in a fixed order (order): a hind leg, the
     * fore leg on its side, the other hind leg, the other fore leg (hind / fore along the motion). Every lift needs the
     * body shifted first (the other three's triangle has the middle on its edge); the order makes each shift short (a
     * hind leg put forward moves its fore leg's triangle forward). Choosing the leg freely (urgency, slack, cost) kept
     * swinging the body between legs or stepping one leg on the spot. The body shifts for the next leg at once; once
     * the leg is due (or the body is blocked) the body waits for the shift, and the leg steps when stable.
     */
    void liftLegs(float dt) {
        // the body could not follow the command (not waiting for a shift: speedScale is 0 then)
        boolean blocked = !swayHold && planner.speedScale <= GaitPlanner.BLOCKED_SCALE;
        swayHold = false;
        int next = nextInOrder();
        swayLeg = next;
        for (int i = 0; i < legCount; i++) {
            if (planner.phase[i] == GaitPlanner.Phase.SWING) {
                // While a leg is in the air the body does not run past the edge of the next leg's triangle (its
                // landing point counts): it would have to come back before that leg (a small step back after every
                // second step - the middle legs, ~13 mm). It stops instead.
                if (next >= 0 && planner.stability.swayNeed(next, sway) > -Stability.SWAY_EXTRA && isAgainstMotion(sway[0], sway[1])) {
                    swayHold = true;
                }
                return;
            }
        }
        if (next < 0) {
            return;
        }
        boolean due = blocked;
        for (int i = 0; i < legCount; i++) {
            if (planner.phase[i] == GaitPlanner.Phase.STANCE) {
                float urgency = planner.urgency(i);
                due |= i == next ? urgency <= planner.lifts.liftAheadFor(i) : urgency <= 0;
            }
        }
        if (!planner.stability.isStableWithout(next)) {
            if (!swayFor(next, dt) && due) {
                // the shift is not possible (a leg out of its reach that way): the next leg in the order goes first
                crawlLast = next;
            }
            // a due leg: the body waits for the shift (walking it often runs away from the triangle faster)
            swayHold = due;
        } else if (due && planner.lifts.lift(next)) {
            crawlLast = next;
        }
    }

    /**
     * The next leg of the crawl: the order hind A, fore A, hind B, fore B goes on from the last leg that stepped
     * (crawlLast). Hind / fore: the two feet behind / ahead along the body's motion (their neutral points), A / B: the
     * two sides of it. Turning in place: around the body against the turn. -1: no motion or fewer than four legs.
     */
    private int nextInOrder() {
        int count = 0;
        for (int i = 0; i < legCount; i++) {
            if (planner.phase[i] != GaitPlanner.Phase.RAISED) {
                fourLegs[count++] = i;
            }
        }
        if (count != LEGS) {
            return -1;
        }
        float mx = planner.commandVx, my = planner.commandVy;
        float speed = (float) Math.sqrt(mx * mx + my * my);
        if (speed < MIN_SPEED) {
            if (planner.commandYawRate == 0) {
                return -1;
            }
            // turning in place: around the body (the legs' order around it), against the turn
            int last = indexIn(fourLegs, crawlLast);
            if (last < 0) {
                return fourLegs[0];
            }
            return fourLegs[(last + (planner.commandYawRate > 0 ? LEGS - 1 : 1)) % LEGS];
        }
        mx /= speed;
        my /= speed;
        // sort by the neutral point along the motion: [0], [1] hind, [2], [3] fore
        for (int k = 0; k < LEGS; k++) {
            planner.neutralPoint(fourLegs[k], point);
            keys[k] = point[0] * mx + point[1] * my;
            sides[k] = mx * point[1] - my * point[0];
        }
        for (int a = 1; a < LEGS; a++) {
            for (int b = a; b > 0 && keys[b] < keys[b - 1]; b--) {
                swap(b, b - 1);
            }
        }
        // the sequence: hind A, the fore leg on its side, hind B, the other fore leg
        boolean sameSide = sides[0] * sides[2] > 0;
        order[0] = fourLegs[0];
        // walking diagonally (within 22.5 deg of 45 deg): the diagonal order - hind A, the fore leg on the other side
        boolean diagonal = Math.abs(2 * mx * my) > DIAGONAL_SIN;
        boolean firstFore2 = sameSide != diagonal;
        order[1] = firstFore2 ? fourLegs[2] : fourLegs[3];
        order[2] = fourLegs[1];
        order[3] = firstFore2 ? fourLegs[3] : fourLegs[2];
        int last = indexIn(order, crawlLast);
        if (last < 0) {
            // start with the hind leg further behind its neutral point
            return behindNeutral(order[0]) >= behindNeutral(order[2]) ? order[0] : order[2];
        }
        return order[(last + 1) % LEGS];
    }

    private void swap(int a, int b) {
        int leg = fourLegs[a];
        fourLegs[a] = fourLegs[b];
        fourLegs[b] = leg;
        float key = keys[a];
        keys[a] = keys[b];
        keys[b] = key;
        float side = sides[a];
        sides[a] = sides[b];
        sides[b] = side;
    }

    private static int indexIn(int[] legs, int leg) {
        for (int k = 0; k < legs.length; k++) {
            if (legs[k] == leg) {
                return k;
            }
        }
        return -1;
    }

    /** Whether the direction (world frame) is against the commanded motion of the body */
    private boolean isAgainstMotion(float dx, float dy) {
        float cos = (float) Math.cos(planner.getPose().yaw), sin = (float) Math.sin(planner.getPose().yaw);
        return dx * (planner.commandVx * cos - planner.commandVy * sin) + dy * (planner.commandVx * sin + planner.commandVy * cos) < 0;
    }

    /** How far behind its neutral point the foot of stance leg i is along the foot's motion, mm */
    private float behindNeutral(int i) {
        planner.neutralPoint(i, point);
        float ux = planner.footVelocityX(point[0], point[1]);
        float uy = planner.footVelocityY(point[0], point[1]);
        float speed = (float) Math.sqrt(ux * ux + uy * uy);
        return speed < GaitPlanner.EPSILON ? 0 : ((planner.footBody[i][0] - point[0]) * ux + (planner.footBody[i][1] - point[1]) * uy) / speed;
    }

    /**
     * On four legs: shift the body as little as it takes to lift leg `lifted` (swayNeed) - towards the middle of the
     * triangle it was ~45 mm, and every shift costs the legs reach (walking stalled)
     */
    boolean swayFor(int lifted, float dt) {
        float need = planner.stability.swayNeed(lifted, sway);
        if (need > 0 && need < Float.POSITIVE_INFINITY) {
            return planner.shiftBody(sway[0] * need, sway[1] * need, dt);
        }
        return true;
    }
}
