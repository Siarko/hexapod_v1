package pl.siarko.robot.gait;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.Frames;

/**
 * Walking on four legs (two legs RAISED, standing on four): a periodic crawl, not reactive (user 2026-10-24,
 * docs/quadruped-plan.md). Step after step: the body shifts with all four feet down - the commanded advance plus the
 * sway that puts the centre of mass inside the other three feet's triangle - then the step's leg swings while the body
 * holds still. The legs go in a fixed order (hind A, fore A, hind B, fore B along the motion), set when walking starts
 * and when the command's direction changes (then from the leg furthest behind); otherwise the cycle just goes on.
 *
 * Each leg lands at its neutral point + two steps' worth of its foot's motion ahead (the motion of that foot: the
 * translation and the turn), so by its next lift - four shifts later - it is two steps behind: the stance is centred
 * on the neutral points. The command's share (scale) is the largest that keeps every foot within quadStride of its
 * neutral point until its own next step - a command that changes (a turn, a reversal) slows the body down until the
 * steps have re-centred the feet; the feet are never dragged out of reach, so the crawl never waits for a leg that
 * can't step. A leg whose triangle can't hold the centre of mass from any reachable pose is passed over for one that
 * can be lifted (there always was one - the step 3 analysis). Standing still (after settleDelay) the feet off their
 * neutral points step there the same way, the furthest first, then the body shifts back.
 *
 * The sway is not part of the walk: the crawl keeps the nominal body pose (the commanded advance only) and places the
 * feet, judges their offsets and returns the body standing still against it - else every sway moves every foot's
 * offset and the feet are never "in place".
 *
 * Part of GaitPlanner (its pose, phases, feet, swings, stability, feasibility); C++: gait/crawl.h.
 */
final class Crawl {

    /** The legs the crawl walks on */
    static final int LEGS = 4;
    /** Below this body speed (mm/s) the order is the one for turning in place */
    private static final float MIN_SPEED = 2;
    /** sin 45 deg: |sin 2 x direction| above it = within 22.5 deg of a diagonal */
    private static final float DIAGONAL_SIN = 0.7071f;
    /** The shift ends this close to its pose, mm / rad */
    private static final float ARRIVED_MM = 0.3f, ARRIVED_RAD = 0.002f;
    /** The shift aims this much further in than the margin: arriving within ARRIVED_MM keeps the margin, mm */
    private static final float AIM_IN = 0.5f;
    /** A shift that has not arrived after this many times its time is planned again (another leg) */
    private static final float SHIFT_GIVE_UP = 3;
    /** The share search (bisection) steps; the foothold's shorter tries */
    private static final int SCALE_ITERATIONS = 12;
    private static final float[] FOOTHOLD_FRACTIONS = {1, 0.75f, 0.5f, 0.25f, 0};

    private enum Stage {
        /** Choose the step's leg, the command's share, the pose the body shifts to */
        PLAN,
        /** The body moves to the planned pose, all four feet down */
        SHIFT,
        /** The step's leg in the air, the body still */
        SWING
    }

    private final GaitPlanner planner;
    private final GaitConfig config;
    private final int legCount;
    private Stage stage = Stage.PLAN;
    /** The leg of the current step (-1 = none), the order of this cycle and the position in it */
    private int stepLeg = -1;
    private final int[] order = new int[LEGS];
    private int orderPosition = 0;
    private boolean walking = false;
    /** The command the order was set for (a new direction sets it again at once) */
    private float orderVx, orderVy, orderYaw;
    /** cos 45 deg: the command turned more than this from the order's - a new cycle */
    private static final float NEW_DIRECTION_COS = 0.7071f;
    /** The planned shift: the body's pose at its end (world x, y, yaw), its time so far; the command's share */
    private float targetX, targetY, targetYaw;
    private float shiftTime;
    /** shiftTime when the shift arrived (-1 = not yet): the leg lifts quadLiftDelay later */
    private float arrivedAt = -1;
    private float scale = 1;
    /** The nominal body pose (world x, y, yaw): the commanded advance without the sway; set when the crawl starts */
    private float nominalX, nominalY, nominalYaw;
    private boolean anchored = false;
    /** The command's foot motion per step (level body frame), per leg - what the footholds are built from */
    private final float[][] perStep;
    // --- scratch ---
    private final int[] fourLegs = new int[LEGS];
    private final float[] keys = new float[LEGS];
    private final float[] sides = new float[LEGS];
    private final float[] point = new float[3];
    private final float[] neutral = new float[3];
    private final float[] target = new float[3];
    private final float[] sway = new float[2];
    /** The other three feet's triangle (world, counter-clockwise) and its corners moved in by the margin */
    private final float[] triX = new float[3], triY = new float[3];
    private final float[] shrunkX = new float[3], shrunkY = new float[3];
    private final float[] projected = new float[2];
    /** The point given to nearestInShrunk was inside - projected is that point, not moved onto the edge */
    private boolean projectedInside;
    private final float[] com = new float[2];
    private final BodyPose candidate = new BodyPose();
    private final BodyPose nominal = new BodyPose();
    private final BodyPose comPose = new BodyPose();

    Crawl(GaitPlanner planner, GaitConfig config, int legCount) {
        this.planner = planner;
        this.config = config;
        this.legCount = legCount;
        this.perStep = new float[legCount][2];
    }

    /** No crawl in progress */
    void reset() {
        stage = Stage.PLAN;
        stepLeg = -1;
        orderPosition = 0;
        walking = false;
        scale = 1;
        anchored = false;
    }

    /** Not crawling (the posture transitions): the next start anchors the nominal pose anew */
    void inactive() {
        if (anchored || stage != Stage.PLAN) {
            reset();
        }
    }

    /** Standing on four legs (the crawl moves the body and the legs): STANDING, quadruped, the legs up */
    boolean isActive() {
        return planner.postures.quad && planner.postures.posture == GaitPlanner.Posture.STANDING && planner.hasRaisedLegs();
    }

    /** The leg the crawl lifts next (-1 = none) - GaitPlanner.getCrawlNext */
    int nextLeg() {
        return stage == Stage.SWING ? -1 : stepLeg;
    }

    // ---------------------------------------------------------------- body

    /** GaitPlanner.moveBody on four legs: the body moves only while shifting, towards the planned pose */
    void moveBody(float dt) {
        if (stage != Stage.SHIFT) {
            planner.speedScale = stage == Stage.SWING ? scale : 1;
            return;
        }
        BodyPose pose = planner.getPose();
        float dx = targetX - pose.x, dy = targetY - pose.y, dyaw = targetYaw - pose.yaw;
        float distance = (float) Math.sqrt(dx * dx + dy * dy);
        shiftTime += dt;
        // the rest of the way in the rest of the shift's time; the end of a long one not slower than quadShiftSpeed
        float part = Math.min(1, dt / Math.max(dt, config.quadShiftTime - shiftTime + dt));
        if (distance > 0 && distance * part < config.quadShiftSpeed * dt) {
            part = Math.min(1, config.quadShiftSpeed * dt / distance);
        }
        if (distance == 0 && dyaw != 0) {
            part = 1;
        }
        float lo = 0, hi = part;
        candidate.set(pose.x + dx * hi, pose.y + dy * hi, pose.z, pose.yaw + dyaw * hi, pose.roll, pose.pitch);
        if (planner.isFeasibleLifting(candidate, planner.stability.support(), stepLeg)) {
            lo = hi;
        } else {
            for (int k = 0; k < SCALE_ITERATIONS; k++) {
                float mid = (lo + hi) / 2;
                candidate.set(pose.x + dx * mid, pose.y + dy * mid, pose.z, pose.yaw + dyaw * mid, pose.roll, pose.pitch);
                if (planner.isFeasibleLifting(candidate, planner.stability.support(), stepLeg)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
        }
        pose.set(pose.x + dx * lo, pose.y + dy * lo, pose.z, pose.yaw + dyaw * lo, pose.roll, pose.pitch);
        planner.speedScale = lo > 0 ? scale : 0;
    }

    // ---------------------------------------------------------------- steps

    /** After the swings advanced: the step machine */
    void step() {
        if (!anchored) {
            BodyPose pose = planner.getPose();
            nominalX = pose.x;
            nominalY = pose.y;
            nominalYaw = pose.yaw;
            anchored = true;
        }
        if (stage == Stage.SWING) {
            if (planner.phase[stepLeg] == GaitPlanner.Phase.SWING) {
                return;
            }
            if (walking) {
                orderPosition = (orderPosition + 1) % LEGS;
            }
            stage = Stage.PLAN;
            stepLeg = -1;
        }
        if (stage == Stage.SHIFT) {
            BodyPose pose = planner.getPose();
            boolean arrived = Math.hypot(targetX - pose.x, targetY - pose.y) < ARRIVED_MM
                    && Math.abs(targetYaw - pose.yaw) < ARRIVED_RAD;
            if (!arrived && shiftTime <= SHIFT_GIVE_UP * config.quadShiftTime) {
                return;
            }
            if (stepLeg < 0) {
                stage = Stage.PLAN;   // the body back to the nominal pose (standing still): done
                return;
            }
            // the real body follows the commands ~0.1-0.15 s late (the servos): it gets there before the leg lifts
            if (arrived && config.quadLiftDelay > 0) {
                if (arrivedAt < 0) {
                    arrivedAt = shiftTime;
                }
                if (shiftTime - arrivedAt < config.quadLiftDelay) {
                    return;
                }
            }
            if (isStableWithout(stepLeg) && lift(stepLeg)) {
                stage = Stage.SWING;
                return;
            }
            stage = Stage.PLAN;   // it did not get there: plan again (another leg if this one can't)
        }
        plan();
    }

    /** The next step: its leg, the command's share, the pose to shift to - or nothing (standing, settled) */
    private void plan() {
        boolean moving = planner.isMovingCommanded();
        if (!moving) {
            walking = false;
            orderPosition = 0;
            if (!planner.postures.shouldSettle()) {   // after settleDelay, not while the stick tilts the body
                stepLeg = -1;
                scale = 1;
                return;
            }
            if (planner.tiltBlockingLeg < 0 && settled()) {
                stepLeg = -1;
                scale = 1;
                backToNominal();
                return;
            }
        } else if (!walking || isNewDirection()) {
            walking = setOrder();
            orderPosition = 0;
        }
        // the cycle's next leg, or the furthest unsettled one standing still; one that can't be lifted is passed over
        for (int attempt = 0; attempt < LEGS; attempt++) {
            int leg = moving && walking ? order[(orderPosition + attempt) % LEGS] : furthest(attempt);
            if (leg < 0) {
                break;
            }
            if (planStep(leg, moving && walking)) {
                if (moving && walking && attempt > 0) {
                    // it takes the current slot, the passed over leg the next one
                    swapOrder(orderPosition, (orderPosition + attempt) % LEGS);
                }
                return;
            }
        }
        stepLeg = -1;   // nothing possible now: hold still, try again next tick
        planner.speedScale = 0;
    }

    /** Plan leg's step: false if no reachable pose keeps the centre of mass inside its triangle */
    private boolean planStep(int leg, boolean moving) {
        // each foot's motion over a step at the full command (level body frame)
        float step = config.quadShiftTime + config.swingDuration;
        for (int i = 0; i < legCount; i++) {
            planner.neutralPoint(i, neutral);
            perStep[i][0] = moving ? planner.footVelocityX(neutral[0], neutral[1]) * step : 0;
            perStep[i][1] = moving ? planner.footVelocityY(neutral[0], neutral[1]) * step : 0;
        }
        scale = moving ? commandShare(leg) : 0;
        // the nominal pose moved by the command's share of a step (world frame)
        BodyPose pose = planner.getPose();
        float cos = (float) Math.cos(nominalYaw), sin = (float) Math.sin(nominalYaw);
        float ax = planner.commandVx * step * scale, ay = planner.commandVy * step * scale;
        float dyaw = planner.commandYawRate * step * scale;
        // a shorter advance until the stable pose is reachable
        for (float share = 1; share >= 0; share -= 0.25f) {
            float nx = nominalX + (ax * cos - ay * sin) * share, ny = nominalY + (ax * sin + ay * cos) * share;
            float yaw = nominalYaw + dyaw * share;
            if (!stablePose(leg, nx, ny, yaw)) {
                return false;   // the triangle can't hold the centre of mass at all
            }
            candidate.set(projected[0], projected[1], pose.z, yaw, pose.roll, pose.pitch);
            if (planner.isFeasibleLifting(candidate, planner.stability.support(), leg)) {
                nominalX = nx;
                nominalY = ny;
                nominalYaw = candidate.yaw;
                targetX = projected[0];
                targetY = projected[1];
                targetYaw = candidate.yaw;
                stepLeg = leg;
                stage = Stage.SHIFT;
                shiftTime = 0;
                arrivedAt = -1;
                return true;
            }
        }
        return false;
    }

    /**
     * The largest share (0..1) of the command that keeps every stance foot within quadStride of its neutral point
     * until its own next step - the step's leg after this shift, the others after as many shifts as steps until
     * their turn - and the step's leg's landing point (two steps ahead) too
     */
    private float commandShare(int leg) {
        if (fits(leg, 1)) {
            return 1;
        }
        float lo = 0, hi = 1;
        for (int k = 0; k < SCALE_ITERATIONS; k++) {
            float mid = (lo + hi) / 2;
            if (fits(leg, mid)) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        return lo;
    }

    private boolean fits(int leg, float share) {
        float limit = config.quadStride * config.quadStride;
        for (int i = 0; i < legCount; i++) {
            if (planner.phase[i] != GaitPlanner.Phase.STANCE) {
                continue;
            }
            offset(i, point);
            int shifts = shiftsUntilStep(i, leg);
            float x = point[0] + perStep[i][0] * share * shifts;
            float y = point[1] + perStep[i][1] * share * shifts;
            if (x * x + y * y > limit) {
                return false;
            }
        }
        float lx = 2 * perStep[leg][0] * share, ly = 2 * perStep[leg][1] * share;
        return lx * lx + ly * ly <= limit;
    }

    /** How many shifts leg i stands through before its step (the step's leg: this one shift) */
    private int shiftsUntilStep(int i, int leg) {
        int at = -1, current = -1;
        for (int k = 0; k < LEGS; k++) {
            if (order[k] == i) {
                at = k;
            }
            if (order[k] == leg) {
                current = k;
            }
        }
        if (at < 0 || current < 0) {
            return i == leg ? 1 : LEGS;
        }
        return (at - current + LEGS) % LEGS + 1;
    }

    /**
     * The point nearest (nx, ny) where the other three feet's triangle holds the centre of mass with the margin
     * (required + quadSwayExtra + AIM_IN) - into projected. False if that shrunk triangle is empty.
     */
    private boolean stablePose(int lifted, float nx, float ny, float yaw) {
        return stablePose(lifted, nx, ny, yaw, planner.stability.required() + config.quadSwayExtra + AIM_IN);
    }

    /** stablePose with the given margin, mm; yaw: the body's at (nx, ny) - the centre of mass's offset turns with it */
    private boolean stablePose(int lifted, float nx, float ny, float yaw, float margin) {
        int n = 0;
        for (int i = 0; i < legCount && n < 3; i++) {
            if (i != lifted && planner.phase[i] == GaitPlanner.Phase.STANCE) {
                triX[n] = planner.footWorld[i][0];
                triY[n] = planner.footWorld[i][1];
                n++;
            }
        }
        if (n < 3) {
            return false;
        }
        if ((triX[1] - triX[0]) * (triY[2] - triY[0]) - (triY[1] - triY[0]) * (triX[2] - triX[0]) < 0) {
            float x = triX[1], y = triY[1];
            triX[1] = triX[2];
            triY[1] = triY[2];
            triX[2] = x;
            triY[2] = y;
        }
        // corner k: the edges (k-1 -> k) and (k -> k+1) moved inwards by the margin, crossed
        for (int k = 0; k < 3; k++) {
            if (!shrunkCorner((k + 2) % 3, k, (k + 1) % 3, margin)) {
                return false;
            }
        }
        float area2 = (shrunkX[1] - shrunkX[0]) * (shrunkY[2] - shrunkY[0]) - (shrunkY[1] - shrunkY[0]) * (shrunkX[2] - shrunkX[0]);
        if (area2 <= 0) {
            return false;   // the margin is more than the triangle's inradius
        }
        // the body position (nx, ny) -> its centre of mass (on a slope downhill of it - GaitPlanner.centreOfMass) and back
        BodyPose pose = planner.getPose();
        comPose.set(pose.x, pose.y, pose.z, yaw, pose.roll, pose.pitch);
        planner.centreOfMass(comPose, com);
        float ox = com[0] - pose.x, oy = com[1] - pose.y;
        if (ox == 0 && oy == 0) {
            nearestInShrunk(nx, ny);
        } else {
            nearestInShrunk(nx + ox, ny + oy);
            projected[0] -= ox;
            projected[1] -= oy;
        }
        return true;
    }

    /** Corner b of the shrunk triangle: edges (a -> b) and (b -> c) moved inwards by margin, crossed */
    private boolean shrunkCorner(int a, int b, int c, float margin) {
        float e1x = triX[b] - triX[a], e1y = triY[b] - triY[a];
        float e2x = triX[c] - triX[b], e2y = triY[c] - triY[b];
        float l1 = (float) Math.sqrt(e1x * e1x + e1y * e1y), l2 = (float) Math.sqrt(e2x * e2x + e2y * e2y);
        float det = e1x * e2y - e1y * e2x;
        if (l1 < GaitPlanner.EPSILON || l2 < GaitPlanner.EPSILON || Math.abs(det) < GaitPlanner.EPSILON) {
            return false;
        }
        // points on the moved edges (the inward normal of a counter-clockwise edge points left)
        float p1x = triX[a] - e1y / l1 * margin, p1y = triY[a] + e1x / l1 * margin;
        float p2x = triX[b] - e2y / l2 * margin, p2y = triY[b] + e2x / l2 * margin;
        float t = ((p2x - p1x) * e2y - (p2y - p1y) * e2x) / det;
        shrunkX[b] = p1x + e1x * t;
        shrunkY[b] = p1y + e1y * t;
        return true;
    }

    /** The point of the shrunk triangle nearest (x, y) - into projected */
    private void nearestInShrunk(float x, float y) {
        boolean inside = true;
        for (int k = 0; k < 3; k++) {
            int m = (k + 1) % 3;
            if ((shrunkX[m] - shrunkX[k]) * (y - shrunkY[k]) - (shrunkY[m] - shrunkY[k]) * (x - shrunkX[k]) < 0) {
                inside = false;
            }
        }
        projectedInside = inside;
        if (inside) {
            projected[0] = x;
            projected[1] = y;
            return;
        }
        float best = Float.POSITIVE_INFINITY;
        for (int k = 0; k < 3; k++) {
            int m = (k + 1) % 3;
            float ex = shrunkX[m] - shrunkX[k], ey = shrunkY[m] - shrunkY[k];
            float length2 = ex * ex + ey * ey;
            float t = length2 > 0 ? Math.max(0, Math.min(1, ((x - shrunkX[k]) * ex + (y - shrunkY[k]) * ey) / length2)) : 0;
            float px = shrunkX[k] + ex * t, py = shrunkY[k] + ey * t;
            float d = (px - x) * (px - x) + (py - y) * (py - y);
            if (d < best) {
                best = d;
                projected[0] = px;
                projected[1] = py;
            }
        }
    }

    /** The other stance feet hold the centre of mass now with the required margin (the body is still in a swing) */
    private boolean isStableWithout(int lifted) {
        BodyPose pose = planner.getPose();
        return lifted >= 0 && stablePose(lifted, pose.x, pose.y, pose.yaw, planner.stability.required()) && projectedInside;
    }

    /**
     * Lift the step's leg to its foothold: two steps of its foot's motion ahead of its neutral point (at the nominal
     * pose), clear
     */
    private boolean lift(int leg) {
        planner.neutralPoint(leg, neutral);
        float cos = (float) Math.cos(nominalYaw), sin = (float) Math.sin(nominalYaw);
        for (float fraction : FOOTHOLD_FRACTIONS) {
            float x = neutral[0] - 2 * perStep[leg][0] * scale * fraction, y = neutral[1] - 2 * perStep[leg][1] * scale * fraction;
            // nominal frame -> world -> the body's level frame now
            Frames.worldToLevel(planner.getPose(), nominalX + x * cos - y * sin, nominalY + x * sin + y * cos, 0, target);
            target[2] = neutral[2];
            if (planner.swingLegs.isFootholdClear(leg, target, false)) {
                System.arraycopy(target, 0, planner.swings[leg].target, 0, 3);
                planner.swingLegs.rememberLiftOffset(leg);
                planner.swingLegs.start(leg, config.swingDuration, config.stepHeight);
                planner.swings[leg].lastWalkTime = planner.swings[leg].time;
                return true;
            }
        }
        return false;
    }

    // ---------------------------------------------------------------- standing still

    /** Every stance foot within settleTolerance of its neutral point */
    private boolean settled() {
        for (int i = 0; i < legCount; i++) {
            if (planner.phase[i] == GaitPlanner.Phase.STANCE && offsetLength(i) > config.settleTolerance) {
                return false;
            }
        }
        return true;
    }

    /** The rank-th furthest stance foot from its neutral point beyond settleTolerance (-1 = none); a leg blocking the levelling first */
    private int furthest(int rank) {
        if (planner.tiltBlockingLeg >= 0) {
            return rank == 0 ? planner.tiltBlockingLeg : -1;
        }
        int found = -1;
        float below = Float.POSITIVE_INFINITY;
        for (int r = 0; r <= rank; r++) {
            found = -1;
            float best = config.settleTolerance;
            for (int i = 0; i < legCount; i++) {
                if (planner.phase[i] != GaitPlanner.Phase.STANCE) {
                    continue;
                }
                float offset = offsetLength(i);
                if (offset > best && offset < below) {
                    best = offset;
                    found = i;
                }
            }
            if (found < 0) {
                return -1;
            }
            below = best;
        }
        return found;
    }

    /** Leg i's foot from its neutral point at the nominal pose (level, nominal frame) - into out[0..1] */
    private void offset(int i, float[] out) {
        planner.neutralPoint(i, neutral);
        float[] foot = planner.footWorld[i];
        float dx = foot[0] - nominalX, dy = foot[1] - nominalY;
        float cos = (float) Math.cos(nominalYaw), sin = (float) Math.sin(nominalYaw);
        out[0] = dx * cos + dy * sin - neutral[0];
        out[1] = -dx * sin + dy * cos - neutral[1];
    }

    private float offsetLength(int i) {
        offset(i, point);
        return (float) Math.sqrt(point[0] * point[0] + point[1] * point[1]);
    }

    /** Standing still, the feet in place: the body shifts back to the nominal pose (no leg lifted) */
    private void backToNominal() {
        BodyPose pose = planner.getPose();
        if (Math.hypot(nominalX - pose.x, nominalY - pose.y) < ARRIVED_MM && Math.abs(nominalYaw - pose.yaw) < ARRIVED_RAD) {
            return;
        }
        targetX = nominalX;
        targetY = nominalY;
        targetYaw = nominalYaw;
        stage = Stage.SHIFT;
        shiftTime = 0;
        arrivedAt = -1;
    }

    // ---------------------------------------------------------------- order

    /**
     * The cycle's order: hind A, the fore leg on its side, hind B, the other fore leg (hind / fore: the two feet
     * behind / ahead along the body's motion, their neutral points; A / B: the two sides of it), starting with the
     * hind leg further behind; within 22.5 deg of a diagonal the fore leg on the other side; turning in place: around
     * the body against the turn. False if not on four legs.
     */
    private boolean setOrder() {
        int count = 0;
        for (int i = 0; i < legCount; i++) {
            if (planner.phase[i] != GaitPlanner.Phase.RAISED) {
                if (count == LEGS) {
                    return false;
                }
                fourLegs[count++] = i;
            }
        }
        if (count != LEGS) {
            return false;
        }
        float mx = planner.commandVx, my = planner.commandVy;
        orderVx = mx;
        orderVy = my;
        orderYaw = planner.commandYawRate;
        float speed = (float) Math.sqrt(mx * mx + my * my);
        if (speed < MIN_SPEED) {
            for (int k = 0; k < LEGS; k++) {
                order[k] = fourLegs[planner.commandYawRate > 0 ? (LEGS - k) % LEGS : k];
            }
            startFurthestBehind();
            return true;
        }
        mx /= speed;
        my /= speed;
        for (int k = 0; k < LEGS; k++) {
            planner.neutralPoint(fourLegs[k], point);
            keys[k] = point[0] * mx + point[1] * my;
            sides[k] = mx * point[1] - my * point[0];
        }
        for (int a = 1; a < LEGS; a++) {
            for (int b = a; b > 0 && keys[b] < keys[b - 1]; b--) {
                swapSorted(b, b - 1);
            }
        }
        boolean sameSide = sides[0] * sides[2] > 0;
        boolean diagonal = Math.abs(2 * mx * my) > DIAGONAL_SIN;
        boolean firstFore2 = sameSide != diagonal;
        order[0] = fourLegs[0];
        order[1] = firstFore2 ? fourLegs[2] : fourLegs[3];
        order[2] = fourLegs[1];
        order[3] = firstFore2 ? fourLegs[3] : fourLegs[2];
        startFurthestBehind();
        return true;
    }

    /** The command turned so much since the order was set that the cycle starts again (from the leg furthest behind) */
    private boolean isNewDirection() {
        float vx = planner.commandVx, vy = planner.commandVy, yaw = planner.commandYawRate;
        float speed = (float) Math.sqrt(vx * vx + vy * vy), before = (float) Math.sqrt(orderVx * orderVx + orderVy * orderVy);
        if (speed < MIN_SPEED || before < MIN_SPEED) {
            // turning in place (now or before): a new cycle when that changes or the turn reverses
            return (speed < MIN_SPEED) != (before < MIN_SPEED) || speed < MIN_SPEED && yaw * orderYaw < 0;
        }
        return (vx * orderVx + vy * orderVy) / (speed * before) < NEW_DIRECTION_COS;
    }

    /** The order rotated (the sequence kept) to start with the leg furthest behind along its own foot's motion */
    private void startFurthestBehind() {
        int best = 0;
        float bestBehind = Float.NEGATIVE_INFINITY;
        for (int k = 0; k < LEGS; k++) {
            float behind = planner.swingLegs.behindNeutral(order[k]);
            if (behind > bestBehind) {
                bestBehind = behind;
                best = k;
            }
        }
        for (int k = 0; k < best; k++) {
            int first = order[0];
            System.arraycopy(order, 1, order, 0, LEGS - 1);
            order[LEGS - 1] = first;
        }
    }

    private void swapSorted(int a, int b) {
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

    private void swapOrder(int a, int b) {
        int leg = order[a];
        order[a] = order[b];
        order[b] = leg;
    }

    // ---------------------------------------------------------------- the posture transitions

    /**
     * On four legs outside the crawl (the way into / out of the quadruped mode: Settler, RaisedLegs): shift the body
     * as little as it takes to lift leg `lifted` (swayNeed)
     */
    boolean swayFor(int lifted, float dt) {
        float need = planner.stability.swayNeed(lifted, sway);
        if (need > 0 && need < Float.POSITIVE_INFINITY) {
            return planner.shiftBody(sway[0] * need, sway[1] * need, dt);
        }
        return true;
    }
}
