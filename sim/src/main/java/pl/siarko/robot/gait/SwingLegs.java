package pl.siarko.robot.gait;

import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.LegMount;

/**
 * Legs in the air (phase SWING): their footholds, the path from lift-off to landing (an arc around the coxa, lifted,
 * within the servo limits), how long a step takes, holding back from a neighbour in the way.
 *
 * Part of GaitPlanner (its phases, feet, neighbours, reach and command); C++: gait/swingLegs.h.
 */
final class SwingLegs {

    /** chooseFoothold: shorter steps by this fraction of the reach until one is clear of the neighbours */
    private static final float FRACTION_STEP = 0.2f;
    /** A swing leg held this many ticks by a neighbour in its way picks a new foothold */
    private static final int HOLD_REPLAN_TICKS = 3;
    /**
     * A swing replanned this many times since its lift puts the foot straight down (putDown): a new foothold "clear"
     * of the neighbours whose path is blocked again at once replanned for good - the foot hung just above the floor,
     * the next leg could not lift, the body stood (00072 at 101 mm, 2026-10-26; the harness: 4 of 100 random sequences
     * at 90-110 mm with LEVEL's tilt / slope, up to 7 s)
     */
    private static final int MAX_REPLANS = 3;
    /**
     * A foot put down (putDown) is not lifted again for this long, s: as urgent as its neighbour (both out of room),
     * it won the tie, was lifted at once into the same blocked path, and the neighbour waited for good
     */
    static final float PUT_DOWN_REST = 0.5f;
    /**
     * Lift over a swing: t (1 - t) (2 - t) scaled to a peak of 1 (3 sqrt(3) / 2) - smooth like a parabola,
     * but up ~30 % faster after lift-off and highest at 42 % of the swing (catches less on a soft floor)
     */
    private static final float LIFT_SHAPE = 2.5980762f;
    /** Peak / average speed of the swing's horizontal move (smoothstep) */
    private static final float MOVE_PEAK = 1.5f;
    /** Peak / average speed of the lift right after lift-off: d/dt of LIFT_SHAPE t (1 - t) (2 - t) at 0 */
    private static final float LIFT_PEAK = 2 * LIFT_SHAPE;

    /** A leg's swing: from start to target (level body frame) over time s, lifted by lift mm */
    static final class Swing {
        final float[] start = new float[3];
        final float[] target = new float[3];
        /** 0 = lift-off .. 1 = landed */
        float progress;
        float lift;
        /** Duration of the current swing, s */
        float time;
        /** The shortest it was allowed to take (swingDuration or settleSwingDuration) - for a replan */
        float minTime;
        /** The swing puts the foot straight down where it was held (putDown) */
        boolean down;
        /** Ticks a neighbour in its way has held it (see HOLD_REPLAN_TICKS) */
        int heldTicks;
        /** New footholds since the lift (see MAX_REPLANS) */
        int replans;
        /** After a putDown landed: not lifted again for this long, s (PUT_DOWN_REST) */
        float rest;
        /** Duration of the leg's last walking swing, s (0 = none yet) */
        float lastWalkTime;
        /** How far behind its neutral point (along the foot's motion) the leg was last lifted, mm */
        float liftBehind;
    }

    private final GaitPlanner planner;
    private final GaitConfig config;
    private final LegKinematics kinematics;
    private final LegMount[] legs;
    private final int legCount;
    /** Each leg's swing (the current one, SWING legs) and what its walking swings leave behind */
    final Swing[] swings;
    // --- scratch ---
    private final float[] point = new float[3];
    private final float[] point2 = new float[3];
    private final float[] nextSwing = new float[3];
    private final float[] desired = new float[3];
    private final JointAngles angles = new JointAngles();
    private final JointAngles startAngles = new JointAngles();
    private final JointAngles targetAngles = new JointAngles();
    private final JointAngles fromAngles = new JointAngles();
    private final JointAngles toAngles = new JointAngles();

    SwingLegs(GaitPlanner planner, GaitConfig config, LegKinematics kinematics, LegMount[] legs) {
        this.planner = planner;
        this.config = config;
        this.kinematics = kinematics;
        this.legs = legs;
        this.legCount = legs.length;
        this.swings = new Swing[legCount];
        for (int i = 0; i < legCount; i++) {
            swings[i] = new Swing();
        }
    }

    /** Swings move on; a neighbour in the way holds one in the air (a new foothold after a while); landed: STANCE */
    void advance(float dt) {
        float ground = -planner.getPose().z;
        for (int i = 0; i < legCount; i++) {
            if (planner.phase[i] != GaitPlanner.Phase.SWING) {
                continue;
            }
            float previous = swings[i].progress;
            swings[i].progress += dt / swings[i].time;
            // A neighbour may have moved into the path (the command changed since lift-off):
            // wait in the air rather than hit it
            position(i, nextSwing);
            if (!swings[i].down && wouldGetCloser(i, nextSwing)) {
                swings[i].progress = previous;
                if (++swings[i].heldTicks >= HOLD_REPLAN_TICKS) {
                    replan(i);
                }
                continue;
            }
            swings[i].heldTicks = 0;
            if (swings[i].progress >= 1) {
                swings[i].rest = swings[i].down ? PUT_DOWN_REST : 0;
                Frames.levelToWorld(planner.getPose(), swings[i].target[0], swings[i].target[1], ground, planner.footWorld[i]);
                planner.footWorld[i][2] = 0;
                planner.phase[i] = GaitPlanner.Phase.STANCE;
            }
        }
    }

    /**
     * The neighbour in the way is on the ground and the body won't push it closer, so waiting would
     * never end - start a new swing from where the foot is now, to a foothold clear of the neighbours
     */
    void replan(int i) {
        // not predicting the neighbours: they are stuck too (the body waits for this leg to land)
        if (++swings[i].replans > MAX_REPLANS || !chooseFoothold(i, nextSwing, false)) {
            putDown(i);
            return;
        }
        swings[i].down = false;
        startHere(i);
        swings[i].target[0] = nextSwing[0];
        swings[i].target[1] = nextSwing[1];
        swings[i].target[2] = nextSwing[2];
        swings[i].progress = 0;
        swings[i].time = timeFor(i, swings[i].minTime);
        swings[i].heldTicks = 0;
    }

    /**
     * No clear foothold for a held swing: put the foot straight down where it is - seen from above it does not
     * move, so it gets no closer to the neighbour (the knee may shift a little: not checked). Otherwise the leg
     * could hang in the air for good while the others wait for it (seen with slower, joint speed limited swings).
     */
    void putDown(int i) {
        if (!planner.reach.inBody(i, planner.footBody[i][0], planner.footBody[i][1], -planner.getPose().z, planner.poseTilt)) {
            return;
        }
        startHere(i);
        swings[i].target[0] = planner.footBody[i][0];
        swings[i].target[1] = planner.footBody[i][1];
        swings[i].target[2] = -planner.getPose().z;
        swings[i].lift = 0;
        swings[i].progress = 0;
        swings[i].time = timeFor(i, swings[i].minTime);
        swings[i].heldTicks = 0;
        swings[i].down = true;
    }

    boolean wouldGetCloser(int i, float[] next) {
        for (int k = -1; k <= 1; k += 2) {
            int j = planner.neighbour(i, k);
            float after = planner.reach.legDistance(i, next, j, planner.footBody[j], planner.poseTilt);
            if (after < config.legClearance && after < planner.reach.legDistance(i, planner.footBody[i], j, planner.footBody[j], planner.poseTilt) - GaitPlanner.EPSILON) {
                return true;
            }
        }
        return false;
    }

    /**
     * Swing foot position in the body frame. The horizontal move is interpolated in the leg's polar
     * coordinates (coxa angle and distance from the coxa axis): the reachable area is an annular
     * sector around the coxa, and a straight line between two of its points can cut through the hole
     * in the middle, an arc around the coxa can not. Smooth start/stop, lift highest at 42 % (LIFT_SHAPE).
     * Near the edge of reach the servos may not allow the full lift - the foot is then raised as high
     * as they do allow at that point.
     */
    void position(int i, float[] out) {
        float t = Math.min(1, swings[i].progress);
        float s = t * t * (3 - 2 * t);
        LegMount mount = legs[i];
        float ground = -planner.getPose().z - mount.z;

        Frames.bodyToLeg(mount, swings[i].start[0], swings[i].start[1], swings[i].start[2], point);
        float startAngle = (float) Math.atan2(point[1], point[0]);
        float startRadius = (float) Math.sqrt(point[0] * point[0] + point[1] * point[1]);
        float startZ = point[2];
        Frames.bodyToLeg(mount, swings[i].target[0], swings[i].target[1], swings[i].target[2], point);
        float targetAngle = (float) Math.atan2(point[1], point[0]);
        float targetRadius = (float) Math.sqrt(point[0] * point[0] + point[1] * point[1]);

        float angle = startAngle + (targetAngle - startAngle) * s;
        float radius = startRadius + (targetRadius - startRadius) * s;
        float x = radius * (float) Math.cos(angle);
        float y = radius * (float) Math.sin(angle);
        float base = startZ + (ground - startZ) * s;

        float lift = swings[i].lift * LIFT_SHAPE * t * (1 - t) * (2 - t);
        if (lift > 0 && !planner.reach.inLeg(i, x, y, base + lift, planner.poseTilt)) {
            float lo = 0, hi = lift;
            for (int k = 0; k < GaitPlanner.SEARCH_ITERATIONS; k++) {
                float mid = (lo + hi) / 2;
                if (planner.reach.inLeg(i, x, y, base + mid, planner.poseTilt)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            lift = lo;
        }
        if (!planner.reach.inLeg(i, x, y, base + lift, planner.poseTilt)) {
            // Close to the body the reachable area is curved and even the arc can leave it.
            // Servo limits are a box in joint space, so interpolating joint angles always stays
            // within them - follow that path, as close to the desired point as reachable.
            desired[0] = x;
            desired[1] = y;
            desired[2] = base + lift;
            jointSpacePosition(i, s, point);
            float lo = 0, hi = 1;
            for (int k = 0; k < GaitPlanner.SEARCH_ITERATIONS; k++) {
                float mid = (lo + hi) / 2;
                if (planner.reach.inLeg(i, point[0] + (desired[0] - point[0]) * mid,
                        point[1] + (desired[1] - point[1]) * mid,
                        point[2] + (desired[2] - point[2]) * mid, planner.poseTilt)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            x = point[0] + (desired[0] - point[0]) * lo;
            y = point[1] + (desired[1] - point[1]) * lo;
            float z = point[2] + (desired[2] - point[2]) * lo;
            Frames.legToBody(mount, x, y, z, out);
            return;
        }
        Frames.legToBody(mount, x, y, base + lift, out);
    }

    /**
     * Foot position (level leg frame) after interpolating joint angles from the lift-off point to the landing point
     */
    void jointSpacePosition(int i, float s, float[] out) {
        LegMount mount = legs[i];
        Frames.bodyToLeg(mount, swings[i].start[0], swings[i].start[1], swings[i].start[2], out);
        planner.reach.levelLegToLeg(i, out[0], out[1], out[2], out, planner.poseTilt);
        kinematics.inverse(out[0], out[1], out[2], startAngles);
        Frames.bodyToLeg(mount, swings[i].target[0], swings[i].target[1], -planner.getPose().z, out);
        planner.reach.levelLegToLeg(i, out[0], out[1], out[2], out, planner.poseTilt);
        kinematics.inverse(out[0], out[1], out[2], targetAngles);
        angles.set(
                startAngles.coxa + (targetAngles.coxa - startAngles.coxa) * s,
                startAngles.femur + (targetAngles.femur - startAngles.femur) * s,
                startAngles.tibia + (targetAngles.tibia - startAngles.tibia) * s);
        kinematics.forward(angles, out);
        planner.reach.legToLevelLeg(i, out[0], out[1], out[2], out, planner.poseTilt);
    }

    /** swings[i].liftBehind: how far behind its neutral point the foot of leg i is now */
    void rememberLiftOffset(int i) {
        swings[i].liftBehind = behindNeutral(i);
    }

    /** How far behind its neutral point the foot of stance leg i is along the foot's motion, mm */
    float behindNeutral(int i) {
        planner.neutralPoint(i, point2);
        float ux = planner.footVelocityX(point2[0], point2[1]);
        float uy = planner.footVelocityY(point2[0], point2[1]);
        float speed = (float) Math.sqrt(ux * ux + uy * uy);
        return speed < GaitPlanner.EPSILON ? 0
                : ((planner.footBody[i][0] - point2[0]) * ux + (planner.footBody[i][1] - point2[1]) * uy) / speed;
    }

    /** Swing i starts where its foot is now */
    private void startHere(int i) {
        swings[i].start[0] = planner.footBody[i][0];
        swings[i].start[1] = planner.footBody[i][1];
        swings[i].start[2] = planner.footBody[i][2];
    }

    /** Leg i into the air towards swings[i].target */
    void start(int i, float duration, float height) {
        swings[i].down = false;
        startHere(i);
        swings[i].progress = 0;
        swings[i].lift = height;
        swings[i].minTime = duration;
        swings[i].time = timeFor(i, duration);
        swings[i].heldTicks = 0;
        swings[i].replans = 0;
        planner.phase[i] = GaitPlanner.Phase.SWING;
    }

    /**
     * How long the swing of leg i (start -> target, lift) must take so that no joint
     * turns faster than maxJointSpeed, at least minTime. From the joint moves of the whole step and of the
     * lift alone, times the peak / average speed of their profiles (the lift is fastest right after
     * lift-off, the move in the middle) - 3 IK calls instead of sampling the path.
     */
    float timeFor(int i, float minTime) {
        return stepTimeFor(i, swings[i].start, swings[i].target, swings[i].lift, minTime);
    }

    /**
     * How long a step of leg i from `from` (body frame) to `to` (on the floor: its z is not used) lifted `lift` must take so that
     * no joint turns faster than maxJointSpeed, at least minTime - see timeFor
     */
    float stepTimeFor(int i, float[] from, float[] to, float lift, float minTime) {
        if (config.maxJointSpeed <= 0) {
            return minTime;
        }
        LegMount mount = legs[i];
        Frames.bodyToLeg(mount, from[0], from[1], from[2], point);
        planner.reach.levelLegToLeg(i, point[0], point[1], point[2], point2, planner.poseTilt);
        if (!kinematics.inverse(point2[0], point2[1], point2[2], fromAngles)) {
            return minTime;
        }
        float needed = 0;
        Frames.bodyToLeg(mount, to[0], to[1], -planner.getPose().z, point2);
        planner.reach.levelLegToLeg(i, point2[0], point2[1], point2[2], point2, planner.poseTilt);
        if (kinematics.inverse(point2[0], point2[1], point2[2], toAngles)) {
            needed = MOVE_PEAK * largestJointChange(fromAngles, toAngles);
        }
        if (lift > 0) {
            planner.reach.levelLegToLeg(i, point[0], point[1], point[2] + lift, point2, planner.poseTilt);
            if (kinematics.inverse(point2[0], point2[1], point2[2], toAngles)) {
                needed = Math.max(needed, LIFT_PEAK * largestJointChange(fromAngles, toAngles));
            }
        }
        return Math.max(minTime, needed / config.maxJointSpeed);
    }

    static float largestJointChange(JointAngles a, JointAngles b) {
        return Math.max(Math.abs(b.coxa - a.coxa), Math.max(Math.abs(b.femur - a.femur), Math.abs(b.tibia - a.tibia)));
    }

    /**
     * New foothold (body frame): from the neutral point, against the direction the foot will travel
     * during stance, most of the way to the edge of reach - so the next stance is as long as possible.
     */
    boolean chooseFoothold(int i, float[] out) {
        return chooseFoothold(i, out, true);
    }

    /** @param predict also keep clear of where the neighbours will be when the foot lands */
    boolean chooseFoothold(int i, float[] out, boolean predict) {
        planner.neutralPoint(i, point2);
        float ux = planner.footVelocityX(point2[0], point2[1]);
        float uy = planner.footVelocityY(point2[0], point2[1]);
        float speed = (float) Math.sqrt(ux * ux + uy * uy);
        if (speed < GaitPlanner.EPSILON) {
            out[0] = point2[0];
            out[1] = point2[1];
            out[2] = point2[2];
            return true;
        }
        float dx = -ux / speed, dy = -uy / speed;
        // as far ahead as the foot was behind at lift-off (stroke centring), within the limits
        float offset = Math.max(config.maxStepOffset, Math.min(swings[i].liftBehind, config.maxCenteredStepOffset));
        float reach = Math.min(planner.reachAlongRay(i, point2[0], point2[1], point2[2], dx, dy),
                offset / config.footholdFraction);
        // Shorter and shorter steps until the foothold is clear of the neighbours
        for (float fraction = config.footholdFraction; fraction >= 0 && reach >= 0; fraction -= FRACTION_STEP) {
            out[0] = point2[0] + dx * reach * Math.max(0, fraction);
            out[1] = point2[1] + dy * reach * Math.max(0, fraction);
            out[2] = point2[2];
            if (isFootholdClear(i, out, predict)) {
                return true;
            }
        }
        return false;
    }

    /**
     * Foothold must be allowed now, clear of where the neighbours will be when it lands, and the
     * middle of the swing must be clear of the neighbours now
     */
    boolean isFootholdClear(int i, float[] target) {
        return isFootholdClear(i, target, true);
    }

    boolean isFootholdClear(int i, float[] target, boolean predict) {
        if (!planner.isFootAllowed(i, target[0], target[1], target[2])) {
            return false;
        }
        // middle of the swing - an arc around the coxa, see position
        LegMount mount = legs[i];
        Frames.bodyToLeg(mount, planner.footBody[i][0], planner.footBody[i][1], planner.footBody[i][2], point);
        float a0 = (float) Math.atan2(point[1], point[0]);
        float r0 = (float) Math.sqrt(point[0] * point[0] + point[1] * point[1]);
        float z0 = point[2];
        Frames.bodyToLeg(mount, target[0], target[1], target[2], point);
        float a1 = (float) Math.atan2(point[1], point[0]);
        float r1 = (float) Math.sqrt(point[0] * point[0] + point[1] * point[1]);
        float am = (a0 + a1) / 2, rm = (r0 + r1) / 2;
        Frames.legToBody(mount, rm * (float) Math.cos(am), rm * (float) Math.sin(am), (z0 + point[2]) / 2, point);
        float mx = point[0], my = point[1], mz = point[2];
        for (int k = -1; k <= 1; k += 2) {
            int j = planner.neighbour(i, k);
            if (!planner.isClearOf(i, mx, my, mz, j, planner.footBody[j])) {
                return false;
            }
            if (!predict) {
                continue;
            }
            float[] f = planner.footBody[j];
            point[0] = f[0] + planner.footVelocityX(f[0], f[1]) * config.swingDuration;
            point[1] = f[1] + planner.footVelocityY(f[0], f[1]) * config.swingDuration;
            point[2] = f[2];
            if (planner.reach.legDistance(i, target[0], target[1], target[2], j, point[0], point[1], point[2], planner.poseTilt) < config.legClearance) {
                return false;
            }
        }
        return true;
    }
}
