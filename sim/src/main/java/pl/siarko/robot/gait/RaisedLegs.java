package pl.siarko.robot.gait;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.JointLimits;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.LegMount;

/**
 * Legs out of the gait (phase RAISED - quadruped mode: the front legs): their way up from a foothold to the raised
 * pose and back down, the raised pose itself and the dance's joint offsets from it.
 *
 * Part of GaitPlanner (its phases, feet, stability and body shift); C++: gait/raisedLegs.h.
 */
final class RaisedLegs {

    /** Raising a leg: this share of the way lifts the foot straight up, the rest turns the joints to the raised pose */
    private static final float LIFT_SHARE = 0.25f;

    /** A RAISED leg */
    private static final class Raise {
        /** 0 = on the ground .. 1 = held up */
        float progress;
        /** +1 raising, -1 lowering, 0 still */
        int direction;
        /** The foot on the ground where the path starts / ends and above it (level body frame) */
        final float[] ground = new float[3];
        final float[] lifted = new float[3];
        /** Joint angles at lifted (coxa, femur, tibia) - the path turns them to the raised pose */
        final float[] from = new float[3];
        /** Dance (setOffset): the joints turned from the raised pose (rad, coxa / femur / tibia), wanted and now */
        final float[] offsetWanted = new float[3];
        final float[] offset = new float[3];
    }

    private final GaitPlanner planner;
    private final GaitConfig config;
    private final LegKinematics kinematics;
    private final LegMount[] legs;
    /** Servo travel of each leg - the raised pose stays within it */
    private final JointLimits[] limits;
    private final int legCount;
    /** The legs the quadruped mode raises */
    private final int raiseMask;
    private final Raise[] raises;
    // --- scratch ---
    private final JointAngles angles = new JointAngles();
    private final JointAngles raisedPose = new JointAngles();
    private final JointAngles heldPose = new JointAngles();
    private final float[] heldLeg = new float[3];
    private final float[] point = new float[3];
    private final float[] foothold = new float[3];

    RaisedLegs(GaitPlanner planner, GaitConfig config, LegKinematics kinematics, LegMount[] legs, JointLimits[] limits,
               int raiseMask) {
        this.planner = planner;
        this.config = config;
        this.kinematics = kinematics;
        this.legs = legs;
        this.limits = limits;
        this.legCount = legs.length;
        this.raiseMask = raiseMask;
        this.raises = new Raise[legCount];
        for (int i = 0; i < legCount; i++) {
            raises[i] = new Raise();
        }
    }

    /** No dance offsets, none wanted */
    void reset() {
        for (int i = 0; i < legCount; i++) {
            for (int j = 0; j < 3; j++) {
                raises[i].offset[j] = raises[i].offsetWanted[j] = 0;
            }
        }
    }

    /** Leg i is on its way up or down */
    boolean isMoving(int i) {
        return planner.phase[i] == GaitPlanner.Phase.RAISED && raises[i].direction != 0;
    }

    /**
     * Raising step 2: the legs of raiseMask go up one after the other, each once the others keep the centre of
     * mass inside their support (the body shifts towards it before). True when all are held up.
     */
    boolean raiseNext() {
        for (int i = 0; i < legCount; i++) {
            if ((raiseMask & (1 << i)) == 0) {
                continue;
            }
            if (planner.phase[i] == GaitPlanner.Phase.RAISED) {
                if (raises[i].direction != 0) {
                    return false;
                }
                continue;
            }
            if (planner.stability.isStableWithout(i)) {
                start(i, planner.footBody[i], 1);
            } else {
                planner.shiftBodyTowardsSupportWithout(i, planner.lastDt);
            }
            return false;
        }
        return true;
    }

    /**
     * Lowering step 1: the raised legs go down one after the other (the last raised first) to their six legs
     * neutral points - waiting while a neighbour is in the way. True when all are on the ground.
     */
    boolean lowerNext() {
        for (int i = legCount - 1; i >= 0; i--) {
            if (planner.phase[i] != GaitPlanner.Phase.RAISED) {
                continue;
            }
            if (raises[i].direction != 0) {
                return false;
            }
            planner.neutralPoint(i, foothold);
            // down from the raised pose itself (the dance's offsets back to none first: the path starts there)
            if (hasOffset(i)) {
                return false;
            }
            if (planner.isFootAllowed(i, foothold[0], foothold[1], foothold[2])) {
                start(i, foothold, -1);
            }
            return false;
        }
        return true;
    }

    /**
     * Leg i out of the gait: direction 1 raises it from `ground` (its foot, level body frame), -1 lowers it from the
     * raised pose to `ground` (a foothold). The path: straight up / down between `ground` and raiseLift above it
     * (as high as the servos allow), the joints turning between there and the raised pose (stays within the
     * servo limits: both ends are within them).
     */
    private void start(int i, float[] ground, int direction) {
        BodyPose pose = planner.getPose();
        Reach reach = planner.reach;
        float x = ground[0], y = ground[1], z = -pose.z;
        float lift = config.raiseLift;
        if (!reach.inBody(i, x, y, z + lift, planner.poseTilt)) {
            float lo = 0, hi = lift;
            for (int k = 0; k < GaitPlanner.SEARCH_ITERATIONS; k++) {
                float mid = (lo + hi) / 2;
                if (reach.inBody(i, x, y, z + mid, planner.poseTilt)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            lift = lo;
        }
        Raise r = raises[i];
        r.ground[0] = x;
        r.ground[1] = y;
        r.ground[2] = z;
        r.lifted[0] = x;
        r.lifted[1] = y;
        r.lifted[2] = z + lift;
        Frames.bodyToLeg(legs[i], x, y, z + lift, point);
        reach.levelLegToLeg(i, point[0], point[1], point[2], point, planner.poseTilt);
        kinematics.inverse(point[0], point[1], point[2], angles);
        r.from[0] = angles.coxa;
        r.from[1] = angles.femur;
        r.from[2] = angles.tibia;
        r.progress = direction > 0 ? 0 : 1;
        r.direction = direction;
        planner.phase[i] = GaitPlanner.Phase.RAISED;
    }

    /** Raising / lowering legs move on; a lowered leg lands (STANCE); held up legs follow the dance's offsets */
    void advance(float dt) {
        for (int i = 0; i < legCount; i++) {
            Raise r = raises[i];
            if (planner.phase[i] == GaitPlanner.Phase.RAISED && r.direction == 0) {
                // held up: the dance's joint offsets, rate limited; back to none outside the four legs stance
                boolean dancing = planner.canDance();
                for (int j = 0; j < 3; j++) {
                    r.offset[j] = GaitPlanner.approach(r.offset[j], dancing ? r.offsetWanted[j] : 0,
                            config.raisedOffsetSpeed * dt);
                }
            }
            if (planner.phase[i] != GaitPlanner.Phase.RAISED || r.direction == 0) {
                continue;
            }
            r.progress += r.direction * dt / config.raiseDuration;
            if (r.progress >= 1) {
                r.progress = 1;
                r.direction = 0;
            } else if (r.progress <= 0) {
                r.progress = 0;
                r.direction = 0;
                float[] footWorld = planner.footWorld[i];
                Frames.levelToWorld(planner.getPose(), r.ground[0], r.ground[1], r.ground[2], footWorld);
                footWorld[2] = 0;
                planner.phase[i] = GaitPlanner.Phase.STANCE;
            }
        }
    }

    private boolean hasOffset(int i) {
        return raises[i].offset[0] != 0 || raises[i].offset[1] != 0 || raises[i].offset[2] != 0;
    }

    /**
     * Dance: turn the joints of raised leg i from the raised pose (rad: coxa counter-clockwise, femur down, tibia
     * bent more) - followed at raisedOffsetSpeed, within the servo travel, only while standing on four legs
     */
    void setOffset(int i, float coxa, float femur, float tibia) {
        raises[i].offsetWanted[0] = coxa;
        raises[i].offsetWanted[1] = femur;
        raises[i].offsetWanted[2] = tibia;
    }

    /** The raised pose of leg i (planner joint angles), within the servo limits */
    private void pose(int i, JointAngles out) {
        LegMount mount = legs[i];
        float side = mount.x < 0 ? -1 : 1;   // turning towards the front: clockwise on the left, seen from above
        JointLimits l = limits[i];
        float[] offset = raises[i].offset;
        out.set(l.clamp(0, mount.coxaCenter + side * config.raisedCoxaTurn + offset[0], Reach.SERVO_MARGIN),
                l.clamp(1, -config.raisedFemur + offset[1], Reach.SERVO_MARGIN),
                l.clamp(2, config.raisedTibia + offset[2], Reach.SERVO_MARGIN));
    }

    /**
     * Leg i held up in the raised pose (no dance offset, the body level): its foot in the body frame - into out
     * (NeutralPoints centres the four legs stance under the centre of mass with these legs up)
     */
    void heldFoot(int i, float[] out) {
        LegMount mount = legs[i];
        float side = mount.x < 0 ? -1 : 1;
        JointLimits l = limits[i];
        heldPose.set(l.clamp(0, mount.coxaCenter + side * config.raisedCoxaTurn, Reach.SERVO_MARGIN),
                l.clamp(1, -config.raisedFemur, Reach.SERVO_MARGIN),
                l.clamp(2, config.raisedTibia, Reach.SERVO_MARGIN));
        kinematics.forward(heldPose, heldLeg);
        Frames.legToBody(mount, heldLeg[0], heldLeg[1], heldLeg[2], out);
    }

    /** RAISED leg i: its foot in its real frame (footLeg) and in the level body frame (footBody) */
    void foot(int i, float[] footBody, float[] footLeg) {
        Raise r = raises[i];
        Reach reach = planner.reach;
        float p = r.progress;
        if (p < LIFT_SHARE) {
            float t = p / LIFT_SHARE;
            float s = t * t * (3 - 2 * t);
            for (int k = 0; k < 3; k++) {
                footBody[k] = r.ground[k] + (r.lifted[k] - r.ground[k]) * s;
            }
            Frames.bodyToLeg(legs[i], footBody[0], footBody[1], footBody[2], footLeg);
            reach.levelLegToLeg(i, footLeg[0], footLeg[1], footLeg[2], footLeg, planner.poseTilt);
            return;
        }
        float t = (p - LIFT_SHARE) / (1 - LIFT_SHARE);
        float s = t * t * (3 - 2 * t);
        pose(i, raisedPose);
        angles.set(r.from[0] + (raisedPose.coxa - r.from[0]) * s,
                r.from[1] + (raisedPose.femur - r.from[1]) * s,
                r.from[2] + (raisedPose.tibia - r.from[2]) * s);
        kinematics.forward(angles, footLeg);
        reach.legToLevelLeg(i, footLeg[0], footLeg[1], footLeg[2], point, planner.poseTilt);
        Frames.legToBody(legs[i], point[0], point[1], point[2], footBody);
    }
}
