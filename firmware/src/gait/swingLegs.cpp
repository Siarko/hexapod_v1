#include "swingLegs.h"
#include "gaitProfile.h"
#include "gaitPlanner.h"
#include "frames.h"

namespace Gait {

    /** chooseFoothold: shorter steps by this fraction of the reach until one is clear of the neighbours */
    static const float FRACTION_STEP = 0.2f;
    /** A swing leg held this many ticks by a neighbour in its way picks a new foothold */
    static const int HOLD_REPLAN_TICKS = 3;
    /** A swing replanned this many times since its lift puts the foot straight down (putDown) - see SwingLegs.java */
    static const int MAX_REPLANS = 3;
    /** Lift over a swing: t (1 - t) (2 - t) scaled to a peak of 1 - up faster after lift-off, highest at 42 % */
    static const float LIFT_SHAPE = 2.5980762f;
    /** Peak / average speed of the swing's horizontal move (smoothstep) */
    static const float MOVE_PEAK = 1.5f;
    /** Peak / average speed of the lift right after lift-off: d/dt of LIFT_SHAPE t (1 - t) (2 - t) at 0 */
    static const float LIFT_PEAK = 2 * LIFT_SHAPE;


    SwingLegs::SwingLegs(GaitPlanner& planner, const GaitConfig& config, const LegKinematics& kinematics,
                         const LegMount* legs, int legCount)
        : planner(planner), config(config), kinematics(kinematics), legs(legs), legCount(legCount){
        for(int i = 0; i < RobotGeometry::LEG_COUNT; i++){
            Swing& w = swings[i];
            w.progress = 0;
            w.lift = 0;
            w.time = config.swingDuration;
            w.heldTicks = 0;
            w.replans = 0;
            w.rest = 0;
            w.minTime = config.swingDuration;
            w.lastWalkTime = 0;
            w.liftBehind = 0;
            w.down = false;
            for(int k = 0; k < 3; k++){
                w.start[k] = w.target[k] = 0;
            }
        }
    }

    void SwingLegs::advance(float dt){
        GAIT_PROFILE_SCOPE(SWING_ADVANCE);
        float ground = -planner.pose.z;
        for(int i = 0; i < legCount; i++){
            if(planner.phase[i] != GaitPlanner::SWING){
                continue;
            }
            float previous = swings[i].progress;
            swings[i].progress += dt / swings[i].time;
            // A neighbour may have moved into the path (the command changed since lift-off):
            // wait in the air rather than hit it
            position(i, nextSwing);
            if(!swings[i].down && wouldGetCloser(i, nextSwing)){
                swings[i].progress = previous;
                if(++swings[i].heldTicks >= HOLD_REPLAN_TICKS){
                    replan(i);
                }
                continue;
            }
            swings[i].heldTicks = 0;
            if(swings[i].progress >= 1){
                swings[i].rest = swings[i].down ? PUT_DOWN_REST : 0;
                Frames::levelToWorld(planner.pose, swings[i].target[0], swings[i].target[1], ground, planner.footWorld[i]);
                planner.footWorld[i][2] = 0;
                planner.phase[i] = GaitPlanner::STANCE;
            }
        }
    }

    /**
     * The neighbour in the way is on the ground and the body won't push it closer, so waiting would
     * never end - start a new swing from where the foot is now, to a foothold clear of the neighbours
     */
    void SwingLegs::replan(int i){
        GAIT_PROFILE_SCOPE(SWING_REPLAN);
        // not predicting the neighbours: they are stuck too (the body waits for this leg to land)
        if(++swings[i].replans > MAX_REPLANS || !chooseFoothold(i, nextSwing, false)){
            putDown(i);
            return;
        }
        swings[i].down = false;
        startHere(i);
        GaitMath::copy3(nextSwing, swings[i].target);
        swings[i].progress = 0;
        swings[i].time = timeFor(i, swings[i].minTime);
        swings[i].heldTicks = 0;
    }

    /**
     * No clear foothold for a held swing: the foot goes straight down where it is - seen from above it does
     * not move, so it gets no closer to the neighbour. Otherwise the leg could hang in the air for good.
     */
    void SwingLegs::putDown(int i){
        if(!planner.reach.inBody(i, planner.footBody[i][0], planner.footBody[i][1], -planner.pose.z, planner.poseTilt)){
            return;
        }
        startHere(i);
        swings[i].target[0] = planner.footBody[i][0];
        swings[i].target[1] = planner.footBody[i][1];
        swings[i].target[2] = -planner.pose.z;
        swings[i].lift = 0;
        swings[i].progress = 0;
        swings[i].time = timeFor(i, swings[i].minTime);
        swings[i].heldTicks = 0;
        swings[i].down = true;
    }

    bool SwingLegs::wouldGetCloser(int i, const float* next){
        GAIT_PROFILE_SCOPE(WOULD_GET_CLOSER);
        for(int k = -1; k <= 1; k += 2){
            int j = planner.neighbour(i, k);
            float after = planner.reach.legDistance(i, next, j, planner.footBody[j], planner.poseTilt);
            if(after < config.legClearance && after < planner.reach.legDistance(i, planner.footBody[i], j, planner.footBody[j], planner.poseTilt) - GaitPlanner::EPSILON){
                return true;
            }
        }
        return false;
    }

    /**
     * Swing foot position in the body frame, interpolated in the leg's polar coordinates (an arc around
     * the coxa never cuts through the unreachable hole next to it). Smooth start/stop, lift highest at 42 % (LIFT_SHAPE),
     * lowered where the servos don't allow the full lift; joint space fallback close to the body.
     */
    void SwingLegs::position(int i, float* out){
        GAIT_PROFILE_SCOPE(SWING_POSITION);
        float t = GaitMath::minf(1, swings[i].progress);
        float s = t * t * (3 - 2 * t);
        const LegMount& mount = legs[i];
        float ground = -planner.pose.z - mount.z;

        Frames::bodyToLeg(mount, swings[i].start[0], swings[i].start[1], swings[i].start[2], point);
        float startAngle = (float)GaitMath::atan2(point[1], point[0]);
        float startRadius = (float)GaitMath::sqrt(point[0] * point[0] + point[1] * point[1]);
        float startZ = point[2];
        Frames::bodyToLeg(mount, swings[i].target[0], swings[i].target[1], swings[i].target[2], point);
        float targetAngle = (float)GaitMath::atan2(point[1], point[0]);
        float targetRadius = (float)GaitMath::sqrt(point[0] * point[0] + point[1] * point[1]);

        float angle = startAngle + (targetAngle - startAngle) * s;
        float radius = startRadius + (targetRadius - startRadius) * s;
        float x = radius * (float)GaitMath::cos(angle);
        float y = radius * (float)GaitMath::sin(angle);
        float base = startZ + (ground - startZ) * s;

        float lift = swings[i].lift * LIFT_SHAPE * t * (1 - t) * (2 - t);
        if(lift > 0 && !planner.reach.inLeg(i, x, y, base + lift, planner.poseTilt)){
            float lo = 0, hi = lift;
            for(int k = 0; k < GaitPlanner::SEARCH_ITERATIONS; k++){
                float mid = (lo + hi) / 2;
                if(planner.reach.inLeg(i, x, y, base + mid, planner.poseTilt)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
            lift = lo;
        }
        if(!planner.reach.inLeg(i, x, y, base + lift, planner.poseTilt)){
            // Servo limits are a box in joint space, so interpolating joint angles always stays
            // within them - follow that path, as close to the desired point as reachable.
            desired[0] = x;
            desired[1] = y;
            desired[2] = base + lift;
            jointSpacePosition(i, s, point);
            float lo = 0, hi = 1;
            for(int k = 0; k < GaitPlanner::SEARCH_ITERATIONS; k++){
                float mid = (lo + hi) / 2;
                if(planner.reach.inLeg(i,
                        point[0] + (desired[0] - point[0]) * mid,
                        point[1] + (desired[1] - point[1]) * mid,
                        point[2] + (desired[2] - point[2]) * mid, planner.poseTilt)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
            x = point[0] + (desired[0] - point[0]) * lo;
            y = point[1] + (desired[1] - point[1]) * lo;
            float z = point[2] + (desired[2] - point[2]) * lo;
            Frames::legToBody(mount, x, y, z, out);
            return;
        }
        Frames::legToBody(mount, x, y, base + lift, out);
    }

    /** Foot position (level leg frame) after interpolating joint angles from the lift-off point to the landing point */
    void SwingLegs::jointSpacePosition(int i, float s, float* out){
        const LegMount& mount = legs[i];
        Frames::bodyToLeg(mount, swings[i].start[0], swings[i].start[1], swings[i].start[2], out);
        planner.reach.levelLegToLeg(i, out[0], out[1], out[2], out, planner.poseTilt);
        kinematics.inverse(out[0], out[1], out[2], startAngles);
        Frames::bodyToLeg(mount, swings[i].target[0], swings[i].target[1], -planner.pose.z, out);
        planner.reach.levelLegToLeg(i, out[0], out[1], out[2], out, planner.poseTilt);
        kinematics.inverse(out[0], out[1], out[2], targetAngles);
        angles.set(
            startAngles.coxa + (targetAngles.coxa - startAngles.coxa) * s,
            startAngles.femur + (targetAngles.femur - startAngles.femur) * s,
            startAngles.tibia + (targetAngles.tibia - startAngles.tibia) * s);
        kinematics.forward(angles, out);
        planner.reach.legToLevelLeg(i, out[0], out[1], out[2], out, planner.poseTilt);
    }

    void SwingLegs::rememberLiftOffset(int i){
        swings[i].liftBehind = behindNeutral(i);
    }

    float SwingLegs::behindNeutral(int i){
        planner.neutralPoint(i, point2);
        float ux = planner.footVelocityX(point2[0], point2[1]);
        float uy = planner.footVelocityY(point2[0], point2[1]);
        float speed = (float)GaitMath::sqrt(ux * ux + uy * uy);
        return speed < GaitPlanner::EPSILON ? 0
                : ((planner.footBody[i][0] - point2[0]) * ux + (planner.footBody[i][1] - point2[1]) * uy) / speed;
    }

    /** Swing i starts where its foot is now */
    void SwingLegs::startHere(int i){
        GaitMath::copy3(planner.footBody[i], swings[i].start);
    }

    /** Leg i into the air towards swings[i].target */
    void SwingLegs::start(int i, float duration, float height){
        swings[i].down = false;
        startHere(i);
        swings[i].progress = 0;
        swings[i].lift = height;
        swings[i].minTime = duration;
        swings[i].time = timeFor(i, duration);
        swings[i].heldTicks = 0;
        swings[i].replans = 0;
        planner.phase[i] = GaitPlanner::SWING;
    }

    /**
     * How long the swing of leg i must take so that no joint turns faster than maxJointSpeed, at least
     * minTime: the joint moves of the whole step and of the lift alone, times the peak / average speed of
     * their profiles (lift fastest right after lift-off, the move in the middle) - 3 IK calls
     */
    float SwingLegs::timeFor(int i, float minTime){
        return stepTimeFor(i, swings[i].start, swings[i].target, swings[i].lift, minTime);
    }

    /**
     * How long a step of leg i from `from` (body frame) to `to` (on the floor: its z is not used) lifted `lift` must take so that
     * no joint turns faster than maxJointSpeed, at least minTime - see timeFor
     */
    float SwingLegs::stepTimeFor(int i, const float* from, const float* to, float lift, float minTime){
        if(config.maxJointSpeed <= 0){
            return minTime;
        }
        const LegMount& mount = legs[i];
        Frames::bodyToLeg(mount, from[0], from[1], from[2], point);
        planner.reach.levelLegToLeg(i, point[0], point[1], point[2], point2, planner.poseTilt);
        if(!kinematics.inverse(point2[0], point2[1], point2[2], fromAngles)){
            return minTime;
        }
        float needed = 0;
        Frames::bodyToLeg(mount, to[0], to[1], -planner.pose.z, point2);
        planner.reach.levelLegToLeg(i, point2[0], point2[1], point2[2], point2, planner.poseTilt);
        if(kinematics.inverse(point2[0], point2[1], point2[2], toAngles)){
            needed = MOVE_PEAK * largestJointChange(fromAngles, toAngles);
        }
        if(lift > 0){
            planner.reach.levelLegToLeg(i, point[0], point[1], point[2] + lift, point2, planner.poseTilt);
            if(kinematics.inverse(point2[0], point2[1], point2[2], toAngles)){
                needed = GaitMath::maxf(needed, LIFT_PEAK * largestJointChange(fromAngles, toAngles));
            }
        }
        return GaitMath::maxf(minTime, needed / config.maxJointSpeed);
    }

    float SwingLegs::largestJointChange(const JointAngles& a, const JointAngles& b){
        return GaitMath::maxf(fabsf(b.coxa - a.coxa), GaitMath::maxf(fabsf(b.femur - a.femur), fabsf(b.tibia - a.tibia)));
    }

    /**
     * New foothold (body frame): from the neutral point, against the direction the foot will travel
     * during stance, most of the way to the edge of reach - so the next stance is as long as possible.
     */
    bool SwingLegs::chooseFoothold(int i, float* out, bool predict){
        GAIT_PROFILE_SCOPE(CHOOSE_FOOTHOLD);
        planner.neutralPoint(i, point2);
        float ux = planner.footVelocityX(point2[0], point2[1]);
        float uy = planner.footVelocityY(point2[0], point2[1]);
        float speed = (float)GaitMath::sqrt(ux * ux + uy * uy);
        if(speed < GaitPlanner::EPSILON){
            GaitMath::copy3(point2, out);
            return true;
        }
        float dx = -ux / speed, dy = -uy / speed;
        // as far ahead as the foot was behind at lift-off (stroke centring), within the limits
        float offset = GaitMath::maxf(config.maxStepOffset, GaitMath::minf(swings[i].liftBehind, config.maxCenteredStepOffset));
        float reach = GaitMath::minf(planner.reachAlongRay(i, point2[0], point2[1], point2[2], dx, dy),
                                     offset / config.footholdFraction);
        // Shorter and shorter steps until the foothold is clear of the neighbours
        for(float fraction = config.footholdFraction; fraction >= 0 && reach >= 0; fraction -= FRACTION_STEP){
            out[0] = point2[0] + dx * reach * GaitMath::maxf(0, fraction);
            out[1] = point2[1] + dy * reach * GaitMath::maxf(0, fraction);
            out[2] = point2[2];
            if(isFootholdClear(i, out, predict)){
                return true;
            }
        }
        return false;
    }

    /**
     * Foothold must be allowed now, clear of where the neighbours will be when it lands, and the
     * middle of the swing must be clear of the neighbours now
     */
    bool SwingLegs::isFootholdClear(int i, const float* target, bool predict){
        GAIT_PROFILE_SCOPE(FOOTHOLD_CLEAR);
        if(!planner.isFootAllowed(i, target[0], target[1], target[2])){
            return false;
        }
        // middle of the swing - an arc around the coxa, see position
        const LegMount& mount = legs[i];
        Frames::bodyToLeg(mount, planner.footBody[i][0], planner.footBody[i][1], planner.footBody[i][2], point);
        float a0 = (float)GaitMath::atan2(point[1], point[0]);
        float r0 = (float)GaitMath::sqrt(point[0] * point[0] + point[1] * point[1]);
        float z0 = point[2];
        Frames::bodyToLeg(mount, target[0], target[1], target[2], point);
        float a1 = (float)GaitMath::atan2(point[1], point[0]);
        float r1 = (float)GaitMath::sqrt(point[0] * point[0] + point[1] * point[1]);
        float am = (a0 + a1) / 2, rm = (r0 + r1) / 2;
        Frames::legToBody(mount, rm * (float)GaitMath::cos(am), rm * (float)GaitMath::sin(am), (z0 + point[2]) / 2, point);
        float mx = point[0], my = point[1], mz = point[2];
        for(int k = -1; k <= 1; k += 2){
            int j = planner.neighbour(i, k);
            if(!planner.isClearOf(i, mx, my, mz, j, planner.footBody[j])){
                return false;
            }
            if(!predict){
                continue;
            }
            const float* f = planner.footBody[j];
            point[0] = f[0] + planner.footVelocityX(f[0], f[1]) * config.swingDuration;
            point[1] = f[1] + planner.footVelocityY(f[0], f[1]) * config.swingDuration;
            point[2] = f[2];
            if(planner.reach.legDistance(i, target[0], target[1], target[2], j, point[0], point[1], point[2], planner.poseTilt) < config.legClearance){
                return false;
            }
        }
        return true;
    }
}
