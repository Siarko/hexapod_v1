#include "raisedLegs.h"
#include "gaitProfile.h"
#include "gaitPlanner.h"
#include "frames.h"

namespace Gait {

    /** Raising a leg: this share of the way lifts the foot straight up, the rest turns the joints to the raised pose */
    static const float LIFT_SHARE = 0.25f;


    RaisedLegs::RaisedLegs(GaitPlanner& planner, const GaitConfig& config, const LegKinematics& kinematics,
                           const LegMount* legs, const JointLimits* limits, int legCount, int raiseMask)
        : planner(planner), config(config), kinematics(kinematics), legs(legs), limits(limits), legCount(legCount),
          raiseMask(raiseMask){}

    void RaisedLegs::reset(){
        for(int i = 0; i < legCount; i++){
            for(int j = 0; j < 3; j++){
                raises[i].offset[j] = raises[i].offsetWanted[j] = 0;
            }
        }
    }

    bool RaisedLegs::isMoving(int i) const {
        return planner.phase[i] == GaitPlanner::RAISED && raises[i].direction != 0;
    }

    bool RaisedLegs::raiseNext(){
        for(int i = 0; i < legCount; i++){
            if((raiseMask & (1 << i)) == 0){
                continue;
            }
            if(planner.phase[i] == GaitPlanner::RAISED){
                if(raises[i].direction != 0){
                    return false;
                }
                continue;
            }
            if(planner.stability.isStableWithout(i)){
                start(i, planner.footBody[i], 1);
            }else{
                planner.shiftBodyTowardsSupportWithout(i, planner.lastDt);
            }
            return false;
        }
        return true;
    }

    bool RaisedLegs::lowerNext(){
        for(int i = legCount - 1; i >= 0; i--){
            if(planner.phase[i] != GaitPlanner::RAISED){
                continue;
            }
            if(raises[i].direction != 0){
                return false;
            }
            planner.neutralPoint(i, foothold);
            // down from the raised pose itself (the dance's offsets back to none first: the path starts there)
            if(hasOffset(i)){
                return false;
            }
            if(planner.isFootAllowed(i, foothold[0], foothold[1], foothold[2])){
                start(i, foothold, -1);
            }
            return false;
        }
        return true;
    }

    /**
     * Leg i out of the gait: direction 1 raises it from `ground` (its foot, level body frame), -1 lowers it from
     * the raised pose to `ground` (a foothold). The path: straight up / down between `ground` and raiseLift above
     * it (as high as the servos allow), the joints turning between there and the raised pose (stays within the
     * servo limits: both ends are within them).
     */
    void RaisedLegs::start(int i, const float* ground, int direction){
        const BodyPose& pose = planner.getPose();
        Reach& reach = planner.reach;
        float x = ground[0], y = ground[1], z = -pose.z;
        float lift = config.raiseLift;
        if(!reach.inBody(i, x, y, z + lift, planner.poseTilt)){
            float lo = 0, hi = lift;
            for(int k = 0; k < GaitPlanner::SEARCH_ITERATIONS; k++){
                float mid = (lo + hi) / 2;
                if(reach.inBody(i, x, y, z + mid, planner.poseTilt)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
            lift = lo;
        }
        Raise& r = raises[i];
        r.ground[0] = x;
        r.ground[1] = y;
        r.ground[2] = z;
        r.lifted[0] = x;
        r.lifted[1] = y;
        r.lifted[2] = z + lift;
        Frames::bodyToLeg(legs[i], x, y, z + lift, point);
        reach.levelLegToLeg(i, point[0], point[1], point[2], point, planner.poseTilt);
        kinematics.inverse(point[0], point[1], point[2], angles);
        r.from[0] = angles.coxa;
        r.from[1] = angles.femur;
        r.from[2] = angles.tibia;
        r.progress = direction > 0 ? 0 : 1;
        r.direction = direction;
        planner.phase[i] = GaitPlanner::RAISED;
    }

    void RaisedLegs::advance(float dt){
        GAIT_PROFILE_SCOPE(RAISED);
        for(int i = 0; i < legCount; i++){
            Raise& r = raises[i];
            if(planner.phase[i] == GaitPlanner::RAISED && r.direction == 0){
                // held up: the dance's joint offsets, rate limited; back to none outside the four legs stance
                bool dancing = planner.canDance();
                for(int j = 0; j < 3; j++){
                    r.offset[j] = GaitPlanner::approach(r.offset[j], dancing ? r.offsetWanted[j] : 0,
                                                        config.raisedOffsetSpeed * dt);
                }
            }
            if(planner.phase[i] != GaitPlanner::RAISED || r.direction == 0){
                continue;
            }
            r.progress += r.direction * dt / config.raiseDuration;
            if(r.progress >= 1){
                r.progress = 1;
                r.direction = 0;
            }else if(r.progress <= 0){
                r.progress = 0;
                r.direction = 0;
                float* footWorld = planner.footWorld[i];
                Frames::levelToWorld(planner.getPose(), r.ground[0], r.ground[1], r.ground[2], footWorld);
                footWorld[2] = 0;
                planner.phase[i] = GaitPlanner::STANCE;
            }
        }
    }

    bool RaisedLegs::hasOffset(int i) const {
        return raises[i].offset[0] != 0 || raises[i].offset[1] != 0 || raises[i].offset[2] != 0;
    }

    /**
     * The raised pose of leg i (planner joint angles), within its servo limits (Reach::SERVO_MARGIN inside) - with the
     * simulator's limits the same floats as the Java code's fixed SERVO_RANGE model
     */
    void RaisedLegs::pose(int i, JointAngles& out) const {
        const LegMount& mount = legs[i];
        const JointLimits& l = limits[i];
        float side = mount.x < 0 ? -1 : 1;   // turning towards the front: clockwise on the left, seen from above
        float h0 = l.half[0] - Reach::SERVO_MARGIN, h1 = l.half[1] - Reach::SERVO_MARGIN, h2 = l.half[2] - Reach::SERVO_MARGIN;
        const float* offset = raises[i].offset;
        out.set(GaitMath::clampf(mount.coxaCenter + side * config.raisedCoxaTurn + offset[0], l.center[0] - h0, l.center[0] + h0),
                GaitMath::clampf(-config.raisedFemur + offset[1], l.center[1] - h1, l.center[1] + h1),
                GaitMath::clampf(config.raisedTibia + offset[2], l.center[2] - h2, l.center[2] + h2));
    }

    void RaisedLegs::heldFoot(int i, float* out){
        const LegMount& mount = legs[i];
        const JointLimits& l = limits[i];
        float side = mount.x < 0 ? -1 : 1;
        float h0 = l.half[0] - Reach::SERVO_MARGIN, h1 = l.half[1] - Reach::SERVO_MARGIN, h2 = l.half[2] - Reach::SERVO_MARGIN;
        heldPose.set(GaitMath::clampf(mount.coxaCenter + side * config.raisedCoxaTurn, l.center[0] - h0, l.center[0] + h0),
                     GaitMath::clampf(-config.raisedFemur, l.center[1] - h1, l.center[1] + h1),
                     GaitMath::clampf(config.raisedTibia, l.center[2] - h2, l.center[2] + h2));
        kinematics.forward(heldPose, heldLeg);
        Frames::legToBody(mount, heldLeg[0], heldLeg[1], heldLeg[2], out);
    }

    void RaisedLegs::foot(int i, float* footBody, float* footLeg){
        const Raise& r = raises[i];
        Reach& reach = planner.reach;
        float p = r.progress;
        if(p < LIFT_SHARE){
            float t = p / LIFT_SHARE;
            float s = t * t * (3 - 2 * t);
            for(int k = 0; k < 3; k++){
                footBody[k] = r.ground[k] + (r.lifted[k] - r.ground[k]) * s;
            }
            Frames::bodyToLeg(legs[i], footBody[0], footBody[1], footBody[2], footLeg);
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
        Frames::legToBody(legs[i], point[0], point[1], point[2], footBody);
    }
}
