#include "neutralPoints.h"
#include "gaitProfile.h"
#include "gaitPlanner.h"
#include "frames.h"

namespace Gait {

    /**
     * Loaded transition footholds: the middle of the reach common to the stage's start and end height, but
     * not further out than this, mm (less torque when the body is low), and this far from the inner edge, mm
     */
    static const float TRANSITION_RADIUS = 115;
    static const float TRANSITION_MARGIN = 8;   // more than settleTolerance: a foot left within it stays reachable
    /** Walking: the points follow the body height, found again when it changes by this, mm */
    static const float SAME_HEIGHT = 0.5f;

    NeutralPoints::NeutralPoints(GaitPlanner& planner, const GaitConfig& config, const LegMount* legs, int legCount,
                                 int raiseMask)
        : planner(planner), config(config), legs(legs), legCount(legCount), raiseMask(raiseMask){
        for(int i = 0; i < RobotGeometry::LEG_COUNT; i++){
            points[i][0] = points[i][1] = points[i][2] = 0;
        }
    }

    void NeutralPoints::point(int i, float* out){
        const BodyPose& pose = planner.getPose();
        // the dance's height bob does not move them (the feet would step to its beat)
        float height = isnan(wanted.height) ? pose.z - planner.getHeightBob() : wanted.height;
        updateStandUp();
        if(isStale(height, pose.roll, pose.pitch)){
            // on failure (Java: exception) keep the old points, don't retry before the spec changes again
            error = !update(height, false);
            cached = wanted;
            cachedHeight = height;
            cachedRoll = pose.roll;
            cachedPitch = pose.pitch;
        }
        out[0] = points[i][0];
        out[1] = points[i][1];
        out[2] = -pose.z;
    }

    bool NeutralPoints::prepareWalking(float bodyHeight){
        Spec saved = wanted;
        walking();
        setQuad(false);
        updateStandUp();
        if(isStale(bodyHeight, 0, 0) && !update(bodyHeight, true)){
            wanted = saved;
            return false;
        }
        error = false;
        return true;
    }

    bool NeutralPoints::recompute(){
        updateStandUp();
        return update(wanted.height, false);
    }

    void NeutralPoints::updateStandUp(){
        wanted.standUpTo = wanted.transition && planner.getPosture() == GaitPlanner::STANDING_UP ? planner.postures.standHeight : NAN;
    }

    /**
     * The cached points are not for the wanted spec at that body height and tilt: walking, the height changed by
     * SAME_HEIGHT; the tilt moves the floor closer to some legs, further from others
     */
    bool NeutralPoints::isStale(float height, float roll, float pitch) const {
        return isnan(cachedHeight) || !wanted.same(cached)
               || (isnan(wanted.height) && fabsf(cachedHeight - height) > SAME_HEIGHT)
               || !(fabsf(cachedRoll - roll) < GaitPlanner::SAME_TILT && fabsf(cachedPitch - pitch) < GaitPlanner::SAME_TILT);
    }

    bool NeutralPoints::update(float height, bool level){
        GAIT_PROFILE_SCOPE(NEUTRAL_POINTS);
        float computed[RobotGeometry::LEG_COUNT][3];
        // for that tilt, also when called for a candidate pose (isFeasible)
        const Tilt& tilt = level ? planner.levelTilt : planner.poseTilt;
        bool found = true;
        for(int k = 0; found && k < legCount; k++){
            found = compute(k, height, tilt, computed[k]);
        }
        if(found && wanted.quad){
            centreQuadruped(height, tilt, computed);
        }
        if(!found){
            return false;
        }
        for(int k = 0; k < legCount; k++){
            points[k][0] = computed[k][0];
            points[k][1] = computed[k][1];
            points[k][2] = computed[k][2];
        }
        cached = wanted;
        cachedHeight = height;
        cachedRoll = tilt.roll;
        cachedPitch = tilt.pitch;
        return true;
    }

    /**
     * Neutral point of leg i (body frame, on the ground) for the body height, in the coxa direction blend
     * (0 = straight out sideways, 1 = coxa centre): the middle of the reach; for a loaded transition stage the
     * middle of the reach common to both stage heights, at most TRANSITION_RADIUS out
     */
    bool NeutralPoints::compute(int i, float bodyHeight, const Tilt& tilt, float* out){
        const LegMount& mount = legs[i];
        float z = -bodyHeight;
        float heading = wanted.blend * mount.coxaCenter;
        if(wanted.quad && staysDown(i)){
            // towards the front: clockwise on the left, seen from above
            heading += (mount.x < 0 ? -1 : 1) * (mount.y < 0 ? config.quadRearTurn : config.quadMiddleTurn);
        }
        float c = (float)GaitMath::cos(heading);
        float s = (float)GaitMath::sin(heading);
        float first, last;
        if(!planner.reach.range(i, bodyHeight, c, s, first, last, tilt)){
            // tilted, the floor along this ray may be out of the leg's reach: the level body's point
            if(!planner.reach.range(i, bodyHeight, c, s, first, last, planner.levelTilt)){
                return false;
            }
        }
        float d = (first + last) / 2;
        if(wanted.transition){
            float first2, last2;
            if(!isnan(wanted.from) && planner.reach.range(i, wanted.from, c, s, first2, last2, tilt)
                    && GaitMath::maxf(first, first2) <= GaitMath::minf(last, last2)){
                first = GaitMath::maxf(first, first2);
                last = GaitMath::minf(last, last2);
            }
            d = (first + last) / 2;
            float closer = GaitMath::maxf(first + TRANSITION_MARGIN, TRANSITION_RADIUS);
            d = GaitMath::minf(d, GaitMath::minf(closer, last));
            // standing up: straight to the walking neutral point of the final height if it is fine for this
            // stage too - then no correcting step at the end
            float walkFirst, walkLast;
            if(!isnan(wanted.standUpTo) && planner.reach.range(i, wanted.standUpTo, c, s, walkFirst, walkLast, tilt)){
                float walking = (walkFirst + walkLast) / 2;
                if(walking >= first + TRANSITION_MARGIN && walking <= last - TRANSITION_MARGIN){
                    d = walking;
                }
            }
        }
        Frames::legToBody(mount, d * c, d * s, z, out);
        return true;
    }

    /**
     * Quadruped neutral points: the four legs' points move together so that their centre is under the centre of
     * mass (the body origin) - as far as all stay reachable. Lifting any of the four then needs the same, small
     * body shift (their triangles' long edges cross the middle). The raised legs keep their own points (put down
     * there).
     */
    void NeutralPoints::centreQuadruped(float bodyHeight, const Tilt& tilt, float (*computed)[3]){
        float cx = 0, cy = 0;
        int n = 0;
        for(int k = 0; k < legCount; k++){
            if(staysDown(k)){
                cx += computed[k][0];
                cy += computed[k][1];
                n++;
            }
        }
        cx /= n;
        cy /= n;
        // the stance's centre under the centre of mass (GaitPlanner::updateComOffset's model): with the legs' share s,
        // the raised feet's sum R and the four stance feet centred at t, the centre of mass is s/2 (R + 4 t) = t
        if(config.legMassShare > 0){
            float rx = 0, ry = 0;
            for(int k = 0; k < legCount; k++){
                if(!staysDown(k)){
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
        }else{
            quadComX = quadComY = 0;
        }
        float lo = 0, hi = 1;
        if(isQuadrupedShiftReachable(bodyHeight, computed, cx, cy, tilt)){
            lo = 1;
        }else{
            for(int k = 0; k < GaitPlanner::SEARCH_ITERATIONS; k++){
                float mid = (lo + hi) / 2;
                if(isQuadrupedShiftReachable(bodyHeight, computed, cx * mid, cy * mid, tilt)){
                    lo = mid;
                }else{
                    hi = mid;
                }
            }
        }
        for(int k = 0; k < legCount; k++){
            if(staysDown(k)){
                computed[k][0] -= cx * lo;
                computed[k][1] -= cy * lo;
            }
        }
    }

    bool NeutralPoints::isQuadrupedShiftReachable(float bodyHeight, float (*computed)[3], float dx, float dy, const Tilt& tilt){
        for(int k = 0; k < legCount; k++){
            if(staysDown(k)
                    && !planner.reach.isStanceFoot(k, computed[k][0] - dx, computed[k][1] - dy, -bodyHeight, tilt)){
                return false;
            }
        }
        return true;
    }
}
