#include "governor.h"
#include "gaitProfile.h"
#include "gaitPlanner.h"

namespace Gait {

    /** mm: a turn counts as this much speed per rad/s */
    static const float YAW_RADIUS = 100;
    /** cos 3 deg */
    static const float SAME_DIRECTION = 0.9986f;
    /** The limit is found again when the body height changes by this (mm), at most every PERIOD ticks */
    static const float SAME_HEIGHT = 2;
    static const int PERIOD = 5;

    float Governor::scale(float vx, float vy, float yawRate){
        GAIT_PROFILE_SCOPE(GOVERNOR);
        float yaw = yawRate * YAW_RADIUS;
        float norm = (float)GaitMath::sqrt(vx * vx + vy * vy + yaw * yaw);
        if(config.governorK <= 0 || norm < GaitPlanner::EPSILON){
            return 1;
        }
        const BodyPose& pose = planner.getPose();
        float dx = vx / norm, dy = vy / norm, dz = yaw / norm;
        bool same = !isnan(cachedLimit) && dx * dir[0] + dy * dir[1] + dz * dir[2] > SAME_DIRECTION
                && fabsf(pose.z - height) < SAME_HEIGHT && config.stepHeight == stepHeight
                && fabsf(pose.roll - roll) < GaitPlanner::SAME_TILT && fabsf(pose.pitch - pitch) < GaitPlanner::SAME_TILT;
        if(!same && leg < 0 && (isnan(cachedLimit) || ++ticks >= PERIOD)){
            // a new limit, one leg per tick (all at once took ~10 ms on the ESP32: ticks over 20 ms)
            ticks = 0;
            leg = 0;
            partial = INFINITY;
            next[0] = dx;
            next[1] = dy;
            next[2] = dz;
            nextHeight = pose.z;
            nextRoll = pose.roll;
            nextPitch = pose.pitch;
        }
        if(leg >= 0){
            if(planner.getPhase(leg) != GaitPlanner::RAISED){
                partial = GaitMath::minf(partial, legLimit(leg, next[0], next[1], next[2] / YAW_RADIUS));
            }
            if(++leg >= planner.getLegCount()){
                leg = -1;
                dir[0] = next[0];
                dir[1] = next[1];
                dir[2] = next[2];
                height = nextHeight;
                roll = nextRoll;
                pitch = nextPitch;
                stepHeight = config.stepHeight;
                cachedLimit = partial;
            }
        }
        // until the first limit is found: none (the body is still accelerating then)
        return !isnan(cachedLimit) && norm > cachedLimit ? cachedLimit / norm : 1;
    }

    float Governor::legLimit(int i, float vx, float vy, float yawRate){
        GAIT_PROFILE_SCOPE(GOVERNOR_LEG);
        float maxAhead = config.maxCenteredStepOffset > config.maxStepOffset ? config.maxCenteredStepOffset : config.maxStepOffset;
        planner.neutralPoint(i, from);
        float ux = -(vx - yawRate * from[1]);
        float uy = -(vy + yawRate * from[0]);
        float speed = (float)GaitMath::sqrt(ux * ux + uy * uy);
        if(speed < GaitPlanner::EPSILON){
            return INFINITY;
        }
        float tx = ux / speed, ty = uy / speed;
        float x = from[0], y = from[1], z = from[2];
        float behind = GaitMath::minf(planner.reachAlongRay(i, x, y, z, tx, ty, false), config.comfortRadius);
        float ahead = GaitMath::minf(planner.reachAlongRay(i, x, y, z, -tx, -ty, false) * config.footholdFraction, maxAhead);
        if(behind < 0 || ahead < 0){
            return INFINITY;
        }
        to[0] = x - tx * ahead;
        to[1] = y - ty * ahead;
        from[0] = x + tx * behind;
        from[1] = y + ty * behind;
        float swing = planner.swingLegs.stepTimeFor(i, from, to, config.stepHeight, config.swingDuration);
        return (ahead + behind) / (config.governorK * swing * speed);
    }
}
