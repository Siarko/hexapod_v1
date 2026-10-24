#include "reach.h"
#include "gaitProfile.h"
#include "frames.h"

namespace Gait {

    constexpr float Reach::SERVO_MARGIN;
    /** range: the grid along a ray, mm (multiples of 0.5 are exact floats) */
    static const float GRID = 0.5f;
    /** range: coarse scan step when looking for a reachable sample, samples (4 mm) */
    static const int COARSE_STEP = 8;

    Reach::Reach(const LegKinematics& kinematics, const LegMount* legs, const JointLimits* limits, const GaitConfig& config,
                 LegClearance& clearance)
        : kinematics(kinematics), legs(legs), limits(limits), config(config), clearance(clearance){
        for(int i = 0; i < RobotGeometry::LEG_COUNT; i++){
            hint[i] = -1;
        }
    }

    bool Reach::inBody(int i, float x, float y, float z, const Tilt& t){
        Frames::bodyToLeg(legs[i], x, y, z, point);
        return inLeg(i, point[0], point[1], point[2], t);
    }

    bool Reach::inLeg(int i, float x, float y, float z, const Tilt& t){
        if(!t.level){
            levelLegToLeg(i, x, y, z, tilted, t);
            return inRealLeg(i, tilted[0], tilted[1], tilted[2]);
        }
        return inRealLeg(i, x, y, z);
    }

    bool Reach::inRealLeg(int i, float x, float y, float z){
        GAIT_PROFILE_SCOPE(REACH);
        return x * x + y * y >= config.minFootRadius * config.minFootRadius
            && kinematics.isReachable(limits[i], x, y, z, angles, SERVO_MARGIN)
            && angles.tibia > SERVO_MARGIN;
    }

    bool Reach::range(int i, float bodyHeight, float c, float s, float& first, float& last, const Tilt& t){
        float z = -bodyHeight;
        const int samples = (int)(RobotGeometry::MAX_LEG_LENGTH / GRID) + 1;
        first = -1;
        last = -1;
        int inside = -1;
        int start = hint[i];
        if(start >= 0 && start < samples && isAtSample(i, start, c, s, z, t)){
            inside = start;
        }
        for(int k = 0; inside < 0 && k < samples; k += COARSE_STEP){
            if(isAtSample(i, k, c, s, z, t)){
                inside = k;
            }
        }
        for(int k = 0; inside < 0 && k < samples; k++){
            if(isAtSample(i, k, c, s, z, t)){
                inside = k;
            }
        }
        if(inside < 0){
            return false;
        }
        int lowest = edge(i, inside, -1, samples, c, s, z, t);
        int highest = edge(i, inside, 1, samples, c, s, z, t);
        hint[i] = (lowest + highest) / 2;
        first = lowest * GRID;
        last = highest * GRID;
        return true;
    }

    /** The last reachable sample from the reachable sample `inside` in `direction` (-1 / 1) */
    int Reach::edge(int i, int inside, int direction, int samples, float c, float s, float z, const Tilt& t){
        // reachable at `in`, not at `out` (or out of the grid)
        int in = inside, out = inside;
        for(int step = 1; ; step *= 2){
            out = in + direction * step;
            if(out < 0 || out >= samples){
                out = direction < 0 ? -1 : samples;
                break;
            }
            if(!isAtSample(i, out, c, s, z, t)){
                break;
            }
            in = out;
        }
        while(out - in > 1 || in - out > 1){
            int mid = (in + out) / 2;
            if(isAtSample(i, mid, c, s, z, t)){
                in = mid;
            }else{
                out = mid;
            }
        }
        return in;
    }

    bool Reach::isAtSample(int i, int k, float c, float s, float z, const Tilt& t){
        float d = k * GRID;
        return inLeg(i, d * c, d * s, z, t);
    }

    float Reach::legDistance(int i, const float* a, int j, const float* b, const Tilt& t){
        return legDistance(i, a[0], a[1], a[2], j, b[0], b[1], b[2], t);
    }

    float Reach::legDistance(int i, float x, float y, float z, int j, float xj, float yj, float zj, const Tilt& t){
        GAIT_PROFILE_SCOPE(LEG_DISTANCE);
        if(t.level){
            return clearance.distance(legs[i], x, y, z, legs[j], xj, yj, zj);
        }
        // the legs hit each other in the body frame
        Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, x, y, z, tilted);
        Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, xj, yj, zj, tiltedJ);
        return clearance.distance(legs[i], tilted[0], tilted[1], tilted[2], legs[j], tiltedJ[0], tiltedJ[1], tiltedJ[2]);
    }

    void Reach::levelLegToLeg(int i, float x, float y, float z, float* out, const Tilt& t) const {
        if(t.level){
            out[0] = x;
            out[1] = y;
            out[2] = z;
            return;
        }
        Frames::legToBody(legs[i], x, y, z, out);
        Frames::levelToBody(t.cr, t.sr, t.cp, t.sp, out[0], out[1], out[2], out);
        Frames::bodyToLeg(legs[i], out[0], out[1], out[2], out);
    }

    void Reach::legToLevelLeg(int i, float x, float y, float z, float* out, const Tilt& t) const {
        if(t.level){
            out[0] = x;
            out[1] = y;
            out[2] = z;
            return;
        }
        Frames::legToBody(legs[i], x, y, z, out);
        Frames::bodyToLevel(t.cr, t.sr, t.cp, t.sp, out[0], out[1], out[2], out);
        Frames::bodyToLeg(legs[i], out[0], out[1], out[2], out);
    }
}
