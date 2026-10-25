#ifndef GAIT_LEG_KINEMATICS_H2S_H
#define GAIT_LEG_KINEMATICS_H2S_H

#include "gaitMath.h"
#include <stdint.h>
#include "gaitProfile.h"
#include "robotGeometry.h"

namespace Gait {

#ifdef GAIT_IK_STATS
    /** tools/blackbox_replay.cpp: every IK input (how often the same one comes again) */
    void ikStatsNote(float x, float y, float z);
#endif

    /**
     * Servo travel of one leg in geometric joint angles (leg frame): each joint must stay within
     * center +- half. The simulator model is symmetric (simulatorLimits); on the robot they come from
     * the calibration, see servoLimits.h.
     */
    struct JointLimits{
        /** coxa, femur, tibia */
        float center[3];
        float half[3];
    };

    /** The simulator's model: every servo SERVO_RANGE wide around coxaCenter / level femur / TIBIA_ANGLE_OFFSET */
    inline JointLimits simulatorLimits(const LegMount& mount){
        float half = RobotGeometry::SERVO_RANGE / 2;
        return {{mount.coxaCenter, 0.0f, RobotGeometry::TIBIA_ANGLE_OFFSET}, {half, half, half}};
    }

    /**
     * Inverse/forward kinematics of one coxa-femur-tibia leg in its own frame (origin at the coxa axis,
     * X along the leg, Z up). Port of pl.siarko.robot.LegKinematics.
     */
    class LegKinematics{
    public:
        LegKinematics(float coxaLength, float femurLength, float tibiaLength)
            : coxa(coxaLength), femur(femurLength), tibia(tibiaLength){}

        /**
         * @return false if the point is out of reach - the angles are NaN then. Cached (C++ only, B29): the planner asks
         * for the same point many times a tick - over half of the calls (tools/blackbox_replay.cpp, 00039)
         */
        bool inverse(float x, float y, float z, JointAngles& out) const {
#ifdef GAIT_IK_STATS
            ikStatsNote(x, y, z);
#endif
            uint32_t kx, ky, kz;
            // the float bits (no <string.h>: newlib's sys/types.h would #define quad, a planner field)
            __builtin_memcpy(&kx, &x, 4);
            __builtin_memcpy(&ky, &y, 4);
            __builtin_memcpy(&kz, &z, 4);
            CacheEntry* set = cache[((kx * 0x9E3779B1u) ^ (ky * 0x85EBCA77u) ^ (kz * 0xC2B2AE3Du)) >> (32 - CACHE_SET_BITS)];
            for(int w = 0; w < CACHE_WAYS; w++){
                const CacheEntry& e = set[w];
                if(e.valid && e.x == kx && e.y == ky && e.z == kz){
                    cacheHits++;
                    out = e.angles;
                    return e.reachable;
                }
            }
            // a miss: into the way not used last (the other one stays - two points of the same set alternate)
            CacheEntry& e = set[set[0].recent ? 1 : 0];
            set[0].recent = &e == &set[0];
            e.valid = true;
            e.x = kx;
            e.y = ky;
            e.z = kz;
            e.reachable = compute(x, y, z, e.angles);
            out = e.angles;
            return e.reachable;
        }

        /** IK cache use since the start (diagnostics) */
        uint32_t getCacheHits() const { return cacheHits; }

        /** inverse() without the cache */
        bool compute(float x, float y, float z, JointAngles& out) const {
            GAIT_PROFILE_SCOPE(IK);
            float coxaAngle = (float)GaitMath::atan2(y, x);
            float horizontal = (float)GaitMath::sqrt(x * x + y * y) - coxa;
            float vertical = -z;
            float gamma = (float)GaitMath::atan2(vertical, horizontal);
            float distanceSq = horizontal * horizontal + vertical * vertical;
            float cosKnee = (distanceSq - femur * femur - tibia * tibia) / (2 * femur * tibia);
            float q2 = (float)-GaitMath::acos(cosKnee);
            float q1 = gamma + (float)GaitMath::atan2(tibia * GaitMath::sin(q2), femur + tibia * GaitMath::cos(q2));
            out.set(coxaAngle, q1, -q2);
            return !isnan(q1) && !isnan(q2);
        }

        /** Foot position for the given angles, written to out[0..2] */
        void forward(const JointAngles& a, float* out) const {
            GAIT_PROFILE_SCOPE(FK);
            float reach = (float)(femur * GaitMath::cos(a.femur) + tibia * GaitMath::cos(a.femur + a.tibia)) + coxa;
            out[0] = reach * (float)GaitMath::cos(a.coxa);
            out[1] = reach * (float)GaitMath::sin(a.coxa);
            out[2] = (float)-(femur * GaitMath::sin(a.femur) + tibia * GaitMath::sin(a.femur + a.tibia));
        }

        /** @param margin how far from the limits the angles must stay, radians */
        static bool withinLimits(const JointLimits& limits, const JointAngles& a, float margin){
            return isWithin(a.coxa - limits.center[0], limits.half[0] - margin)
                && isWithin(a.femur - limits.center[1], limits.half[1] - margin)
                && isWithin(a.tibia - limits.center[2], limits.half[2] - margin);
        }

        /** Inverse kinematics + limits check */
        bool isReachable(const JointLimits& limits, float x, float y, float z, JointAngles& scratch, float margin) const {
            return inverse(x, y, z, scratch) && withinLimits(limits, scratch, margin);
        }

        float getCoxa() const { return coxa; }
        float getFemur() const { return femur; }
        float getTibia() const { return tibia; }

    private:
        float coxa, femur, tibia;

        /** 64 sets of 2: 128 points (3.6 KB), hits in the busy ticks of 00039 as a 128 point LRU ~50 % */
        static const int CACHE_SET_BITS = 6;
        static const int CACHE_WAYS = 2;
        struct CacheEntry{
            uint32_t x, y, z;           // the point's float bits: exactly the same input (-0, NaN alike)
            JointAngles angles;
            bool reachable;
            bool valid;
            bool recent;                // set[0] only: way 0 was the last one filled
        };
        mutable CacheEntry cache[1 << CACHE_SET_BITS][CACHE_WAYS] = {};
        mutable uint32_t cacheHits = 0;

        static bool isWithin(float offsetFromCenter, float half){
            return offsetFromCenter > -half && offsetFromCenter < half;
        }
    };
}

#endif
