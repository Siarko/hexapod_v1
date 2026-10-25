#ifndef GAIT_LEG_KINEMATICS_H2S_H
#define GAIT_LEG_KINEMATICS_H2S_H

#include "gaitMath.h"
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

        /** @return false if the point is out of reach - the angles are NaN then */
        bool inverse(float x, float y, float z, JointAngles& out) const {
            GAIT_PROFILE_SCOPE(IK);
#ifdef GAIT_IK_STATS
            ikStatsNote(x, y, z);
#endif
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

        static bool isWithin(float offsetFromCenter, float half){
            return offsetFromCenter > -half && offsetFromCenter < half;
        }
    };
}

#endif
