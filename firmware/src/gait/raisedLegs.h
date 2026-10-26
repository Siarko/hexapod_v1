#ifndef GAIT_RAISED_LEGS_H2S_H
#define GAIT_RAISED_LEGS_H2S_H

#include "robotGeometry.h"
#include "legKinematics.h"
#include "gaitConfig.h"

namespace Gait {

    class GaitPlanner;

    /**
     * Legs out of the gait (phase RAISED - quadruped mode: the front legs): their way up from a foothold to the
     * raised pose and back down, the raised pose itself and the dance's joint offsets from it.
     *
     * Part of GaitPlanner (its phases, feet, stability and body shift) - port of pl.siarko.robot.gait.RaisedLegs.
     */
    class RaisedLegs{
    public:
        RaisedLegs(GaitPlanner& planner, const GaitConfig& config, const LegKinematics& kinematics, const LegMount* legs,
                   const JointLimits* limits, int legCount, int raiseMask);

        /** No dance offsets, none wanted */
        void reset();
        /** Leg i is on its way up or down */
        bool isMoving(int i) const;
        /**
         * Raising step 2: the legs of raiseMask go up one after the other, each once the others keep the centre
         * of mass inside their support (the body shifts towards it before). True when all are held up.
         */
        bool raiseNext();
        /**
         * Lowering step 1: the raised legs go down one after the other (the last raised first) to their six legs
         * neutral points - waiting while a neighbour is in the way. True when all are on the ground.
         */
        bool lowerNext();
        /** Raising / lowering legs move on; a lowered leg lands (STANCE); held up legs follow the dance's offsets */
        void advance(float dt);
        /**
         * Dance: turn the joints of raised leg i from the raised pose (rad: coxa counter-clockwise, femur down, tibia
         * bent more) - followed at raisedOffsetSpeed, within the servo travel, only while standing on four legs
         */
        void setOffset(int i, float coxa, float femur, float tibia){
            raises[i].offsetWanted[0] = coxa;
            raises[i].offsetWanted[1] = femur;
            raises[i].offsetWanted[2] = tibia;
        }
        /** RAISED leg i: its foot in its real frame (footLeg) and in the level body frame (footBody) */
        void foot(int i, float* footBody, float* footLeg);

    private:
        /** A RAISED leg */
        struct Raise{
            /** 0 = on the ground .. 1 = held up */
            float progress = 0;
            /** +1 raising, -1 lowering, 0 still */
            int direction = 0;
            /** The foot on the ground where the path starts / ends and above it (level body frame) */
            float ground[3] = {0, 0, 0};
            float lifted[3] = {0, 0, 0};
            /** Joint angles at lifted (coxa, femur, tibia) - the path turns them to the raised pose */
            float from[3] = {0, 0, 0};
            /** Dance (setOffset): the joints turned from the raised pose (rad, coxa / femur / tibia), wanted and now */
            float offsetWanted[3] = {0, 0, 0};
            float offset[3] = {0, 0, 0};
        };

        GaitPlanner& planner;
        const GaitConfig& config;
        const LegKinematics& kinematics;
        const LegMount* legs;
        /** Servo travel of each leg - the raised pose stays within it */
        const JointLimits* limits;
        int legCount;
        /** The legs the quadruped mode raises */
        int raiseMask;
        Raise raises[RobotGeometry::LEG_COUNT];
        // --- scratch ---
        JointAngles angles;
        JointAngles raisedPose;
        JointAngles heldPose;
        float heldLeg[3];
        float point[3];
        float foothold[3];

        void start(int i, const float* ground, int direction);
        bool hasOffset(int i) const;
        void pose(int i, JointAngles& out) const;
    public:
        /** Leg i held up in the raised pose (no dance offset, the body level): its foot in the body frame - see RaisedLegs.java */
        void heldFoot(int i, float* out);
    private:
    };
}

#endif
