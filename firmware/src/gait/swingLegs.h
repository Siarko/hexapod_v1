#ifndef GAIT_SWING_LEGS_H2S_H
#define GAIT_SWING_LEGS_H2S_H

#include "robotGeometry.h"
#include "legKinematics.h"
#include "gaitConfig.h"

namespace Gait {

    class GaitPlanner;

    /**
     * Legs in the air (phase SWING): their footholds, the path from lift-off to landing (an arc around the coxa,
     * lifted, within the servo limits), how long a step takes, holding back from a neighbour in the way.
     *
     * Part of GaitPlanner (its phases, feet, neighbours, reach and command) - port of pl.siarko.robot.gait.SwingLegs.
     */
    class SwingLegs{
    public:
        /** A leg's swing: from start to target (level body frame) over time s, lifted by lift mm */
        struct Swing{
            float start[3];
            float target[3];
            /** 0 = lift-off .. 1 = landed */
            float progress;
            float lift;
            /** Duration of the current swing, s */
            float time;
            /** The shortest it was allowed to take (swingDuration or settleSwingDuration) - for a replan */
            float minTime;
            /** The swing puts the foot straight down where it was held (putDown) */
            bool down;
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
        };
        /** Each leg's swing (the current one, SWING legs) and what its walking swings leave behind */
        Swing swings[RobotGeometry::LEG_COUNT];
        /** A foot put down (putDown) is not lifted again for this long, s - see SwingLegs.java */
        static constexpr float PUT_DOWN_REST = 0.5f;

        SwingLegs(GaitPlanner& planner, const GaitConfig& config, const LegKinematics& kinematics, const LegMount* legs,
                  int legCount);

        /** Swings move on; a neighbour in the way holds one in the air (a new foothold after a while); landed: STANCE */
        void advance(float dt);
        /** Swing foot position of leg i in the level body frame (see SwingLegs.java) */
        void position(int i, float* out);
        /** swings[i].liftBehind: how far behind its neutral point the foot of leg i is now */
        void rememberLiftOffset(int i);
        /** How far behind its neutral point the foot of stance leg i is along the foot's motion, mm */
        float behindNeutral(int i);
        /** Leg i into the air towards swings[i].target */
        void start(int i, float duration, float height);
        /** How long the swing of leg i must take so that no joint turns faster than maxJointSpeed, at least minTime */
        float timeFor(int i, float minTime);
        /** The same for a step from `from` to `to` (on the floor: its z is not used) lifted `lift` */
        float stepTimeFor(int i, const float* from, const float* to, float lift, float minTime);
        /**
         * New foothold (body frame): from the neutral point, against the direction the foot will travel during
         * stance, most of the way to the edge of reach. @param predict also keep clear of where the neighbours will be
         */
        bool chooseFoothold(int i, float* out, bool predict = true);
        /** Foothold allowed now, clear of the neighbours (predict: where they will be), the swing's middle too */
        bool isFootholdClear(int i, const float* target, bool predict = true);

    private:
        GaitPlanner& planner;
        const GaitConfig& config;
        const LegKinematics& kinematics;
        const LegMount* legs;
        int legCount;
        // --- scratch ---
        float point[3];
        float point2[3];
        float nextSwing[3];
        float desired[3];
        JointAngles angles;
        JointAngles startAngles;
        JointAngles targetAngles;
        JointAngles fromAngles;
        JointAngles toAngles;

        void startHere(int i);
        void replan(int i);
        void putDown(int i);
        bool wouldGetCloser(int i, const float* next);
        void jointSpacePosition(int i, float s, float* out);
        static float largestJointChange(const JointAngles& a, const JointAngles& b);
    };
}

#endif
