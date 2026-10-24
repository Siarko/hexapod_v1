#ifndef GAIT_SETTLER_H2S_H
#define GAIT_SETTLER_H2S_H

#include "robotGeometry.h"
#include "gaitConfig.h"

namespace Gait {

    class GaitPlanner;

    /**
     * Standing still (and in the posture transitions' stepping steps): feet away from their neutral points step back
     * there, the furthest first, under the same rules as walking - on four legs one at a time with the body shifted
     * before each, then the body back.
     *
     * Part of GaitPlanner (its phases, feet, neutral points, stability, swings, body shift) - port of
     * pl.siarko.robot.gait.Settler.
     */
    class Settler{
    public:
        Settler(GaitPlanner& planner, const GaitConfig& config, int legCount)
            : planner(planner), config(config), legCount(legCount){}

        /** One settling decision: a foot steps back to its neutral point (or the body shifts for one) */
        void settle();

    private:
        GaitPlanner& planner;
        const GaitConfig& config;
        int legCount;
        // --- scratch ---
        /** Legs already judged */
        bool considered[RobotGeometry::LEG_COUNT];
        float point2[3];
        float nextSwing[3];

        void settleShifting();
        /** Settling steps standing (slow - nothing is in a hurry) or in a posture transition (as walking steps) */
        float duration() const;
        /** Settling (and posture) steps are lower than walking steps, but at least settleStepHeight */
        float stepHeight() const;
    };
}

#endif
