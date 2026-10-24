#ifndef GAIT_LIFT_SCHEDULER_H2S_H
#define GAIT_LIFT_SCHEDULER_H2S_H

#include "robotGeometry.h"
#include "gaitConfig.h"

namespace Gait {

    class GaitPlanner;

    /**
     * Which stance legs step when, on six legs: the most urgent first (the time until a leg runs out of room), never
     * two neighbours in the air, never at the cost of the stability margin. (On four legs: Crawl.)
     *
     * Part of GaitPlanner (its phases, urgency, stability, swings) - port of pl.siarko.robot.gait.LiftScheduler.
     */
    class LiftScheduler{
    public:
        LiftScheduler(GaitPlanner& planner, const GaitConfig& config, int legCount)
            : planner(planner), config(config), legCount(legCount){}

        /**
         * Six legs: stance legs that will soon run out of room are lifted, the most urgent first - if no neighbour is
         * in the air (or waiting for one to land) and the others keep the centre of mass inside with the margin; a
         * leg held back by the stability margin makes the body shift towards the others.
         */
        void liftLegs(float dt);
        /** Lift stance leg i towards a new foothold (false: no foothold clear of the neighbours) */
        bool lift(int i);
        /**
         * liftAheadTime is for swingDuration steps: a leg may wait for a neighbour's whole swing, then needs its own.
         * Legs whose steps take longer look ahead as much longer - from their last walking step.
         */
        float liftAheadFor(int i) const;

    private:
        GaitPlanner& planner;
        const GaitConfig& config;
        int legCount;
        // --- scratch ---
        /** Each stance leg's time until it runs out of room, s */
        float urgency[RobotGeometry::LEG_COUNT];
        bool considered[RobotGeometry::LEG_COUNT];
        /** Urgent legs that wait for a neighbour to land - their other neighbours let them go first */
        bool waiting[RobotGeometry::LEG_COUNT];

        bool hasSwingingNeighbour(int i) const;
        bool hasWaitingNeighbour(int i) const;
    };
}

#endif
