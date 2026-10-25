#ifndef GAIT_STABILITY_H2S_H
#define GAIT_STABILITY_H2S_H

#include "robotGeometry.h"
#include "supportPolygon.h"
#include "gaitConfig.h"

namespace Gait {

    class GaitPlanner;

    /**
     * Static stability: the support polygon of the feet on the ground and the centre of mass (the body origin, moved
     * downhill on a slope - GaitPlanner::centreOfMass) inside it with a margin - now, without a leg about to lift, and where the command takes the body by the end of a swing.
     *
     * Part of GaitPlanner (its phases, feet and command) - port of pl.siarko.robot.gait.Stability.
     */
    class Stability{
    public:
        /** On four legs the body shifts this much further than the stability margin needs before a lift, mm */
        static constexpr float SWAY_EXTRA = 3;

        Stability(GaitPlanner& planner, const GaitConfig& config, int legCount);

        /** The support polygon of the stance feet now (world frame), built anew - isFeasible compares candidates with it */
        const SupportPolygon& support();
        /** Distance of the centre of mass from the edge of the support polygon now, mm (negative = falling) */
        float margin();
        /** The stability margin in force: quadStabilityMargin with legs raised, else minStabilityMargin, mm */
        float required() const;
        /** The other stance feet keep the centre of mass inside with the required margin, now and when `lifted` lands */
        bool isStableWithout(int lifted);
        /**
         * On four legs: how far the body must shift before leg `lifted` can be lifted (<= 0: none) - the centre of
         * mass, now and where the command takes it by the end of a swing (isStableWithout checks there too),
         * SWAY_EXTRA more than the stability margin inside the other three's triangle (a swing leg: where it lands).
         * @param direction out: the direction of the shift (world frame, unit), away from the closest edge
         */
        float swayNeed(int lifted, float* direction);

    private:
        GaitPlanner& planner;
        const GaitConfig& config;
        int legCount;
        /** The stance feet's polygon (support()) */
        SupportPolygon stance;
        /** isStableWithout / swayNeed: the polygon without a leg */
        SupportPolygon without;
        // --- scratch ---
        float landing[3];
        float com[2];
    };
}

#endif
