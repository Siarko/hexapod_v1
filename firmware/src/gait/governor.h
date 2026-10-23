#ifndef GAIT_GOVERNOR_H2S_H
#define GAIT_GOVERNOR_H2S_H

#include "gaitConfig.h"

namespace Gait {

    class GaitPlanner;

    /**
     * Speed governor: the share (0..1] of the command the legs can keep up with - the body goes slower
     * smoothly instead of stopping and going (speedScale). Per leg: its stance lasts stroke / foot speed, at
     * least governorK swings (it may wait for a neighbour's swing first); stroke = landing point ahead of the
     * neutral point + room behind it, along the foot's motion. The foot speeds grow with the command, so the
     * limit is found once per command direction (vx, vy, yaw x YAW_RADIUS) and body height, and
     * reused while they stay (recomputed at most every PERIOD ticks - ~200 IK calls).
     *
     * Part of GaitPlanner (its neutral points, reach and step timing) - port of pl.siarko.robot.gait.Governor.
     */
    class Governor{
    public:
        Governor(GaitPlanner& planner, const GaitConfig& config) : planner(planner), config(config) {}

        /** The cached limit no longer holds (e.g. the legs in the gait changed) - found again from the next command on */
        void forgetLimit(){ cachedLimit = NAN; }
        /** governorK changed: no limit, none being found */
        void restart(){ cachedLimit = NAN; leg = -1; }
        /** The share (0..1] of the command (vx, vy, yawRate) the legs keep up with at the body pose */
        float scale(float vx, float vy, float yawRate);

    private:
        GaitPlanner& planner;
        const GaitConfig& config;

        /** The cached limit (NAN = none) and what it was found for */
        float cachedLimit = NAN;
        float dir[3] = {0, 0, 0};
        float height = 0;
        float roll = 0, pitch = 0;
        float stepHeight = 0;
        int ticks = 0;
        /** A limit being found, one leg per tick: the next leg (-1 = none), the minimum so far, for what */
        int leg = -1;
        float partial = INFINITY;
        float next[3] = {0, 0, 0};
        float nextHeight = 0;
        float nextRoll = 0, nextPitch = 0;
        // --- scratch ---
        float from[3], to[3];

        /** Largest command (norm units) along the unit command (vx, vy, yawRate) leg i keeps up with */
        float legLimit(int i, float vx, float vy, float yawRate);
    };
}

#endif
