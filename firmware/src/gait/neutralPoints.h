#ifndef GAIT_NEUTRAL_POINTS_H2S_H
#define GAIT_NEUTRAL_POINTS_H2S_H

#include "robotGeometry.h"
#include "gaitConfig.h"
#include "tilt.h"

namespace Gait {

    class GaitPlanner;

    /**
     * The legs' neutral foot points (level body frame, on the ground): where the feet stand when nothing moves, where
     * walking strokes are centred and where settling steps go. Computed for a Spec (walking: the body's own height;
     * the posture transitions: a given height, coxa direction and stage), cached per spec, body height and tilt.
     *
     * Part of GaitPlanner (its reach) - port of pl.siarko.robot.gait.NeutralPoints. Unlike Java (an exception), no
     * reachable point keeps the old ones and sets hasError() until the spec, height or tilt changes again.
     */
    class NeutralPoints{
    public:
        NeutralPoints(GaitPlanner& planner, const GaitConfig& config, const LegMount* legs, int legCount, int raiseMask);

        /** Walking: for the body's own height, coxa centre */
        void walking(){ wanted.height = NAN; wanted.blend = 1; wanted.transition = false; }
        /** The rest points: straight out sideways, middle of the reach at that height - only ever reached unloaded */
        void rest(float height){ wanted.height = height; wanted.blend = 0; wanted.transition = false; }
        /** A loaded transition stage from `from` to `height`, coxa centre */
        void stage(float height, float from){ wanted.height = height; wanted.from = from; wanted.blend = 1; wanted.transition = true; }
        /** The stage (direction, transition) from and to this height - the body stopped inside a stage */
        void stageAt(float height){ wanted.height = height; wanted.from = height; }
        /** The four legs stance (true) or the six legs one */
        void setQuad(bool on){ wanted.quad = on; }

        /** The last computed point of leg i (for the parity trace) */
        const float* get(int i) const { return points[i]; }
        /** Neutral foot point of leg i on the ground (level body frame), for the spec, the body height and tilt */
        void point(int i, float* out);
        /** No reachable point for the last spec, height or tilt - the points were not updated */
        bool hasError() const { return error; }
        /**
         * GaitPlanner::reset: the walking spec (six legs) and its points for a level body at that height, unless cached.
         * @return false if not reachable (nothing changed then - the spec neither)
         */
        bool prepareWalking(float bodyHeight);
        /** The points for the wanted spec at the body's tilt, now. @return false if not reachable (nothing changed) */
        bool recompute();

    private:
        /** What the neutral points are for - compared as one unit */
        struct Spec{
            /** Body height, mm (NAN = the body's own: walking) */
            float height = NAN;
            /** Coxa direction, blended from 0 = straight out sideways (rest) to 1 = the coxa centre (walking) */
            float blend = 1;
            /** A loaded transition stage from `from` to `height`: footholds reachable over the whole stage */
            bool transition = false;
            float from = NAN;
            /** The four legs stance (quadruped mode; the raised legs' own points are where they are put down) */
            bool quad = false;
            /** A stage while standing up to this height (NAN = not standing up): may take its walking point at once */
            float standUpTo = NAN;

            /** from and standUpTo count only in a transition */
            bool same(const Spec& o) const {
                return same(height, o.height) && blend == o.blend && quad == o.quad && transition == o.transition
                       && (!transition || (same(from, o.from) && same(standUpTo, o.standUpTo)));
            }
            static bool same(float a, float b){ return a == b || (isnan(a) && isnan(b)); }
        };

        GaitPlanner& planner;
        const GaitConfig& config;
        const LegMount* legs;
        int legCount;
        /** Legs the quadruped mode raises - they keep their own points */
        int raiseMask;

        Spec wanted;
        /** The cached points and what they were found for (height NAN = never) */
        float points[RobotGeometry::LEG_COUNT][3];
        Spec cached;
        float cachedHeight = NAN;
        float cachedRoll = NAN, cachedPitch = NAN;
        bool error = false;
        float held[3];

        /** Leg i is not one the quadruped mode raises */
        bool staysDown(int i) const { return (raiseMask & (1 << i)) == 0; }
        void updateStandUp();
        bool isStale(float height, float roll, float pitch) const;
        /** All points for that body height, the body level or at its tilt - none is changed unless all are found */
        bool update(float height, bool level);
        bool compute(int i, float bodyHeight, const Tilt& tilt, float* out);
        void centreQuadruped(float bodyHeight, const Tilt& tilt, float (*computed)[3]);
    public:
        /** The four legs stance's centre of mass offset (body frame, mm): where centreQuadruped put the stance's centre */
        float quadComX = 0, quadComY = 0;
    private:
        bool isQuadrupedShiftReachable(float bodyHeight, float (*computed)[3], float dx, float dy, const Tilt& tilt);
    };
}

#endif
