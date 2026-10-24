#ifndef GAIT_CRAWL_H2S_H
#define GAIT_CRAWL_H2S_H

#include "robotGeometry.h"

namespace Gait {

    class GaitPlanner;

    /**
     * Walking on four legs (two legs RAISED): the crawl - one leg in the air at a time in a fixed order, the body
     * shifted into the other three's triangle before each lift, the body held while it shifts for a due leg.
     *
     * Part of GaitPlanner (its phases, command, stability, body shift) - port of pl.siarko.robot.gait.Crawl.
     */
    class Crawl{
    public:
        /** The legs the crawl walks on */
        static const int LEGS = 4;

        Crawl(GaitPlanner& planner, int legCount) : planner(planner), legCount(legCount){}

        /** No crawl in progress */
        void reset(){ swayHold = false; swayLeg = crawlLast = -1; }
        /** No motion commanded: no leg the body shifts for */
        void idle(){ swayLeg = -1; }
        /** The body waits for a shift (it does not follow the command) */
        bool isHolding() const { return swayHold; }
        /** The body follows the command again (none commanded) */
        void release(){ swayHold = false; }
        /** The leg the crawl lifts next (-1 = none) - GaitPlanner::getCrawlNext */
        int nextLeg() const;
        /**
         * liftLegs on four legs: one leg in the air at a time, in a fixed order (hind A, fore A, hind B, fore B along
         * the motion); the body shifts for the next leg at once, waits for the shift once the leg is due (see Crawl.java)
         */
        void liftLegs(float dt);
        /** Shift the body as little as it takes to lift leg `lifted` (Stability::swayNeed). False: it could not move */
        bool swayFor(int lifted, float dt);

    private:
        GaitPlanner& planner;
        int legCount;
        /** A due leg waits for the body shift: the body does not follow the command meanwhile */
        bool swayHold = false;
        /** The leg the body shifts for (-1 = none) and the last leg of the crawl that stepped */
        int swayLeg = -1;
        int crawlLast = -1;
        /** swayNeed: the direction of the shift (world frame) */
        float sway[2] = {0, 0};
        // --- scratch (next): the four legs, their position along the motion and side of it, the order ---
        int fourLegs[LEGS];
        float keys[LEGS];
        float sides[LEGS];
        int order[LEGS];
        float point[3];

        int nextInOrder();
        void swap(int a, int b);
        static int indexIn(const int* order, int leg);
        bool isAgainstMotion(float dx, float dy) const;
        float behindNeutral(int i);
    };
}

#endif
