#ifndef GAIT_CRAWL_H2S_H
#define GAIT_CRAWL_H2S_H

#include "robotGeometry.h"
#include "gaitConfig.h"

namespace Gait {

    class GaitPlanner;

    /**
     * Walking on four legs (two legs RAISED, standing on four): a periodic crawl - the body shifts with four feet down
     * (the commanded advance + the sway into the other three feet's triangle), then the step's leg swings while the
     * body holds still; footholds two steps ahead of the neutral point along each foot's own motion; the command
     * scaled so that every foot stays within quadStride of its neutral point (see Crawl.java).
     *
     * Part of GaitPlanner (its pose, phases, feet, swings, stability, feasibility) - port of pl.siarko.robot.gait.Crawl.
     */
    class Crawl{
    public:
        /** The legs the crawl walks on */
        static const int LEGS = 4;

        Crawl(GaitPlanner& planner, const GaitConfig& config, int legCount) : planner(planner), config(config), legCount(legCount){}

        /** No crawl in progress */
        void reset();
        /** Not crawling (the posture transitions): the next start anchors the nominal pose anew */
        void inactive();
        /** Standing on four legs (the crawl moves the body and the legs): STANDING, quadruped, the legs up */
        bool isActive() const;
        /** The leg the crawl lifts next (-1 = none) - GaitPlanner::getCrawlNext */
        int nextLeg() const { return stage == SWING_STAGE ? -1 : stepLeg; }
        /** GaitPlanner::moveBody on four legs: the body moves only while shifting, towards the planned pose */
        void moveBody(float dt);
        /** After the swings advanced: the step machine */
        void step();
        /**
         * On four legs outside the crawl (the way into / out of the quadruped mode: Settler, RaisedLegs): shift the body
         * as little as it takes to lift leg `lifted` (Stability::swayNeed). False: it could not move
         */
        bool swayFor(int lifted, float dt);

    private:
        enum Stage { PLAN, SHIFT, SWING_STAGE };

        GaitPlanner& planner;
        const GaitConfig& config;
        int legCount;
        Stage stage = PLAN;
        /** The leg of the current step (-1 = none), the order of this cycle and the position in it */
        int stepLeg = -1;
        int order[LEGS] = {};
        int orderPosition = 0;
        bool walking = false;
        /** The command the order was set for (a new direction sets it again at once) */
        float orderVx = 0, orderVy = 0, orderYaw = 0;
        /** The planned shift: the body's pose at its end (world x, y, yaw), its time so far; the command's share */
        float targetX = 0, targetY = 0, targetYaw = 0;
        float shiftTime = 0;
        /** shiftTime when the shift arrived (-1 = not yet): the leg lifts quadLiftDelay later */
        float arrivedAt = -1;
        float scale = 1;
        /** The nominal body pose (world x, y, yaw): the commanded advance without the sway */
        float nominalX = 0, nominalY = 0, nominalYaw = 0;
        bool anchored = false;
        /** The command's foot motion per step (level body frame), per leg */
        float perStep[RobotGeometry::LEG_COUNT][2] = {};
        // --- scratch ---
        int fourLegs[LEGS];
        float keys[LEGS];
        float sides[LEGS];
        float point[3];
        float neutral[3];
        float target[3];
        float sway[2] = {0, 0};
        float triX[3], triY[3], shrunkX[3], shrunkY[3];
        float projected[2];
        /** The point given to nearestInShrunk was inside - projected is that point, not moved onto the edge */
        bool projectedInside = false;
        float com[2];
        BodyPose candidate;
        BodyPose comPose;

        void plan();
        bool planStep(int leg, bool moving);
        float commandShare(int leg);
        bool fits(int leg, float share);
        int shiftsUntilStep(int i, int leg) const;
        bool stablePose(int lifted, float nx, float ny, float yaw);
        bool stablePose(int lifted, float nx, float ny, float yaw, float margin);
        bool shrunkCorner(int a, int b, int c, float margin);
        void nearestInShrunk(float x, float y);
        bool isStableWithout(int lifted);
        bool lift(int leg);
        bool settled();
        int furthest(int rank);
        void offset(int i, float* out);
        float offsetLength(int i);
        void backToNominal();
        bool setOrder();
        bool isNewDirection() const;
        void startFurthestBehind();
        void swapSorted(int a, int b);
        void swapOrder(int a, int b);
    };
}

#endif
