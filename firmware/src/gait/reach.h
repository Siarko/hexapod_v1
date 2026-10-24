#ifndef GAIT_REACH_H2S_H
#define GAIT_REACH_H2S_H

#include "robotGeometry.h"
#include "legKinematics.h"
#include "legClearance.h"
#include "gaitConfig.h"
#include "tilt.h"

namespace Gait {

    /**
     * Where a leg's foot can go: the servo limits (IK), the coxa axis keep-out, the knee bend, and the top view
     * distance between neighbouring legs - for a body tilted by a given Tilt (points in the level body frame or the
     * level leg frame: Frames::bodyToLeg of a level body frame point). No planner state - the planner passes the
     * tilt: the body's, or a candidate pose's (GaitPlanner::isFeasible).
     *
     * Part of GaitPlanner - port of pl.siarko.robot.gait.Reach.
     */
    class Reach{
    public:
        /** Plans keep this far from the servo limits, radians - rounding at the edge of reach, servo inaccuracy */
        static constexpr float SERVO_MARGIN = (float)(1 * (M_PI / 180.0));

        Reach(const LegKinematics& kinematics, const LegMount* legs, const JointLimits* limits, const GaitConfig& config,
              LegClearance& clearance);

        /**
         * The joint angles of the last IK of inBody / inLeg / inRealLeg / isStanceFoot - read right after the call
         * (the planner reads the knee bend there; GaitPlanner::angles is this object)
         */
        JointAngles angles;

        /** inLeg of a level body frame point */
        bool inBody(int i, float x, float y, float z, const Tilt& t);
        /** inBody, with the knee bent at least minStanceKnee (a stance foot there would not be due at once) */
        bool isStanceFoot(int i, float x, float y, float z, const Tilt& t){
            return inBody(i, x, y, z, t) && angles.tibia >= config.minStanceKnee;
        }
        /**
         * Foot (level leg frame; the leg's real frame with the body tilted by t) within the servo limits, at least
         * minFootRadius from the coxa axis and with the knee bent by SERVO_MARGIN at least: a straight leg is the
         * edge of the geometry, not of a servo (the robot's tibia servo goes past it) - a stance foot stopped exactly
         * there and rounding made the next IK fail
         */
        bool inLeg(int i, float x, float y, float z, const Tilt& t);
        /** inLeg in the leg's real frame */
        bool inRealLeg(int i, float x, float y, float z);
        /**
         * First and last reachable distance along (c, s) in leg i's frame at that body height, on a 0.5 mm grid
         * (multiples of 0.5 are exact floats). The reach along a ray is one interval (minFootRadius cuts off the
         * inner part that appears high up; checked for every height and both limit sets), so its edges are
         * searched instead of scanning every sample: from a reachable sample - the middle of this leg's previous
         * range first (the edges move little between calls), then a coarse scan, then every sample - outwards in
         * growing steps, then bisection. Same result as a full scan, ~20 IK calls instead of ~200.
         */
        bool range(int i, float bodyHeight, float c, float s, float& first, float& last, const Tilt& t);
        /** Top view distance between legs i and j, feet in the level body frame, the body tilted by t */
        float legDistance(int i, const float* a, int j, const float* b, const Tilt& t);
        float legDistance(int i, float x, float y, float z, int j, float xj, float yj, float zj, const Tilt& t);
        /**
         * Level leg frame (Frames::bodyToLeg of a level body frame point) -> leg i's real frame with the body tilted
         * by t; out may be the input
         */
        void levelLegToLeg(int i, float x, float y, float z, float* out, const Tilt& t) const;
        /** The inverse of levelLegToLeg */
        void legToLevelLeg(int i, float x, float y, float z, float* out, const Tilt& t) const;

    private:
        const LegKinematics& kinematics;
        const LegMount* legs;
        /** Servo travel of each leg */
        const JointLimits* limits;
        const GaitConfig& config;
        LegClearance& clearance;
        /** range: middle of the last range found for each leg, in samples (-1 = none) - only a starting point */
        int hint[RobotGeometry::LEG_COUNT];
        // --- scratch ---
        float point[3];
        float tilted[3];
        float tiltedJ[3];

        int edge(int i, int inside, int direction, int samples, float c, float s, float z, const Tilt& t);
        bool isAtSample(int i, int k, float c, float s, float z, const Tilt& t);
    };
}

#endif
