#ifndef GAIT_LEG_CLEARANCE_H2S_H
#define GAIT_LEG_CLEARANCE_H2S_H

#include "gaitMath.h"
#include "gaitProfile.h"
#include "frames.h"
#include "legKinematics.h"

namespace Gait {

    /**
     * Distance between two legs seen from above. Port of pl.siarko.robot.gait.LegClearance.
     *
     * Coxa, femur and tibia always lie in one vertical plane, so from above a leg is a line segment from
     * its coxa axis outwards - to the foot, or to the knee when the knee sticks out further than the foot.
     * Conservative: ignores height, a leg passing above another one still counts as a collision.
     */
    class LegClearance{
    public:
        explicit LegClearance(const LegKinematics& kinematics) : kinematics(kinematics){}

        /** Distance between the top view segments of two legs, feet given in the body frame */
        float distance(const LegMount& a, float ax, float ay, float az, const LegMount& b, float bx, float by, float bz){
            segmentEnd(a, ax, ay, az, endA);
            segmentEnd(b, bx, by, bz, endB);
            return segmentDistance(a.x, a.y, endA[0], endA[1], b.x, b.y, endB[0], endB[1]);
        }

        /**
         * distance() when leg a's segment end is already known (segmentEndAt) - saves its IK
         */
        float distanceFromEnd(const LegMount& a, const float* endOfA, const LegMount& b, float bx, float by, float bz){
            segmentEnd(b, bx, by, bz, endB);
            return segmentDistance(a.x, a.y, endOfA[0], endOfA[1], b.x, b.y, endB[0], endB[1]);
        }

        /**
         * Outer end of the leg's top view segment for a foot at (x, y) in the body frame, legPoint in the
         * leg frame, with its IK angles if reachable (nullptr if not)
         */
        void segmentEndAt(const LegMount& mount, float x, float y, const float* legPoint, const JointAngles* footAngles, float* out) const {
            GAIT_PROFILE_SCOPE(SEGMENT_END);
            float footRadial = (float)GaitMath::sqrt(legPoint[0] * legPoint[0] + legPoint[1] * legPoint[1]);
            float extent = footRadial;
            if(footAngles != nullptr){
                extent = GaitMath::maxf(footRadial, kinematics.getCoxa() + kinematics.getFemur() * (float)GaitMath::cos(footAngles->femur));
            }
            if(footRadial < 1e-6f){
                out[0] = mount.x;
                out[1] = mount.y;
                return;
            }
            // direction from the coxa axis towards the foot, in the body frame
            float dx = x - mount.x;
            float dy = y - mount.y;
            float length = (float)GaitMath::sqrt(dx * dx + dy * dy);
            out[0] = mount.x + dx / length * extent;
            out[1] = mount.y + dy / length * extent;
        }

        /** Outer end of the leg's top view segment for a foot in the body frame (one IK) */
        void segmentEndOf(const LegMount& mount, float x, float y, float z, float* out){
            GAIT_PROFILE_SCOPE(SEGMENT_END);
            segmentEnd(mount, x, y, z, out);
        }

        /** distance() from both segment ends (segmentEndAt / segmentEndOf) */
        static float distanceBetweenEnds(const LegMount& a, const float* endOfA, const LegMount& b, const float* endOfB){
            GAIT_PROFILE_SCOPE(PAIR_CLEARANCE);
            return segmentDistance(a.x, a.y, endOfA[0], endOfA[1], b.x, b.y, endOfB[0], endOfB[1]);
        }

        static float segmentDistance(float ax, float ay, float bx, float by, float cx, float cy, float dx, float dy){
            if(segmentsIntersect(ax, ay, bx, by, cx, cy, dx, dy)){
                return 0;
            }
            return GaitMath::minf(
                GaitMath::minf(pointSegmentDistance(ax, ay, cx, cy, dx, dy), pointSegmentDistance(bx, by, cx, cy, dx, dy)),
                GaitMath::minf(pointSegmentDistance(cx, cy, ax, ay, bx, by), pointSegmentDistance(dx, dy, ax, ay, bx, by)));
        }

    private:
        const LegKinematics& kinematics;
        JointAngles angles;
        float point[3];
        float endA[2];
        float endB[2];

        /** Outer end of the leg's top view segment, body frame */
        void segmentEnd(const LegMount& mount, float x, float y, float z, float* out){
            Frames::bodyToLeg(mount, x, y, z, point);
            bool reachable = kinematics.inverse(point[0], point[1], point[2], angles);
            segmentEndAt(mount, x, y, point, reachable ? &angles : nullptr, out);
        }

        static float pointSegmentDistance(float px, float py, float ax, float ay, float bx, float by){
            float ex = bx - ax, ey = by - ay;
            float lengthSq = ex * ex + ey * ey;
            float t = lengthSq == 0 ? 0 : GaitMath::maxf(0, GaitMath::minf(1, ((px - ax) * ex + (py - ay) * ey) / lengthSq));
            float qx = ax + ex * t - px, qy = ay + ey * t - py;
            return (float)GaitMath::sqrt(qx * qx + qy * qy);
        }

        static bool segmentsIntersect(float ax, float ay, float bx, float by, float cx, float cy, float dx, float dy){
            float d1 = cross(cx, cy, dx, dy, ax, ay);
            float d2 = cross(cx, cy, dx, dy, bx, by);
            float d3 = cross(ax, ay, bx, by, cx, cy);
            float d4 = cross(ax, ay, bx, by, dx, dy);
            return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
        }

        static float cross(float ox, float oy, float ax, float ay, float bx, float by){
            return (ax - ox) * (by - oy) - (ay - oy) * (bx - ox);
        }
    };
}

#endif
