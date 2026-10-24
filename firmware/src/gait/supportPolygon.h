#ifndef GAIT_SUPPORT_POLYGON_H2S_H
#define GAIT_SUPPORT_POLYGON_H2S_H

#include "gaitMath.h"
#include "gaitProfile.h"
#include "robotGeometry.h"

namespace Gait {

    /**
     * Convex hull of the feet on the ground and the static stability margin of a point (centre of mass
     * projection) against it. Port of pl.siarko.robot.gait.SupportPolygon.
     */
    class SupportPolygon{
    public:
        static const int CAPACITY = RobotGeometry::LEG_COUNT;

        void clear(){
            count = 0;
            hullSize = 0;
        }

        void add(float x, float y){
            px[count] = x;
            py[count] = y;
            count++;
        }

        /** Builds the hull (Andrew's monotone chain), counter-clockwise */
        void build(){
            for(int i = 0; i < count; i++){
                order[i] = i;
            }
            // insertion sort by x, then y - at most 6 points
            for(int i = 1; i < count; i++){
                int v = order[i];
                int j = i - 1;
                while(j >= 0 && (px[order[j]] > px[v] || (px[order[j]] == px[v] && py[order[j]] > py[v]))){
                    order[j + 1] = order[j];
                    j--;
                }
                order[j + 1] = v;
            }
            hullSize = 0;
            if(count < 3){
                for(int i = 0; i < count; i++){
                    hull[hullSize++] = order[i];
                }
                return;
            }
            for(int i = 0; i < count; i++){
                while(hullSize >= 2 && cross(hull[hullSize - 2], hull[hullSize - 1], order[i]) <= 0){
                    hullSize--;
                }
                hull[hullSize++] = order[i];
            }
            int lower = hullSize + 1;
            for(int i = count - 2; i >= 0; i--){
                while(hullSize >= lower && cross(hull[hullSize - 2], hull[hullSize - 1], order[i]) <= 0){
                    hullSize--;
                }
                hull[hullSize++] = order[i];
            }
            hullSize--;   // last point equals the first
        }

        /**
         * Distance from (x, y) to the nearest hull edge: positive inside, negative outside.
         * -INFINITY when fewer than 3 feet support the body.
         */
        float margin(float x, float y) const {
            GAIT_PROFILE_SCOPE(SUPPORT_MARGIN);
            if(hullSize < 3){
                return -INFINITY;
            }
            float min = INFINITY;
            for(int i = 0; i < hullSize; i++){
                int a = hull[i];
                int b = hull[(i + 1) % hullSize];
                float ex = px[b] - px[a];
                float ey = py[b] - py[a];
                float length = (float)GaitMath::sqrt(ex * ex + ey * ey);
                if(length == 0){
                    continue;
                }
                // counter-clockwise hull: inside is on the left of every edge
                float distance = (ex * (y - py[a]) - ey * (x - px[a])) / length;
                min = GaitMath::minf(min, distance);
            }
            return min;
        }

        int getHullSize() const { return hullSize; }
        float getHullX(int i) const { return px[hull[i]]; }
        float getHullY(int i) const { return py[hull[i]]; }

    private:
        float px[CAPACITY], py[CAPACITY];
        int order[CAPACITY];
        int hull[CAPACITY * 2 + 1];
        int count = 0;
        int hullSize = 0;

        float cross(int o, int a, int b) const {
            return (px[a] - px[o]) * (py[b] - py[o]) - (py[a] - py[o]) * (px[b] - px[o]);
        }
    };
}

#endif
